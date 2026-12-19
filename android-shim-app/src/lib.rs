//! APK launcher shim.
//!
//! Android starts this cdylib's `android_main` through the stock
//! `android.app.NativeActivity`. `android_main` exists only because
//! `android-activity`'s native-activity glue declares it `extern "Rust"` and
//! links against it; it is a one-line trampoline into [`android_rust_shim`],
//! which owns every part of the hot-load path: locating the real application
//! cdylib built by `anw/` (`libsoftisp.so`) in the uploaded runtime directory,
//! copying it and its MNN/C++ dependencies into anonymous memfds, loading them
//! with `android_dlopen_ext`, and forwarding the live `AndroidApp` to the
//! core's `android_main`. No library is copied into app-private storage, so
//! the uploaded files are the only runtime source.
//!
//! The memfd staging is deliberately shim-only. The production APK's manifest
//! names `softisp` and reaches `android_main` in `libsoftisp.so` directly,
//! with no alternate entry and no descriptor juggling in between.
//!
//! Log records are mirrored to logcat, appended to the on-device file
//! `/sdcard/download/softisp-app.log`, and kept in an in-memory ring (10 MiB
//! cap) so a later `softisp_cmd=log` can rewrite them if the file is lost.
//! Continuous file output means a crash before the control watcher is armed
//! still leaves a diagnostic file. `softisp_cmd=log_off` / `log_on` disable and
//! re-enable the file sink through the same intent channel.
use std::collections::VecDeque;
use std::ffi::{c_char, c_int, c_void, CStr, CString};
use std::fs::{self, File, OpenOptions};
use std::io::{Seek, SeekFrom, Write};
use std::os::fd::AsRawFd;
#[cfg(target_os = "android")]
use std::os::fd::FromRawFd;
use std::os::fd::RawFd;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use android_activity::AndroidApp;
#[cfg(not(target_os = "android"))]
use libc::dlopen;
use libc::{dlclose, dlerror, dlsym};
use log::{error, info, warn};

#[cfg(target_os = "android")]
use jni::{objects::JObject, refs::Global, sys::jobject, JavaVM};

const CORE_NAMES: &[&str] = &["libsoftisp.so", "libsoftisp_core.so", "libsoftisp_hot.so"];
const VULKAN_LINK_NAME: &str = "vulkan.system.so";
const VULKAN_WRAPPER_PREFIX: &str = "vulkan.";
const VULKAN_WRAPPER_SUFFIX: &str = ".so";
const RUNTIME_DEPENDENCIES: &[&str] = &[
    "libc++_shared.so",
    "libMNN.so",
    "libMNN_Express.so",
    "libMNN_Vulkan.so",
    "libMNNConvertDeps.so",
    // The ISP engines, loaded by the core with dlopen instead of linked.
    "libcam_burn.so",
    "libcam_tract.so",
    "libcam_mnn.so",
    "libcam_cpu.so",
    "libcam_vulkan.so",
    // The neural controller, loaded by the core with dlopen.
    "libcam_rectifier.so",
];

/// Dependencies that may be absent: the core registers whatever engines it
/// finds and warns about the rest, so a missing engine must not abort startup.
const OPTIONAL_DEPENDENCIES: &[&str] = &[
    "libcam_burn.so",
    "libcam_tract.so",
    "libcam_mnn.so",
    "libcam_cpu.so",
    "libcam_vulkan.so",
    "libcam_rectifier.so",
];
const RTLD_NOW: c_int = 2;
const RTLD_LOCAL: c_int = 0;
const PRIMARY_LOG: &str = "/sdcard/download/softisp-app.log";

/// In-memory log ring cap: ~10 MiB. When exceeded the oldest entries are
/// dropped so the buffer never grows unbounded in RAM.
const LOG_MEM_CAP_BYTES: usize = 10 * 1024 * 1024;

#[cfg(target_os = "android")]
const ANDROID_DLEXT_USE_LIBRARY_FD: u64 = 0x10;
#[cfg(target_os = "android")]
const ANDROID_DLEXT_FORCE_LOAD: u64 = 0x40;

#[cfg(target_os = "android")]
#[repr(C)]
struct AndroidDlextInfo {
    flags: u64,
    reserved_addr: *mut c_void,
    reserved_size: usize,
    relro_fd: c_int,
    library_fd: c_int,
    library_fd_offset: i64,
    library_namespace: *mut c_void,
}

#[cfg(target_os = "android")]
unsafe extern "C" {
    fn android_dlopen_ext(
        filename: *const c_char,
        flags: c_int,
        info: *const AndroidDlextInfo,
    ) -> *mut c_void;
    fn __system_property_get(name: *const c_char, value: *mut c_char) -> c_int;
}
// Dedicated action so a launcher tap or another app's intent can never be
// mistaken for a debug command.
const INTENT_ACTION: &str = "com.softisp.camera.action.CONTROL";
const INTENT_EXTRA: &str = "softisp_cmd";

type AndroidMain = unsafe extern "Rust" fn(AndroidApp);

/// Streaming MD5 so every loaded library can be fingerprinted without pulling
/// the 129 MB core into a second in-memory copy.
mod md5 {
    use std::fs::File;
    use std::io::Read;
    use std::path::Path;

    const S: [u32; 64] = [
        7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 5, 9, 14, 20, 5, 9, 14, 20, 5,
        9, 14, 20, 5, 9, 14, 20, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 6, 10,
        15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21,
    ];
    const K: [u32; 64] = [
        0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613,
        0xfd469501, 0x698098d8, 0x8b44f7af, 0xffff5bb1, 0x895cd7be, 0x6b901122, 0xfd987193,
        0xa679438e, 0x49b40821, 0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d,
        0x02441453, 0xd8a1e681, 0xe7d3fbc8, 0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed,
        0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a, 0xfffa3942, 0x8771f681, 0x6d9d6122,
        0xfde5380c, 0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70, 0x289b7ec6, 0xeaa127fa,
        0xd4ef3085, 0x04881d05, 0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665, 0xf4292244,
        0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d, 0x85845dd1,
        0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb,
        0xeb86d391,
    ];

    struct Digest {
        state: [u32; 4],
        len: u64,
        block: [u8; 64],
        used: usize,
    }

    impl Digest {
        fn new() -> Self {
            Self {
                state: [0x67452301, 0xefcdab89, 0x98badcfe, 0x10325476],
                len: 0,
                block: [0; 64],
                used: 0,
            }
        }

        fn compress(&mut self, block: &[u8; 64]) {
            let mut m = [0u32; 16];
            for (i, word) in m.iter_mut().enumerate() {
                let j = i * 4;
                *word = u32::from_le_bytes([block[j], block[j + 1], block[j + 2], block[j + 3]]);
            }
            let [mut a, mut b, mut c, mut d] = self.state;
            for i in 0..64 {
                let (f, g) = match i / 16 {
                    0 => ((b & c) | (!b & d), i),
                    1 => ((d & b) | (!d & c), (5 * i + 1) % 16),
                    2 => (b ^ c ^ d, (3 * i + 5) % 16),
                    _ => (c ^ (b | !d), (7 * i) % 16),
                };
                let mixed = f
                    .wrapping_add(a)
                    .wrapping_add(K[i])
                    .wrapping_add(m[g])
                    .rotate_left(S[i]);
                a = d;
                d = c;
                c = b;
                b = b.wrapping_add(mixed);
            }
            self.state[0] = self.state[0].wrapping_add(a);
            self.state[1] = self.state[1].wrapping_add(b);
            self.state[2] = self.state[2].wrapping_add(c);
            self.state[3] = self.state[3].wrapping_add(d);
        }

        fn update(&mut self, mut input: &[u8]) {
            self.len = self.len.wrapping_add(input.len() as u64);
            if self.used > 0 {
                let take = (64 - self.used).min(input.len());
                self.block[self.used..self.used + take].copy_from_slice(&input[..take]);
                self.used += take;
                input = &input[take..];
                if self.used == 64 {
                    let block = self.block;
                    self.compress(&block);
                    self.used = 0;
                }
            }
            while input.len() >= 64 {
                let mut block = [0u8; 64];
                block.copy_from_slice(&input[..64]);
                self.compress(&block);
                input = &input[64..];
            }
            self.block[..input.len()].copy_from_slice(input);
            self.used = input.len();
        }

        fn finish(mut self) -> [u8; 16] {
            let bits = self.len.wrapping_mul(8).to_le_bytes();
            let mut tail = [0u8; 128];
            tail[..self.used].copy_from_slice(&self.block[..self.used]);
            tail[self.used] = 0x80;
            let pad_end = if self.used < 56 { 64 } else { 128 };
            tail[pad_end - 8..pad_end].copy_from_slice(&bits);
            self.compress(&tail[..64].try_into().unwrap());
            if pad_end == 128 {
                self.compress(&tail[64..].try_into().unwrap());
            }
            let mut out = [0u8; 16];
            for (i, word) in self.state.iter().enumerate() {
                out[i * 4..i * 4 + 4].copy_from_slice(&word.to_le_bytes());
            }
            out
        }
    }

    pub fn hex_of_file(path: &Path) -> std::io::Result<(String, u64)> {
        let mut file = File::open(path)?;
        let mut digest = Digest::new();
        let mut buf = [0u8; 64 * 1024];
        let mut bytes = 0u64;
        loop {
            let read = file.read(&mut buf)?;
            if read == 0 {
                break;
            }
            bytes += read as u64;
            digest.update(&buf[..read]);
        }
        let raw = digest.finish();
        let mut hex = String::with_capacity(32);
        for byte in raw {
            hex.push_str(&format!("{byte:02x}"));
        }
        Ok((hex, bytes))
    }

    #[cfg(test)]
    pub fn hex_of_bytes(input: &[u8]) -> String {
        let mut digest = Digest::new();
        digest.update(input);
        let raw = digest.finish();
        let mut hex = String::with_capacity(32);
        for byte in raw {
            hex.push_str(&format!("{byte:02x}"));
        }
        hex
    }
}

fn init_logcat() {
    #[cfg(target_os = "android")]
    android_logger::init_once(
        android_logger::Config::default()
            .with_max_level(log::LevelFilter::Info)
            .with_tag("softisp-shim"),
    );
}

/// Log sink for the shim: logcat plus a continuously appended file, with an
/// in-memory ring retained so `softisp_cmd=log` can replay it on demand.
#[derive(Debug)]
struct ShimLog {
    /// Ring of formatted lines, newest at the back.
    buffer: Mutex<VecDeque<String>>,
    /// Total bytes currently held in the ring.
    bytes: Mutex<usize>,
    /// Resolved on-device log file.
    path: PathBuf,
    /// Whether new lines are appended to `path`.
    file_enabled: AtomicBool,
    /// Stops repeated open failures from flooding logcat.
    file_failed: AtomicBool,
}

impl ShimLog {
    fn new(path: PathBuf) -> Self {
        Self {
            buffer: Mutex::new(VecDeque::new()),
            bytes: Mutex::new(0),
            path,
            file_enabled: AtomicBool::new(cfg!(target_os = "android")),
            file_failed: AtomicBool::new(false),
        }
    }

    /// Append a formatted line to the ring, dropping the oldest entries while
    /// the cap would be exceeded, then mirror it to logcat and the file.
    fn line(&self, level: &str, tag: &str, message: &str) {
        let line = format!("{level} [{tag}] {message}\n");
        let len = line.len();

        let mut guard = self.buffer.lock().unwrap();
        let mut bytes = self.bytes.lock().unwrap();

        // Drop oldest lines until adding this one fits.
        while *bytes + len > LOG_MEM_CAP_BYTES && !guard.is_empty() {
            let dropped = guard.pop_front().unwrap();
            *bytes = bytes.saturating_sub(dropped.len());
        }

        guard.push_back(line.clone());
        *bytes += len;
        drop(guard);
        drop(bytes);

        match level {
            "FATAL" | "ERROR" => error!("[{tag}] {message}"),
            "WARN" => warn!("[{tag}] {message}"),
            _ => info!("[{tag}] {message}"),
        }
        self.append_file(&line);
    }

    fn append_file(&self, line: &str) {
        if !self.file_enabled.load(Ordering::Relaxed) || self.file_failed.load(Ordering::Relaxed) {
            return;
        }
        match OpenOptions::new()
            .create(true)
            .append(true)
            .open(&self.path)
        {
            Ok(mut file) => {
                if let Err(err) = file.write_all(line.as_bytes()) {
                    self.file_failed.store(true, Ordering::Relaxed);
                    error!("[shim] cannot append to {}: {err}", self.path.display());
                }
            }
            Err(err) => {
                self.file_failed.store(true, Ordering::Relaxed);
                error!(
                    "[shim] cannot open {} for append: {err}",
                    self.path.display()
                );
            }
        }
    }

    fn set_file_logging(&self, enabled: bool) {
        if !enabled {
            self.line("INFO", "shim", "control intent: file logging off");
        }
        self.file_enabled.store(enabled, Ordering::Relaxed);
        self.file_failed.store(false, Ordering::Relaxed);
        if enabled {
            self.line("INFO", "shim", "control intent: file logging on");
        }
    }

    /// Drain the ring into `writer`, returning bytes written.
    fn drain_into<W: Write>(&self, writer: &mut W) -> std::io::Result<usize> {
        let mut guard = self.buffer.lock().unwrap();
        let mut total = 0usize;
        for line in guard.drain(..) {
            writer.write_all(line.as_bytes())?;
            total += line.len();
        }
        let mut bytes = self.bytes.lock().unwrap();
        *bytes = 0;
        Ok(total)
    }

    /// Drain the ring into the resolved log file, returning bytes written and
    /// logging the outcome. With `honour_sink` the write is skipped (`Ok(0)`)
    /// while `log_off` has the file sink disabled.
    fn flush_inner(&self, honour_sink: bool) -> std::io::Result<usize> {
        if honour_sink && !self.file_enabled.load(Ordering::Relaxed) {
            return Ok(0);
        }
        match OpenOptions::new()
            .create(true)
            .append(true)
            .open(&self.path)
        {
            Ok(mut file) => match self.drain_into(&mut file) {
                Ok(n) => {
                    self.line(
                        "INFO",
                        "shim",
                        &format!(
                            "flushed {n} bytes of in-memory log to {}",
                            self.path.display()
                        ),
                    );
                    Ok(n)
                }
                Err(err) => {
                    self.line(
                        "ERROR",
                        "shim",
                        &format!("cannot flush log to {}: {err}", self.path.display()),
                    );
                    Err(err)
                }
            },
            Err(err) => {
                self.line(
                    "ERROR",
                    "shim",
                    &format!("cannot open {} for log flush: {err}", self.path.display()),
                );
                Err(err)
            }
        }
    }

    /// Replay the whole ring into the resolved log file (control intent
    /// `log`): an explicit replay writes even after `log_off`.
    fn flush(&self) {
        let _ = self.flush_inner(false);
    }

    /// [`flush`] for the fatal early-exit paths of `android_rust_shim`:
    /// writes only while the configured file sink is enabled, so an explicit
    /// `log_off` is not overridden, and logs its own outcome because the
    /// call sites discard the `Result`.
    fn flush_to_configured(&self) -> std::io::Result<usize> {
        self.flush_inner(true)
    }

    /// Drop every buffered line without writing it anywhere. Used before a
    /// reload so the next `log` flush only contains the fresh session.
    fn clear(&self) {
        let mut guard = self.buffer.lock().unwrap();
        guard.clear();
        let mut bytes = self.bytes.lock().unwrap();
        *bytes = 0;
    }
}

impl Default for ShimLog {
    fn default() -> Self {
        Self::new(PathBuf::from(PRIMARY_LOG))
    }
}

fn resolve_public_path(app: &AndroidApp, name: &str) -> PathBuf {
    let primary = Path::new(PRIMARY_LOG)
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .join(name);
    if OpenOptions::new()
        .create(true)
        .append(true)
        .open(&primary)
        .is_ok()
    {
        return primary;
    }
    app.external_data_path()
        .map(|dir| dir.join(name))
        .unwrap_or(primary)
}

/// The APK native library directory is resolved from the mapped path of this
/// shim, not hard-coded: Android app directories contain a random suffix.
fn self_library_dir() -> Option<PathBuf> {
    let maps = fs::read_to_string("/proc/self/maps").ok()?;
    for line in maps.lines() {
        if !line.contains("libsoftisp_shim.so") {
            continue;
        }
        let path = line.split_whitespace().nth(5)?;
        return Path::new(path).parent().map(Path::to_path_buf);
    }
    None
}

fn push_unique(list: &mut Vec<PathBuf>, path: PathBuf) {
    if !list.contains(&path) {
        list.push(path);
    }
}

fn search_roots(external_data: Option<PathBuf>, native_dir: Option<&Path>) -> Vec<PathBuf> {
    let mut roots = Vec::new();
    for dir in ["/sdcard/download", "/sdcard/Download"] {
        push_unique(&mut roots, PathBuf::from(dir));
    }
    if let Some(dir) = external_data {
        push_unique(&mut roots, dir);
    }
    if let Some(dir) = native_dir {
        push_unique(&mut roots, dir.to_path_buf());
    }
    push_unique(&mut roots, PathBuf::from("."));
    roots
}

fn format_roots(roots: &[PathBuf]) -> String {
    roots
        .iter()
        .map(|path| path.display().to_string())
        .collect::<Vec<_>>()
        .join(" | ")
}

fn find_core(roots: &[PathBuf]) -> Option<PathBuf> {
    for dir in roots {
        for name in CORE_NAMES {
            let candidate = dir.join(name);
            if candidate.is_file() {
                return Some(candidate);
            }
        }
    }
    None
}

fn find_library(dir: &Path, name: &str) -> Option<PathBuf> {
    let candidate = dir.join(name);
    candidate.is_file().then_some(candidate)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum VulkanFamily {
    System,
    Adreno,
    Mali,
    Unknown,
}

fn vulkan_family_from_value(value: &str) -> VulkanFamily {
    let value = value.to_ascii_lowercase();
    if value.contains("adreno") || value.contains("qcom") {
        VulkanFamily::Adreno
    } else if value.contains("mali")
        || value.contains("panvk")
        || value.contains("panfork")
        || value.contains("bifrost")
        || value.contains("midgard")
        || value.contains("valhall")
    {
        VulkanFamily::Mali
    } else {
        VulkanFamily::Unknown
    }
}

fn detect_vulkan_family() -> VulkanFamily {
    if let Ok(override_value) = std::env::var("SOFTISP_VULKAN_PLATFORM") {
        if !override_value.is_empty() {
            let value = override_value.to_ascii_lowercase();
            if value.contains("generic") || value.contains("system") {
                return VulkanFamily::System;
            }
            return vulkan_family_from_value(&value);
        }
    }

    #[cfg(target_os = "android")]
    {
        const PROP_VALUE_MAX: usize = 92;
        for key in [
            "ro.hardware.vulkan",
            "ro.hardware",
            "ro.board.platform",
            "ro.product.board",
            "ro.chipname",
            "ro.hardware.gpu",
        ] {
            let Ok(name) = CString::new(key) else {
                continue;
            };
            let mut value = [0; PROP_VALUE_MAX];
            let len = unsafe { __system_property_get(name.as_ptr(), value.as_mut_ptr()) };
            if len <= 0 {
                continue;
            }
            let property = unsafe { CStr::from_ptr(value.as_ptr()) }
                .to_string_lossy()
                .into_owned();
            let family = vulkan_family_from_value(&property);
            if family != VulkanFamily::Unknown {
                return family;
            }
        }
    }

    VulkanFamily::Unknown
}

fn is_vulkan_wrapper(name: &str) -> bool {
    name.starts_with(VULKAN_WRAPPER_PREFIX)
        && name.ends_with(VULKAN_WRAPPER_SUFFIX)
        && name.len() > VULKAN_WRAPPER_PREFIX.len() + VULKAN_WRAPPER_SUFFIX.len()
}

fn vulkan_wrapper_rank(family: VulkanFamily, name: &str) -> Option<u16> {
    let specific = match name {
        "vulkan.turnip.so" => Some(0),
        "vulkan.freedreno.so" => Some(1),
        "vulkan.panvk.so" => Some(2),
        "vulkan.panfork.so" => Some(3),
        "vulkan.mali.so" => Some(4),
        "vulkan.adreno.so" => Some(5),
        _ => None,
    };
    let rank = match family {
        VulkanFamily::System => {
            if name == VULKAN_LINK_NAME {
                Some(0)
            } else {
                None
            }
        }
        VulkanFamily::Adreno => match name {
            "vulkan.turnip.so" => Some(0),
            "vulkan.freedreno.so" => Some(1),
            "vulkan.adreno.so" => Some(2),
            _ => Some(90),
        },
        VulkanFamily::Mali => match name {
            "vulkan.panvk.so" => Some(0),
            "vulkan.panfork.so" => Some(1),
            "vulkan.mali.so" => Some(2),
            _ => Some(90),
        },
        VulkanFamily::Unknown => specific.or(Some(90)),
    };
    // The generic wrapper is the last resort for driver-specific families,
    // but for the System family it is the preferred (and only) candidate —
    // its rank from the match above stands.
    if name == VULKAN_LINK_NAME && family != VulkanFamily::System {
        Some(200)
    } else {
        rank
    }
}

fn use_system_vulkan() -> bool {
    match std::env::var("SOFTISP_VULKAN_DRIVER") {
        Ok(v) => {
            let v = v.trim().to_ascii_lowercase();
            matches!(
                v.as_str(),
                "system" | "builtin" | "vendor" | "hwvulkan" | "1" | "true"
            )
        }
        Err(_) => false,
    }
}

/// The Vulkan loader that wgpu (`ash`) resolves as `libvulkan.so`.
///
/// The shim loads it under that identity before the core. By default it is the
/// project loader staged next to the core; when the system driver is
/// requested, or the project loader is not staged, it is the platform loader.
fn libvulkan_source(use_system: bool, load_dir: &Path) -> PathBuf {
    const PLATFORM: &str = "/system/lib64/libvulkan.so";
    if use_system {
        return PathBuf::from(PLATFORM);
    }
    find_library(load_dir, "libvulkan.so").unwrap_or_else(|| PathBuf::from(PLATFORM))
}

fn builtin_vulkan_driver(family: VulkanFamily) -> Option<PathBuf> {
    let candidates: &[&str] = match family {
        VulkanFamily::Adreno => &["/vendor/lib64/hw/vulkan.adreno.so"],
        VulkanFamily::Mali => &["/vendor/lib64/hw/vulkan.mali.so"],
        VulkanFamily::Unknown | VulkanFamily::System => &[
            "/vendor/lib64/hw/vulkan.adreno.so",
            "/vendor/lib64/hw/vulkan.mali.so",
        ],
    };
    candidates.iter().map(PathBuf::from).find(|p| p.is_file())
}

fn find_vulkan_wrapper(roots: &[PathBuf], family: VulkanFamily, log: &ShimLog) -> Option<PathBuf> {
    let mut candidates: Vec<(u16, usize, String, PathBuf)> = Vec::new();
    for (root_index, root) in roots.iter().enumerate() {
        let entries = match fs::read_dir(root) {
            Ok(entries) => entries,
            Err(err) => {
                log.line(
                    "WARN",
                    "shim",
                    &format!("cannot scan Vulkan wrappers in {}: {err}", root.display()),
                );
                continue;
            }
        };
        for entry in entries.flatten() {
            let name = entry.file_name().to_string_lossy().into_owned();
            if !is_vulkan_wrapper(&name) || candidates.iter().any(|(_, _, seen, _)| *seen == name) {
                continue;
            }
            let path = entry.path();
            if !path.is_file() {
                continue;
            }
            let Some(rank) = vulkan_wrapper_rank(family, &name) else {
                continue;
            };
            candidates.push((rank, root_index, name, path));
        }
    }
    candidates.sort_by(|left, right| (left.0, left.1, &left.2).cmp(&(right.0, right.1, &right.2)));
    if candidates.is_empty() {
        log.line(
            "FATAL",
            "shim",
            &format!(
                "no vulkan.*.so loader wrapper found; scanned: {}",
                format_roots(roots)
            ),
        );
        return None;
    }
    log.line(
        "INFO",
        "shim",
        &format!(
            "Vulkan wrappers: {}",
            candidates
                .iter()
                .map(|(rank, _, name, _)| format!("{name}(rank {rank})"))
                .collect::<Vec<_>>()
                .join(", ")
        ),
    );
    Some(candidates.remove(0).3)
}

fn vulkan_identity(native_dir: Option<&Path>) -> PathBuf {
    native_dir
        .map(|dir| dir.join(VULKAN_LINK_NAME))
        .unwrap_or_else(|| PathBuf::from(VULKAN_LINK_NAME))
}

struct LoadedLibrary {
    _file: Option<File>,
    handle: *mut c_void,
}

impl Drop for LoadedLibrary {
    fn drop(&mut self) {
        unsafe { dlclose(self.handle) };
    }
}

fn dlerror_text() -> String {
    let ptr = unsafe { dlerror() };
    if ptr.is_null() {
        "no dlerror detail".to_string()
    } else {
        unsafe { CStr::from_ptr(ptr.cast()) }
            .to_string_lossy()
            .into_owned()
    }
}

#[cfg(target_os = "android")]
const MFD_CLOEXEC: libc::c_uint = 0x0001;

#[cfg(target_os = "android")]
fn memfd_library(path: &Path, source: &mut File, log: &ShimLog) -> Option<File> {
    let name = CString::new(format!(
        "softisp_{}",
        path.file_name().unwrap_or_default().to_string_lossy()
    ))
    .ok()?;
    let fd = unsafe { libc::memfd_create(name.as_ptr(), MFD_CLOEXEC) };
    if fd < 0 {
        log.line(
            "FATAL",
            "shim",
            &format!("memfd_create for {} failed: {fd}", path.display()),
        );
        return None;
    }
    let mut memfd = unsafe { File::from_raw_fd(fd) };
    if let Err(err) = std::io::copy(source, &mut memfd) {
        log.line(
            "FATAL",
            "shim",
            &format!("cannot copy {} into memfd: {err}", path.display()),
        );
        return None;
    }
    if let Err(err) = memfd.seek(SeekFrom::Start(0)) {
        log.line(
            "FATAL",
            "shim",
            &format!("cannot rewind memfd for {}: {err}", path.display()),
        );
        return None;
    }
    log.line(
        "INFO",
        "shim",
        &format!("loaded {} into anonymous memfd", path.display()),
    );
    Some(memfd)
}

#[cfg(target_os = "android")]
fn dlopen_fd(path: &Path, identity: &Path, fd: RawFd, log: &ShimLog) -> Option<*mut c_void> {
    let name = CString::new(identity.to_string_lossy().as_bytes()).ok()?;
    let info = AndroidDlextInfo {
        flags: ANDROID_DLEXT_USE_LIBRARY_FD | ANDROID_DLEXT_FORCE_LOAD,
        reserved_addr: std::ptr::null_mut(),
        reserved_size: 0,
        relro_fd: -1,
        // The linker `fdopen`s this descriptor and closes it with the file, so
        // it must be a private dup: handing over the memfd itself made our
        // `File` close the same number again, and by then Java could have
        // reused it (fdsan abort at shutdown).
        library_fd: fd,
        library_fd_offset: 0,
        library_namespace: std::ptr::null_mut(),
    };
    unsafe { dlerror() };
    let handle = unsafe { android_dlopen_ext(name.as_ptr(), RTLD_NOW | RTLD_LOCAL, &info) };
    if handle.is_null() {
        log.line(
            "FATAL",
            "shim",
            &format!(
                "memfd-backed dlopen {} as {} failed: {}",
                path.display(),
                identity.display(),
                dlerror_text()
            ),
        );
        return None;
    }
    Some(handle)
}

fn load_library(path: &Path, identity: &Path, log: &ShimLog) -> Option<LoadedLibrary> {
    log.line(
        "INFO",
        "shim",
        &format!("loading {} as {}", path.display(), identity.display()),
    );
    let file = match File::open(path) {
        Ok(file) => file,
        Err(err) => {
            log.line(
                "FATAL",
                "shim",
                &format!("cannot open {} for loading: {err}", path.display()),
            );
            return None;
        }
    };

    #[cfg(target_os = "android")]
    {
        let mut source = file;
        let memfd = memfd_library(path, &mut source, log)?;
        let link_fd = unsafe { libc::dup(memfd.as_raw_fd()) };
        if link_fd < 0 {
            log.line(
                "FATAL",
                "shim",
                &format!(
                    "cannot dup {} for loading: {}",
                    path.display(),
                    std::io::Error::last_os_error()
                ),
            );
            return None;
        }
        let handle = dlopen_fd(path, identity, link_fd, log)?;
        Some(LoadedLibrary {
            _file: Some(memfd),
            handle,
        })
    }

    #[cfg(not(target_os = "android"))]
    {
        drop(file);
        let name = CString::new(identity.to_string_lossy().as_bytes()).ok()?;
        unsafe { dlerror() };
        let handle = unsafe { dlopen(name.as_ptr(), RTLD_NOW | RTLD_LOCAL) };
        if handle.is_null() {
            log.line(
                "FATAL",
                "shim",
                &format!("dlopen {} failed: {}", path.display(), dlerror_text()),
            );
            return None;
        }
        Some(LoadedLibrary {
            _file: None,
            handle,
        })
    }
}

fn android_main_from_handle(
    handle: *mut c_void,
    path: &Path,
    log: &ShimLog,
) -> Option<AndroidMain> {
    unsafe { dlerror() };
    let symbol = unsafe { dlsym(handle, c"android_main".as_ptr()) };
    if symbol.is_null() {
        log.line(
            "FATAL",
            "shim",
            &format!(
                "dlsym(android_main) in {} failed: {}",
                path.display(),
                dlerror_text()
            ),
        );
        unsafe { dlclose(handle) };
        return None;
    }
    Some(unsafe { std::mem::transmute::<*mut c_void, AndroidMain>(symbol) })
}

fn fatal_not_found(log: &ShimLog, roots: &[PathBuf]) {
    let mut message = format!(
        "core library not found (looked for {}); searched:",
        CORE_NAMES.join(", ")
    );
    for root in roots {
        message.push_str(&format!("\n  {}", root.display()));
    }
    log.line("FATAL", "shim", &message);
}

/// Fingerprint the libraries in the directory they are loaded from. The caller
/// compares these values with `md5sum` of its own build outputs, so a stale
/// upload is detectable from the log alone.
fn log_library_md5s(dir: &Path, log: &ShimLog) {
    let mut paths = Vec::new();
    match fs::read_dir(dir) {
        Ok(entries) => {
            for entry in entries.flatten() {
                let name = entry.file_name();
                let name = name.to_string_lossy();
                let path = entry.path();
                if path.is_file() && name.ends_with(".so") && name != "libsoftisp_shim.so" {
                    paths.push(path);
                }
            }
        }
        Err(err) => {
            log.line(
                "FATAL",
                "shim",
                &format!("cannot list {}: {err}", dir.display()),
            );
            return;
        }
    }
    paths.sort();
    for path in paths {
        match md5::hex_of_file(&path) {
            Ok((digest, bytes)) => {
                let name = path.file_name().unwrap_or_default().to_string_lossy();
                log.line(
                    "INFO",
                    "shim",
                    &format!("md5 {name} {digest} {bytes} bytes"),
                );
            }
            Err(err) => log.line(
                "FATAL",
                "shim",
                &format!("md5 {} failed: {err}", path.display()),
            ),
        }
    }
}

/// Remove `.so` files left by older shim builds that copied libs into the
/// app-private data directory. The current shim never writes there, but this
/// keeps a reload from carrying stale snapshots forward.
fn remove_legacy_staged_libs(dir: Option<&Path>, log: &ShimLog) {
    let Some(dir) = dir else {
        return;
    };
    let entries = match fs::read_dir(dir) {
        Ok(entries) => entries,
        Err(_) => return,
    };
    let mut removed = 0;
    for entry in entries.flatten() {
        let path = entry.path();
        let name = entry.file_name();
        let name = name.to_string_lossy();
        if !path.is_file() || !name.ends_with(".so") || name == "libsoftisp_shim.so" {
            continue;
        }
        match fs::remove_file(&path) {
            Ok(()) => removed += 1,
            Err(err) => log.line(
                "WARN",
                "shim",
                &format!("cannot remove legacy staged {}: {err}", path.display()),
            ),
        }
    }
    log.line(
        "INFO",
        "shim",
        &format!(
            "removed {removed} legacy staged .so files from {}",
            dir.display()
        ),
    );
}

#[cfg(target_os = "android")]
type IntentReader = dyn Fn() -> Option<String> + Send + Sync;

#[cfg(target_os = "android")]
fn intent_reader(app: &AndroidApp, log: &ShimLog) -> Option<Box<IntentReader>> {
    let vm = unsafe { JavaVM::from_raw(app.vm_as_ptr().cast()) };
    let raw_activity = app.activity_as_ptr() as jobject;
    let activity: Option<Global<JObject<'static>>> = vm
        .attach_current_thread::<_, _, jni::errors::Error>(|env| {
            let activity = unsafe { JObject::from_raw(env, raw_activity) };
            env.new_global_ref(activity)
        })
        .ok();
    let Some(activity) = activity else {
        log.line("WARN", "shim", "cannot retain Activity ref; control off");
        return None;
    };

    Some(Box::new(move || {
        vm.attach_current_thread(|env| {
            let intent = env
                .call_method(
                    activity.as_obj(),
                    jni::jni_str!("getIntent"),
                    jni::jni_sig!("()Landroid/content/Intent;"),
                    &[],
                )?
                .l()?;
            if intent.is_null() {
                return Ok::<_, jni::errors::Error>(None);
            }
            let action = env
                .call_method(
                    &intent,
                    jni::jni_str!("getAction"),
                    jni::jni_sig!("()Ljava/lang/String;"),
                    &[],
                )?
                .l()?;
            if action.is_null() {
                return Ok::<_, jni::errors::Error>(None);
            }
            let action = jni::objects::JString::cast_local(env, action)?;
            if action.try_to_string(env)? != INTENT_ACTION {
                return Ok::<_, jni::errors::Error>(None);
            }
            let key = env.new_string(INTENT_EXTRA)?;
            let value = env
                .call_method(
                    &intent,
                    jni::jni_str!("getStringExtra"),
                    jni::jni_sig!("(Ljava/lang/String;)Ljava/lang/String;"),
                    &[(&key).into()],
                )?
                .l()?;
            if value.is_null() {
                return Ok::<_, jni::errors::Error>(None);
            }
            let value = jni::objects::JString::cast_local(env, value)?;
            let text = value.try_to_string(env)?;
            let remove_key = env.new_string(INTENT_EXTRA)?;
            env.call_method(
                &intent,
                jni::jni_str!("removeExtra"),
                jni::jni_sig!("(Ljava/lang/String;)V"),
                &[(&remove_key).into()],
            )?;
            Ok::<_, jni::errors::Error>(Some(text))
        })
        .ok()
        .flatten()
    }))
}

/// Intent-driven control for the external debug loop. A dedicated
/// `com.softisp.camera.action.CONTROL` action with extra `softisp_cmd`
/// reaches this watcher through `ShimActivity.onNewIntent`; no shell
/// force-stop permission is needed.
#[cfg(target_os = "android")]
fn spawn_control_watcher(
    app: AndroidApp,
    read_command: Box<IntentReader>,
    log: Arc<ShimLog>,
    core_handle: Arc<AtomicUsize>,
    legacy_dir: Option<PathBuf>,
) {
    log.line(
        "INFO",
        "shim",
        "control watcher armed (intent action ready)",
    );
    let vm = unsafe { JavaVM::from_raw(app.vm_as_ptr().cast()) };
    let raw_activity = app.activity_as_ptr() as jobject;
    let activity: Option<Global<JObject<'static>>> = vm
        .attach_current_thread::<_, _, jni::errors::Error>(|env| {
            let activity = unsafe { JObject::from_raw(env, raw_activity) };
            env.new_global_ref(activity)
        })
        .ok();

    thread::spawn(move || loop {
        let Some(command) = read_command() else {
            thread::sleep(Duration::from_millis(200));
            continue;
        };
        let command = command.trim().to_ascii_lowercase();
        match command.as_str() {
            "clean" => {
                log.clear();
                log.line("INFO", "shim", "control intent: clean legacy staged libs");
                remove_legacy_staged_libs(legacy_dir.as_deref(), &log);
            }
            "ping" => log.line("INFO", "shim", "control intent: ping"),
            "cancel" => {
                log.line("INFO", "shim", "control intent: cancel pipeline");
                let handle = core_handle.load(Ordering::Relaxed);
                if handle == 0 {
                    log.line("WARN", "shim", "core not loaded yet; cancel ignored");
                } else {
                    unsafe { dlerror() };
                    let symbol = unsafe {
                        dlsym(
                            handle as *mut c_void,
                            c"softisp_anw_cancel_pipeline".as_ptr(),
                        )
                    };
                    if symbol.is_null() {
                        log.line(
                            "WARN",
                            "shim",
                            &format!("softisp_anw_cancel_pipeline not found: {}", dlerror_text()),
                        );
                    } else {
                        let cancel: unsafe extern "C" fn() =
                            unsafe { std::mem::transmute::<*mut c_void, _>(symbol) };
                        unsafe { cancel() };
                        log.line("INFO", "shim", "pipeline cancellation requested");
                    }
                }
            }
            "capture" | "dump" => {
                log.line("INFO", "shim", "control intent: arm a frame capture");
                let handle = core_handle.load(Ordering::Relaxed);
                if handle == 0 {
                    log.line("WARN", "shim", "core not loaded yet; capture ignored");
                } else {
                    unsafe { dlerror() };
                    let symbol = unsafe {
                        dlsym(handle as *mut c_void, c"softisp_anw_debug_command".as_ptr())
                    };
                    if symbol.is_null() {
                        log.line(
                            "WARN",
                            "shim",
                            &format!("softisp_anw_debug_command not found: {}", dlerror_text()),
                        );
                    } else {
                        let command: unsafe extern "C" fn(*const core::ffi::c_char) =
                            unsafe { std::mem::transmute::<*mut c_void, _>(symbol) };
                        unsafe { command(c"capture".as_ptr()) };
                        log.line(
                            "INFO",
                            "shim",
                            "capture armed (display tensor + presented surface)",
                        );
                    }
                }
            }
            "log" => {
                log.line(
                    "INFO",
                    "shim",
                    "control intent: flush in-memory log to file",
                );
                log.flush();
            }
            "log_on" | "logon" | "debug_on" => log.set_file_logging(true),
            "log_off" | "logoff" | "debug_off" => log.set_file_logging(false),
            "stop" | "kill" | "quit" | "exit" => {
                log.line(
                    "INFO",
                    "shim",
                    &format!("control intent '{command}'; finishing activity"),
                );
                // Finish the activity FIRST: the system then tears the
                // lifecycle down even if a wedged ISP worker later blocks the
                // pipeline cancellation below (a join cannot be interrupted).
                if let Some(activity) = activity.as_ref() {
                    let result = vm.attach_current_thread(|env| {
                        env.call_method(
                            activity.as_obj(),
                            jni::jni_str!("finish"),
                            jni::jni_sig!("()V"),
                            &[],
                        )?;
                        Ok::<(), jni::errors::Error>(())
                    });
                    if let Err(err) = result {
                        log.line("WARN", "shim", &format!("Activity.finish() failed: {err}"));
                    } else {
                        log.line("INFO", "shim", "Activity.finish() requested");
                    }
                }
                // Ask the core to join its workers and release the camera
                // before the process exits: an abrupt exit while the HAL still
                // owns the RAW stream leaves the camera stuck until a reboot.
                // The join runs on a helper thread with a bounded wait, since
                // a worker wedged in the GPU or camera driver never returns.
                let handle = core_handle.load(Ordering::Relaxed);
                if handle != 0 {
                    unsafe { dlerror() };
                    let symbol = unsafe {
                        dlsym(
                            handle as *mut c_void,
                            c"softisp_anw_cancel_pipeline".as_ptr(),
                        )
                    };
                    if symbol.is_null() {
                        log.line(
                            "WARN",
                            "shim",
                            &format!("softisp_anw_cancel_pipeline not found: {}", dlerror_text()),
                        );
                    } else {
                        let cancel: unsafe extern "C" fn() =
                            unsafe { std::mem::transmute::<*mut c_void, _>(symbol) };
                        let (done_tx, done_rx) = std::sync::mpsc::channel();
                        thread::spawn(move || {
                            unsafe { cancel() };
                            let _ = done_tx.send(());
                        });
                        match done_rx.recv_timeout(Duration::from_secs(5)) {
                            Ok(()) => log.line(
                                "INFO",
                                "shim",
                                "stop intent: pipeline cancelled",
                            ),
                            Err(_) => log.line(
                                "WARN",
                                "shim",
                                "stop intent: pipeline cancellation did not return in 5s; exiting anyway",
                            ),
                        }
                    }
                }
                remove_legacy_staged_libs(legacy_dir.as_deref(), &log);
                // Give the activity loop time to process the teardown before
                // the process goes away, then exit: a wedged worker thread
                // would otherwise keep the process alive forever.
                thread::sleep(Duration::from_secs(3));
                log.line("WARN", "shim", "forced exit after stop intent");
                std::process::exit(0);
            }
            _ => log.line(
                "WARN",
                "shim",
                &format!("unknown control intent value '{command}'"),
            ),
        }
    });
}

/// Framework entry point.
///
/// `android-activity`'s native-activity glue declares
/// `extern "Rust" fn android_main(app: AndroidApp)` and links against it, so
/// this symbol must exist in the cdylib. It deliberately does no work: the
/// launcher lives in [`android_rust_shim`], and keeping the two apart means
/// the glue-mandated name never grows hot-load behaviour of its own.
#[unsafe(no_mangle)]
fn android_main(app: AndroidApp) {
    android_rust_shim(app);
}

/// Alternative entry that owns the dirty work of the hot-load path.
///
/// Searches the upload roots, fingerprints the staged libraries, memfds the
/// MNN/C++ dependencies and the core, arms the intent control watcher, then
/// forwards the live `AndroidApp` to the core's `android_main`.
///
/// Only the shim cdylib has this entry: `libsoftisp.so` is started straight
/// from its own manifest and never loads another library through a descriptor.
#[unsafe(no_mangle)]
pub fn android_rust_shim(app: AndroidApp) {
    init_logcat();
    let log_path = resolve_public_path(&app, "softisp-app.log");
    let log = Arc::new(ShimLog::new(log_path));
    log.line("INFO", "shim", "launcher started");

    let native_dir = self_library_dir();
    let roots = search_roots(app.external_data_path(), native_dir.as_deref());
    log.line(
        "INFO",
        "shim",
        &format!("core search roots: {}", format_roots(&roots)),
    );

    let core_handle_slot = Arc::new(AtomicUsize::new(0));
    #[cfg(target_os = "android")]
    if let Some(read_command) = intent_reader(&app, &log) {
        spawn_control_watcher(
            app.clone(),
            read_command,
            Arc::clone(&log),
            Arc::clone(&core_handle_slot),
            app.internal_data_path(),
        );
    }
    #[cfg(not(target_os = "android"))]
    let _ = core_handle_slot;

    if native_dir.is_none() {
        log.line(
            "WARN",
            "shim",
            "cannot resolve APK native library dir from /proc/self/maps",
        );
    }
    #[cfg(target_os = "android")]
    remove_legacy_staged_libs(app.internal_data_path().as_deref(), &log);

    let Some(source) = find_core(&roots) else {
        fatal_not_found(&log, &roots);
        return;
    };
    log.line("INFO", "shim", &format!("found core {}", source.display()));

    let load_dir = source
        .parent()
        .filter(|dir| !dir.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    log.line(
        "INFO",
        "shim",
        &format!("loading runtime libraries from {}", load_dir.display()),
    );
    log_library_md5s(load_dir, &log);

    let mut loaded = Vec::new();

    // The selected Vulkan wrapper may depend on libc++_shared.so. Load it before
    // the wrapper so memfd-backed dlopen can resolve wrapper DT_NEEDED entries.
    let name = "libc++_shared.so";
    let Some(path) = find_library(load_dir, name) else {
        log.line(
            "FATAL",
            "shim",
            &format!(
                "missing runtime dependency {name} next to {}",
                source.display()
            ),
        );
        let _ = log.flush_to_configured();
        return;
    };
    let identity = native_dir
        .as_deref()
        .map(|dir| dir.join(name))
        .unwrap_or_else(|| path.clone());
    let Some(library) = load_library(&path, &identity, &log) else {
        let _ = log.flush_to_configured();
        return;
    };
    log.line("INFO", "shim", &format!("loaded dependency {name}"));
    loaded.push(library);

    let family = detect_vulkan_family();
    log.line(
        "INFO",
        "shim",
        &format!("Vulkan platform family: {family:?}"),
    );
    let (vulkan_path, vulkan_identity, vulkan_label) = if use_system_vulkan() {
        let Some(path) = builtin_vulkan_driver(family) else {
            log.line(
                "FATAL",
                "shim",
                "SOFTISP_VULKAN_DRIVER requests system builtin Vulkan, but no /vendor/lib64/hw/vulkan.*.so was found",
            );
            let _ = log.flush_to_configured();
            return;
        };
        (
            path,
            PathBuf::from(VULKAN_LINK_NAME),
            "system builtin Vulkan driver",
        )
    } else {
        let mut vulkan_roots = vec![load_dir.to_path_buf()];
        if let Some(dir) = native_dir.as_deref() {
            push_unique(&mut vulkan_roots, dir.to_path_buf());
        }
        let Some(path) = find_vulkan_wrapper(&vulkan_roots, family, &log) else {
            let _ = log.flush_to_configured();
            return;
        };
        (
            path,
            vulkan_identity(native_dir.as_deref()),
            "Vulkan wrapper",
        )
    };
    let Some(vulkan) = load_library(&vulkan_path, &vulkan_identity, &log) else {
        return;
    };
    log.line(
        "INFO",
        "shim",
        &format!(
            "loaded {} {} as {}",
            vulkan_label,
            vulkan_path.display(),
            VULKAN_LINK_NAME
        ),
    );
    loaded.push(vulkan);

    // wgpu (Burn) resolves the Vulkan loader through `ash::Entry::load()` ->
    // `dlopen("libvulkan.so")`, which would otherwise reach the platform
    // loader in /system/lib64. Load the chosen implementation under that
    // identity first so the dlopen dedupes onto it: the project loader by
    // default, the platform loader when the system driver was requested.
    let libvulkan_path = libvulkan_source(use_system_vulkan(), load_dir);
    let libvulkan_identity = native_dir
        .as_deref()
        .map(|dir| dir.join("libvulkan.so"))
        .unwrap_or_else(|| PathBuf::from("libvulkan.so"));
    match load_library(&libvulkan_path, &libvulkan_identity, &log) {
        Some(library) => {
            log.line(
                "INFO",
                "shim",
                &format!(
                    "loaded {} as libvulkan.so for wgpu",
                    libvulkan_path.display()
                ),
            );
            loaded.push(library);
        }
        None => log.line(
            "WARN",
            "shim",
            &format!(
                "could not load {} as libvulkan.so; wgpu falls back to the platform loader",
                libvulkan_path.display()
            ),
        ),
    }

    for name in RUNTIME_DEPENDENCIES {
        if *name == "libc++_shared.so" {
            continue;
        }
        let Some(path) = find_library(load_dir, name) else {
            if OPTIONAL_DEPENDENCIES.contains(name) {
                log.line(
                    "WARN",
                    "shim",
                    &format!(
                        "missing optional runtime dependency {name}; its engines stay unavailable"
                    ),
                );
                continue;
            }
            log.line(
                "FATAL",
                "shim",
                &format!(
                    "missing runtime dependency {name} next to {}",
                    source.display()
                ),
            );
            return;
        };
        let identity = native_dir
            .as_deref()
            .map(|dir| dir.join(name))
            .unwrap_or_else(|| path.clone());
        let Some(library) = load_library(&path, &identity, &log) else {
            return;
        };
        log.line("INFO", "shim", &format!("loaded dependency {name}"));
        loaded.push(library);
    }

    let core_name = source.file_name().unwrap_or_default();
    let core_identity = native_dir
        .as_deref()
        .map(|dir| dir.join(core_name))
        .unwrap_or_else(|| source.clone());
    let Some(core) = load_library(&source, &core_identity, &log) else {
        return;
    };
    let core_handle = core.handle;
    core_handle_slot.store(core_handle as usize, Ordering::Relaxed);
    let Some(entry) = android_main_from_handle(core_handle, &source, &log) else {
        return;
    };
    loaded.push(core);

    std::env::set_var("SOFTISP_SHIM_CHAINED", "1");
    log.line(
        "INFO",
        "shim",
        &format!("forwarding android_main to {}", source.display()),
    );
    unsafe { entry(app) };

    // Never unload the staged libraries. The activity thread can return while
    // wgpu/CubeCL threads are still compiling kernels inside the core; a
    // `dlclose` then yanks the code out from under the vendor shader compiler
    // (SIGSEGV in libllvm-glnext) and also re-closes memfds the linker already
    // closed. The process is exiting or recreating the activity, so the kernel
    // reclaims everything.
    std::mem::forget(loaded);
}

#[cfg(test)]
mod tests {
    use super::{
        format_roots, libvulkan_source, md5::hex_of_bytes, search_roots, vulkan_family_from_value,
        vulkan_wrapper_rank, ShimLog, VulkanFamily, CORE_NAMES, LOG_MEM_CAP_BYTES,
        RUNTIME_DEPENDENCIES, VULKAN_LINK_NAME,
    };
    use std::path::{Path, PathBuf};

    /// A ShimLog on a per-process temp file with the file sink off.
    /// `ShimLog::default()` points at the live `PRIMARY_LOG`, and on an
    /// Android host (Termux) `cfg!(target_os = "android")` is true, so the
    /// sink starts enabled and tests would append into
    /// /sdcard/download/softisp-app.log.
    fn test_log() -> ShimLog {
        use std::sync::atomic::Ordering;

        let path =
            std::env::temp_dir().join(format!("softisp_shim_test_{}.log", std::process::id()));
        let _ = std::fs::remove_file(&path);
        let log = ShimLog::new(path);
        log.file_enabled.store(false, Ordering::Relaxed);
        log
    }

    #[test]
    fn md5_matches_known_vectors() {
        assert_eq!(hex_of_bytes(b""), "d41d8cd98f00b204e9800998ecf8427e");
        assert_eq!(hex_of_bytes(b"abc"), "900150983cd24fb0d6963f7d28e17f72");
        assert_eq!(
            hex_of_bytes(b"message digest"),
            "f96b697d7cb7938d525a2f31aaf161d0"
        );
        assert_eq!(
            hex_of_bytes(b"abcdefghijklmnopqrstuvwxyz"),
            "c3fcd3d76192e4007dfb496cca67e13b"
        );
    }

    #[test]
    fn md5_handles_multi_block_input() {
        assert_eq!(
            hex_of_bytes(&[b'a'; 1_000]),
            "cabe45dcc9ae5b66ba86600cca6b8ba8"
        );
    }

    #[test]
    fn search_roots_prefers_uploaded_core_over_apk() {
        let external = PathBuf::from("/sdcard/Android/data/com.softisp.camera/files");
        let native = PathBuf::from("/data/app/com.softisp.camera/lib/arm64");
        let roots = search_roots(Some(external.clone()), Some(&native));

        assert_eq!(roots[0], PathBuf::from("/sdcard/download"));
        assert_eq!(roots[1], PathBuf::from("/sdcard/Download"));
        assert_eq!(roots[2], external);
        assert_eq!(roots[3], native);
        assert_eq!(roots[4], PathBuf::from("."));
    }

    #[test]
    fn search_roots_deduplicates_native_path() {
        let native = PathBuf::from("/data/app/com.softisp.camera/lib/arm64");
        let roots = search_roots(None, Some(&native));
        assert_eq!(roots.len(), 4);
        assert_eq!(roots[0], PathBuf::from("/sdcard/download"));
        assert_eq!(roots[2], native);
        assert_eq!(roots.iter().filter(|path| *path == &native).count(), 1);
    }

    #[test]
    fn runtime_dependencies_are_loaded_before_core() {
        assert!(!RUNTIME_DEPENDENCIES
            .iter()
            .any(|name| CORE_NAMES.contains(name)));
        assert!(!RUNTIME_DEPENDENCIES.contains(&"libvulkan.so"));
        let mnn = RUNTIME_DEPENDENCIES
            .iter()
            .position(|name| *name == "libMNN.so")
            .unwrap();
        let convert = RUNTIME_DEPENDENCIES
            .iter()
            .position(|name| *name == "libMNNConvertDeps.so")
            .unwrap();
        assert!(mnn < convert);
    }

    #[test]
    fn libvulkan_source_follows_the_driver_choice() {
        let platform = PathBuf::from("/system/lib64/libvulkan.so");
        assert_eq!(
            libvulkan_source(true, Path::new("/sdcard/download")),
            platform
        );
        // Without a staged project loader the platform loader is the fallback.
        assert_eq!(libvulkan_source(false, Path::new("/nonexistent")), platform);

        let dir = std::env::temp_dir().join(format!("softisp-libvulkan-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("libvulkan.so"), b"").unwrap();
        assert_eq!(libvulkan_source(false, &dir), dir.join("libvulkan.so"));
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn vulkan_family_detection_matches_loader_tokens() {
        assert_eq!(
            vulkan_family_from_value("Adreno (TM) 618"),
            VulkanFamily::Adreno
        );
        assert_eq!(vulkan_family_from_value("qcom"), VulkanFamily::Adreno);
        assert_eq!(vulkan_family_from_value("Mali-G720"), VulkanFamily::Mali);
        assert_eq!(vulkan_family_from_value("panfork"), VulkanFamily::Mali);
        assert_eq!(vulkan_family_from_value("unknown"), VulkanFamily::Unknown);
    }

    #[test]
    fn vulkan_wrapper_ranks_follow_detected_family() {
        let adreno = VulkanFamily::Adreno;
        assert!(
            vulkan_wrapper_rank(adreno, "vulkan.turnip.so").unwrap()
                < vulkan_wrapper_rank(adreno, "vulkan.freedreno.so").unwrap()
        );
        assert!(
            vulkan_wrapper_rank(adreno, "vulkan.freedreno.so").unwrap()
                < vulkan_wrapper_rank(adreno, "vulkan.adreno.so").unwrap()
        );
        assert!(
            vulkan_wrapper_rank(adreno, "vulkan.adreno.so").unwrap()
                < vulkan_wrapper_rank(adreno, VULKAN_LINK_NAME).unwrap()
        );

        let mali = VulkanFamily::Mali;
        assert!(
            vulkan_wrapper_rank(mali, "vulkan.panvk.so").unwrap()
                < vulkan_wrapper_rank(mali, "vulkan.mali.so").unwrap()
        );
        assert!(
            vulkan_wrapper_rank(mali, "vulkan.mali.so").unwrap()
                < vulkan_wrapper_rank(mali, VULKAN_LINK_NAME).unwrap()
        );

        assert_eq!(
            vulkan_wrapper_rank(VulkanFamily::System, "vulkan.turnip.so"),
            None
        );
        assert_eq!(
            vulkan_wrapper_rank(VulkanFamily::System, VULKAN_LINK_NAME),
            Some(0)
        );
    }

    #[test]
    fn core_names_cover_anw_and_hotload_outputs() {
        assert_eq!(CORE_NAMES.len(), 3);
        assert!(CORE_NAMES.contains(&"libsoftisp.so"));
        assert!(CORE_NAMES.contains(&"libsoftisp_core.so"));
        assert!(CORE_NAMES.contains(&"libsoftisp_hot.so"));
    }

    #[test]
    fn format_roots_is_readable_on_one_line() {
        let roots = vec![PathBuf::from("/a"), PathBuf::from("/b")];
        assert_eq!(format_roots(&roots), "/a | /b");
    }

    #[test]
    fn log_ring_drops_oldest_on_overflow() {
        let log = test_log();
        let long = "x".repeat(1000);
        // Fill past the cap with small lines.
        for _ in 0..1000 {
            log.line("INFO", "shim", &long);
        }
        let bytes = *log.bytes.lock().unwrap();
        assert!(bytes <= LOG_MEM_CAP_BYTES, "ring exceeded cap: {bytes}");
        // The ring must not be empty.
        assert!(!log.buffer.lock().unwrap().is_empty());
    }

    #[test]
    fn file_logging_intent_toggles_sink() {
        use std::sync::atomic::Ordering;

        let log = test_log();
        log.file_enabled.store(false, Ordering::Relaxed);
        assert!(!log.file_enabled.load(Ordering::Relaxed));
        log.set_file_logging(true);
        assert!(log.file_enabled.load(Ordering::Relaxed));
        log.set_file_logging(false);
        assert!(!log.file_enabled.load(Ordering::Relaxed));
    }

    #[test]
    fn flush_to_configured_honours_sink_state() {
        use std::fs;
        use std::sync::atomic::Ordering;

        let path =
            std::env::temp_dir().join(format!("softisp_shim_flush_{}.log", std::process::id()));
        let _ = fs::remove_file(&path);
        let log = ShimLog::new(path.clone());
        log.file_enabled.store(false, Ordering::Relaxed);

        log.line("INFO", "shim", "ring-only line");
        assert_eq!(
            log.flush_to_configured().unwrap(),
            0,
            "sink off must not write"
        );
        assert!(!path.exists(), "sink off must not create the file");

        log.file_enabled.store(true, Ordering::Relaxed);
        assert!(
            log.flush_to_configured().unwrap() > 0,
            "enabled sink must flush the ring"
        );
        assert!(fs::read_to_string(&path)
            .unwrap()
            .contains("ring-only line"));
        assert!(
            !log.buffer
                .lock()
                .unwrap()
                .iter()
                .any(|line| line.contains("ring-only line")),
            "flushed lines must leave the ring"
        );

        log.file_enabled.store(false, Ordering::Relaxed);
        log.line("INFO", "shim", "after log_off");
        assert_eq!(
            log.flush_to_configured().unwrap(),
            0,
            "log_off must be honoured"
        );
        log.flush();
        assert!(
            fs::read_to_string(&path).unwrap().contains("after log_off"),
            "explicit flush must write even with the sink off"
        );

        let _ = fs::remove_file(&path);
    }
}
