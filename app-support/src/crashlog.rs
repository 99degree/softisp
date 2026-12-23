//! Crash / diagnostic log.
//!
//! The app has no Java layer, so a Rust panic would otherwise be invisible
//! outside logcat. Every error and every panic is appended to a file so a
//! crashed camera preview can be diagnosed after the fact.
//!
//! The mandated location is `/sdcard/download/softisp-app.log`. Under scoped
//! storage (API 29+) that directory is only reachable with
//! `MANAGE_EXTERNAL_STORAGE`, a special-access grant the user makes in Settings
//! and which a `NativeActivity` — having no Activity object to drive a dialog —
//! cannot request for itself. So [`install`] walks a candidate list and keeps
//! the first one it can actually open:
//!
//! 1. `/sdcard/download/softisp-app.log` — the spec path, used when the
//!    permission has been granted.
//! 2. `/sdcard/Download/softisp-app.log` and
//!    `/storage/emulated/0/Download/softisp-app.log` — the same directory under
//!    its other spellings, in case the lowercase form is ever not folded onto
//!    it.
//! 3. `<external data dir>/softisp-app.log` — the app-specific external
//!    directory, which needs no permission at all, so there is always somewhere
//!    to write. Whichever path won is recorded as the first line of the file.
//!
//! The file is size-capped: once it exceeds [`MAX_LOG_BYTES`] it is rotated to
//! `softisp-app.log.1` (single generation) before new data is appended.
//!
//! # Capturing `log::` records
//!
//! Writing to the file by hand is not enough on its own. Almost every useful
//! diagnostic lives behind `log::info!`/`warn!` in `cam-isp` (engine choice,
//! pipeline geometry, capture format) and in this crate, and `log::` output
//! goes to whichever logger was installed — logcat, on Android. When logcat is
//! unreadable (a normal Termux situation: `logcat` needs the READ_LOGS grant,
//! and the buffers can be drained by the time the log is collected) those
//! lines are lost, which is exactly how "every frame fails" and "every frame
//! succeeds but nothing is displayed" came to look identical.
//!
//! [`install_logger`] therefore installs a logger that writes to logcat *and*
//! forwards the record into this file with the same `HH:MM:SS.mmm LEVEL [tag]`
//! shape as [`write_line`]. Records are deduplicated: a repeated message is
//! collapsed into `… (xN)` after [`FLUSH_REPEAT_COUNT`] occurrences, so a
//! per-frame error cannot rotate the file away before it is read.

use std::ffi::CString;
use std::fs::OpenOptions;
use std::io::Write;
use std::os::raw::{c_int, c_void};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU64, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::{SystemTime, UNIX_EPOCH};

extern "C" {
    fn backtrace(buffer: *mut *mut c_void, size: c_int) -> c_int;
    fn backtrace_symbols_fd(buffer: *const *mut c_void, size: c_int, fd: c_int);
}

/// Primary log file — the path mandated by the app spec.
pub const LOG_PATH: &str = "/sdcard/download/softisp-app.log";

/// Name of the rotated generation, written next to the active log.
pub const LOG_ROTATED_NAME: &str = "softisp-app.log.1";

/// Rotation threshold. At roughly 120 bytes per line this is ~4,000 lines.
pub const MAX_LOG_BYTES: u64 = 512 * 1024;

/// How many identical consecutive `log::` records are written before the rest
/// are collapsed into a single `… (xN)` line.
///
/// A per-frame failure repeats forever, and 512 KiB / ~120 B is only ~4,000
/// lines: without this the file rotates away the very startup lines that say
/// *why* the frames fail. Eight gives a readable burst plus a running count.
pub const FLUSH_REPEAT_COUNT: u32 = 8;

static ACTIVE_PATH: OnceLock<PathBuf> = OnceLock::new();
static LOG_READY: AtomicBool = AtomicBool::new(false);
static WRITE_FAILED: AtomicBool = AtomicBool::new(false);
static FILE_LOCK: Mutex<()> = Mutex::new(());
static APP_START_MS: AtomicU64 = AtomicU64::new(0);
static LOG_FD: AtomicI32 = AtomicI32::new(-1);

/// Last `log::` line written, and how many times in a row it has appeared.
///
/// Guarded by [`FILE_LOCK`] so the repeat counter is updated atomically with
/// the write it describes.
static REPEAT_LAST: Mutex<Option<(String, u32)>> = Mutex::new(None);

/// Timestamp `SystemTime::now()` as milliseconds since the Unix epoch.
///
/// Returns 0 if the clock is before the epoch (never on Android, but the
/// fallible API demands a total function).
pub fn now_millis() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

/// Format `now_millis()` as a compact stamp: `MM-DD HH:MM:SS.mmm`.
///
/// Uses UTC so the log is self-describing without a timezone database.
pub fn timestamp(ms: u64) -> String {
    let secs = ms / 1000;
    let sub_ms = ms % 1000;
    let tod = secs % 86_400;

    // Walk whole years off the epoch so February 29 is handled, then index
    // into a cumulative month table. The loop runs once per elapsed year, so
    // it is a handful of iterations even in the far future.
    const CUM: [u32; 12] = [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334];
    let mut year = 1970u64;
    let mut day_of_year = secs / 86_400;
    loop {
        let len = if is_leap(year) { 366 } else { 365 };
        if day_of_year < len {
            break;
        }
        day_of_year -= len;
        year += 1;
    }
    let day_of_year = day_of_year as u32;

    let leap = is_leap(year);
    let month = (0..12)
        .rev()
        .find(|&i| day_of_year >= CUM[i] + u32::from(leap && i >= 2))
        .unwrap_or(11);
    let month_start = CUM[month] + u32::from(leap && month >= 2);
    format!(
        "{:02}-{:02} {:02}:{:02}:{:02}.{:03}",
        month + 1,
        day_of_year - month_start + 1,
        tod / 3600,
        (tod / 60) % 60,
        tod % 60,
        sub_ms
    )
}

/// Gregorian leap-year test for a full four-digit year.
fn is_leap(year: u64) -> bool {
    year.is_multiple_of(4) && !year.is_multiple_of(100) || year.is_multiple_of(400)
}

/// Milliseconds since [`install`] was called, for elapsed-time columns.
pub fn elapsed_ms() -> u64 {
    now_millis().saturating_sub(APP_START_MS.load(Ordering::Relaxed))
}

/// The file currently being written, or `None` before [`install`] succeeds.
pub fn active_path() -> Option<&'static Path> {
    ACTIVE_PATH.get().map(PathBuf::as_path)
}

/// Files to try, in preference order.
///
/// `fallback_dir` is the app's external data directory, which is always
/// writable and therefore the last resort. See the module docs for why the
/// first entries need a runtime-granted permission.
pub fn candidate_paths(fallback_dir: Option<&Path>) -> Vec<PathBuf> {
    let mut out = vec![
        PathBuf::from(LOG_PATH),
        PathBuf::from("/sdcard/Download/softisp-app.log"),
        PathBuf::from("/storage/emulated/0/Download/softisp-app.log"),
    ];
    if let Some(dir) = fallback_dir {
        out.push(dir.join("softisp-app.log"));
    }
    out
}

/// Try each candidate in turn and keep the first that can be opened for append.
fn resolve_log_path(candidates: &[PathBuf]) -> Option<PathBuf> {
    for path in candidates {
        // Best effort: the parent may not exist yet, and creating it can fail
        // even in cases where writing the file would have succeeded.
        if let Some(dir) = path.parent() {
            let _ = std::fs::create_dir_all(dir);
        }
        match OpenOptions::new().create(true).append(true).open(path) {
            Ok(_) => return Some(path.clone()),
            Err(e) => log::warn!("crashlog: {} unwritable: {e}", path.display()),
        }
    }
    None
}

/// Install the process-wide log file and the panic hook.
///
/// Idempotent: a second call is a no-op, so `install()` is safe to invoke from
/// both the entry point and early error paths. `fallback_dir` is normally the
/// activity's external data directory, used when `/sdcard/download` is not
/// reachable.
pub fn install(fallback_dir: Option<&Path>) {
    if LOG_READY.swap(true, Ordering::SeqCst) {
        return;
    }
    APP_START_MS.store(now_millis(), Ordering::Relaxed);

    let candidates = candidate_paths(fallback_dir);
    match resolve_log_path(&candidates) {
        Some(path) => {
            // Never truncate here: the shim writes the loaded-library MD5s
            // just before forwarding android_main, and those lines are the
            // only file-based proof of which binaries this launch selected.
            if let Err(e) = rotate_if_needed(&path) {
                eprintln!("softisp: could not rotate {}: {e}", path.display());
            }
            let _ = ACTIVE_PATH.set(path.clone());
            let ver = env!("CARGO_PKG_VERSION");
            write_line("INFO", "boot", &format!("log file: {}", path.display()));
            write_line("INFO", "boot", &format!("softisp camera {ver} starting"));
        }
        None => {
            // Nothing is writable. The panic hook is still installed so the
            // message reaches logcat, but there is no file to append to.
            eprintln!(
                "softisp: no writable log path; tried {}",
                candidates
                    .iter()
                    .map(|p| p.display().to_string())
                    .collect::<Vec<_>>()
                    .join(", ")
            );
        }
    }

    install_panic_hook();
    install_signal_handlers();
}

/// Native death inside MNN produces no Rust panic and, on this device, no
/// tombstone in the logcat buffers Termux can read. Capture the signal and a
/// symbolised backtrace into the same file before re-raising, so the failing
/// frame is recorded even when the process is killed by the kernel.
fn install_signal_handlers() {
    let Some(path) = ACTIVE_PATH.get() else {
        return;
    };
    let Ok(name) = CString::new(path.as_os_str().as_encoded_bytes()) else {
        return;
    };
    let fd = unsafe { libc::open(name.as_ptr(), libc::O_WRONLY | libc::O_APPEND, 0o660) };
    if fd < 0 {
        return;
    }
    LOG_FD.store(fd, Ordering::Relaxed);
    for signal in [
        libc::SIGSEGV,
        libc::SIGABRT,
        libc::SIGBUS,
        libc::SIGILL,
        libc::SIGFPE,
    ] {
        let mut action: libc::sigaction = unsafe { std::mem::zeroed() };
        action.sa_sigaction = fatal_signal as *const () as usize;
        action.sa_flags = libc::SA_SIGINFO;
        unsafe {
            libc::sigemptyset(&mut action.sa_mask);
            libc::sigaction(signal, &action, std::ptr::null_mut());
        }
    }
}

/// Write `label=<hex>` followed by a newline using only syscalls. No format
/// machinery is async-signal-safe, so the digits are rendered by hand.
unsafe fn write_hex(fd: c_int, label: &[u8], value: u64) {
    let mut line = [0u8; 96];
    let mut len = 0;
    for byte in label {
        line[len] = *byte;
        len += 1;
    }
    line[len] = b'0';
    len += 1;
    line[len] = b'x';
    len += 1;
    let mut digits = [0u8; 16];
    let mut count = 0;
    let mut remaining = value;
    loop {
        let nibble = (remaining & 0xf) as u8;
        digits[count] = if nibble < 10 {
            b'0' + nibble
        } else {
            b'a' + nibble - 10
        };
        count += 1;
        remaining >>= 4;
        if remaining == 0 {
            break;
        }
    }
    while count > 0 {
        count -= 1;
        line[len] = digits[count];
        len += 1;
    }
    line[len] = b'\n';
    len += 1;
    let _ = libc::write(fd, line.as_ptr().cast(), len);
}

/// Copy `/proc/self/maps` into the log. `backtrace_symbols_fd` cannot compute
/// an offset for the shim's memfd mapping (it prints `(+0x0)`), so the mapping
/// addresses are needed to turn the fault PC into a library-relative offset.
unsafe fn write_maps(fd: c_int) {
    let maps = libc::open(c"/proc/self/maps".as_ptr(), libc::O_RDONLY);
    if maps < 0 {
        return;
    }
    let mut buf = [0u8; 4096];
    loop {
        let n = libc::read(maps, buf.as_mut_ptr().cast(), buf.len());
        if n <= 0 {
            break;
        }
        let _ = libc::write(fd, buf.as_ptr().cast(), n as usize);
    }
    libc::close(maps);
}

/// Parse a `start-end` hex range from a `/proc/self/maps` line.
fn maps_range(line: &[u8]) -> Option<(usize, usize)> {
    let dash = line.iter().position(|&byte| byte == b'-')?;
    let space = line[dash..].iter().position(|&byte| byte == b' ')? + dash;
    let start = parse_hex(&line[..dash])?;
    let end = parse_hex(&line[dash + 1..space])?;
    Some((start, end))
}

fn parse_hex(bytes: &[u8]) -> Option<usize> {
    let mut value = 0usize;
    for &byte in bytes {
        let digit = match byte {
            b'0'..=b'9' => byte - b'0',
            b'a'..=b'f' => byte - b'a' + 10,
            b'A'..=b'F' => byte - b'A' + 10,
            _ => return None,
        };
        value = value.checked_mul(16)?.checked_add(digit as usize)?;
    }
    Some(value)
}

unsafe fn write_all(fd: c_int, bytes: &[u8]) {
    libc::write(fd, bytes.as_ptr().cast(), bytes.len());
}

/// Copy the printable runs of `[start, end)` into the log.
unsafe fn write_printable(fd: c_int, start: usize, end: usize) {
    let ptr = start as *const u8;
    let len = end.saturating_sub(start);
    let mut run = None;
    for index in 0..len {
        let byte = ptr.add(index).read_volatile();
        if (0x20..0x7f).contains(&byte) {
            run.get_or_insert(index);
        } else if let Some(begin) = run.take() {
            if index - begin >= 4 {
                write_all(fd, b"FATAL abort: ");
                let slice = std::slice::from_raw_parts(ptr.add(begin), index - begin);
                write_all(fd, slice);
                write_all(fd, b"\n");
            }
        }
    }
    if let Some(begin) = run {
        if len - begin >= 4 {
            write_all(fd, b"FATAL abort: ");
            let slice = std::slice::from_raw_parts(ptr.add(begin), len - begin);
            write_all(fd, slice);
            write_all(fd, b"\n");
        }
    }
}

/// Copy bionic's abort message (the text debuggerd reports as `Abort message:`)
/// into the log. libc keeps it in the `[anon:abort message]` mapping, so the
/// mapping is located in `/proc/self/maps` and scanned for printable runs.
unsafe fn write_abort_message(fd: c_int) {
    let maps = libc::open(c"/proc/self/maps".as_ptr(), libc::O_RDONLY);
    if maps < 0 {
        return;
    }
    // The maps file is hundreds of KB at crash time; reading only its head
    // missed the abort-message mapping, which sits late in the list. Stream it
    // line by line with fixed buffers instead: this runs in a signal handler,
    // so no allocation.
    let mut chunk = [0u8; 4096];
    let mut line = [0u8; 512];
    let mut line_len = 0usize;
    loop {
        let read = libc::read(maps, chunk.as_mut_ptr().cast(), chunk.len());
        if read <= 0 {
            break;
        }
        for &byte in &chunk[..read as usize] {
            if byte == b'\n' {
                if let Some((start, end)) = abort_message_range(&line[..line_len]) {
                    write_printable(fd, start, end);
                }
                line_len = 0;
            } else if line_len < line.len() {
                line[line_len] = byte;
                line_len += 1;
            }
        }
    }
    libc::close(maps);
}

/// Parse the `[anon:abort message]` mapping out of `/proc/self/maps` text.
fn abort_message_range(maps: &[u8]) -> Option<(usize, usize)> {
    let needle = b"[anon:abort message]";
    maps.split(|&byte| byte == b'\n')
        .find(|line| line.windows(needle.len()).any(|window| window == needle))
        .and_then(maps_range)
}

/// Dump the fd table (number -> target) at crash time: an fdsan abort names
/// only the owner type, so the descriptor's identity has to come from here.
unsafe fn write_fd_table(fd: c_int) {
    let dir = libc::open(
        c"/proc/self/fd".as_ptr(),
        libc::O_RDONLY | libc::O_DIRECTORY,
    );
    if dir < 0 {
        return;
    }
    let mut buf = [0u8; 4096];
    let mut target = [0u8; 256];
    loop {
        let read = libc::syscall(libc::SYS_getdents64, dir, buf.as_mut_ptr(), buf.len());
        if read <= 0 {
            break;
        }
        let mut offset = 0usize;
        while offset < read as usize {
            let entry = buf.as_ptr().add(offset).cast::<libc::dirent64>();
            let name = (*entry).d_name.as_ptr();
            let mut number = 0i32;
            let mut valid = false;
            let mut index = 0usize;
            loop {
                let byte = *name.add(index);
                if byte == 0 {
                    break;
                }
                if !byte.is_ascii_digit() {
                    valid = false;
                    break;
                }
                number = number * 10 + (byte - b'0') as i32;
                valid = true;
                index += 1;
            }
            if valid {
                let mut path = *b"/proc/self/fd/000\0";
                let mut digits = [0u8; 3];
                let mut count = 0usize;
                let mut value = number;
                loop {
                    digits[count] = b'0' + (value % 10) as u8;
                    count += 1;
                    value /= 10;
                    if value == 0 || count == digits.len() {
                        break;
                    }
                }
                for (position, digit) in (14..).zip(digits[..count].iter().rev()) {
                    path[position] = *digit;
                }
                let len = libc::readlink(
                    path.as_ptr().cast(),
                    target.as_mut_ptr().cast(),
                    target.len() - 1,
                );
                if len > 0 {
                    write_all(fd, b"FATAL fd ");
                    let mut text = [0u8; 8];
                    let mut text_len = 0usize;
                    let mut value = number;
                    loop {
                        text[text_len] = b'0' + (value % 10) as u8;
                        text_len += 1;
                        value /= 10;
                        if value == 0 {
                            break;
                        }
                    }
                    for digit in text[..text_len].iter().rev() {
                        write_all(fd, core::slice::from_ref(digit));
                    }
                    write_all(fd, b" -> ");
                    write_all(fd, &target[..len as usize]);
                    write_all(fd, b"\n");
                }
            }
            offset += (*entry).d_reclen as usize;
        }
    }
    libc::close(dir);
}

extern "C" fn fatal_signal(signal: c_int, info: *mut libc::siginfo_t, ucontext: *mut c_void) {
    let fd = LOG_FD.load(Ordering::Relaxed);
    if fd >= 0 {
        let mut line = [0u8; 64];
        let mut len = 0;
        for byte in b"\nFATAL native signal " {
            line[len] = *byte;
            len += 1;
        }
        let mut digits = [0u8; 8];
        let mut count = 0;
        let mut value = signal as u32;
        loop {
            digits[count] = b'0' + (value % 10) as u8;
            count += 1;
            value /= 10;
            if value == 0 {
                break;
            }
        }
        while count > 0 {
            count -= 1;
            line[len] = digits[count];
            len += 1;
        }
        line[len] = b'\n';
        len += 1;
        unsafe {
            let _ = libc::write(fd, line.as_ptr().cast(), len);
            let context = ucontext.cast::<libc::ucontext_t>();
            if !context.is_null() {
                write_hex(fd, b"FATAL pc=", (*context).uc_mcontext.pc);
                write_hex(fd, b"FATAL sp=", (*context).uc_mcontext.sp);
                // A null `blr` leaves PC=0 while LR still points at the call
                // site, which is the only usable clue for that failure mode.
                write_hex(fd, b"FATAL lr=", (*context).uc_mcontext.regs[30]);
                write_hex(fd, b"FATAL fp=", (*context).uc_mcontext.regs[29]);
                write_hex(fd, b"FATAL x0=", (*context).uc_mcontext.regs[0]);
                write_hex(fd, b"FATAL x1=", (*context).uc_mcontext.regs[1]);
            }
            if !info.is_null() {
                write_hex(fd, b"FATAL fault=", (*info).si_addr() as u64);
            }
            write_maps(fd);
            write_fd_table(fd);
            write_abort_message(fd);
            let mut frames = [std::ptr::null_mut(); 32];
            let count = backtrace(frames.as_mut_ptr(), frames.len() as c_int);
            if count > 0 {
                backtrace_symbols_fd(frames.as_ptr(), count, fd);
            }
        }
    }
    unsafe {
        libc::signal(signal, libc::SIG_DFL);
        libc::raise(signal);
    }
}

fn install_panic_hook() {
    let previous = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        write_line("FATAL", "panic", &panic_message(info));
        write_line(
            "FATAL",
            "panic",
            "backtrace follows in logcat under tag 'softisp'",
        );
        previous(info);
    }));
}

/// Render a `PanicHookInfo` as a single line.
fn panic_message(info: &std::panic::PanicHookInfo<'_>) -> String {
    if let Some(s) = info.payload().downcast_ref::<&str>() {
        (*s).to_string()
    } else if let Some(s) = info.payload().downcast_ref::<String>() {
        s.clone()
    } else {
        let loc = info
            .location()
            .map(|l| format!("{}:{}:{}", l.file(), l.line(), l.column()))
            .unwrap_or_else(|| "<unknown location>".into());
        format!("non-string panic payload at {loc}")
    }
}

/// Write one record, rotating first if the log has outgrown [`MAX_LOG_BYTES`].
pub fn write_line(level: &str, tag: &str, msg: &str) {
    write_line_deduped(level, tag, msg, false)
}

/// Shared body of [`write_line`] and the logger bridge.
///
/// `dedupe` is only true for `log::` records: a per-frame diagnostics message
/// repeats hundreds of times, and collapsing the tail keeps the startup lines
/// (which carry the actual diagnosis) from being rotated out. Explicit
/// [`write_line`] calls are always written — the app makes few of them, and
/// suppressing one of those would hide a deliberate status change.
fn write_line_deduped(level: &str, tag: &str, msg: &str, dedupe: bool) {
    if !LOG_READY.load(Ordering::SeqCst) || WRITE_FAILED.load(Ordering::SeqCst) {
        return;
    }
    let Some(path) = ACTIVE_PATH.get() else {
        return;
    };
    let Ok(_guard) = FILE_LOCK.lock() else {
        return;
    };

    let flat = msg.replace('\n', " ");
    let rendered = format!(
        "{} {:5} [{}] {:>7}ms {}",
        timestamp(now_millis()),
        level,
        tag,
        elapsed_ms(),
        flat
    );

    // A collapsed run leaves a gap: when the message finally changes, record
    // how many times the previous one repeated, otherwise the reader cannot
    // tell "happened twice" from "happened 3,000 times".
    let mut summary: Option<String> = None;
    if dedupe {
        let mut repeat = match REPEAT_LAST.lock() {
            Ok(g) => g,
            Err(_) => return,
        };
        let same_as_last = matches!(
            repeat.as_ref(),
            Some((last, _count)) if *last == rendered
        );
        if same_as_last {
            if let Some((_, count)) = repeat.as_mut() {
                *count += 1;
                if *count > FLUSH_REPEAT_COUNT {
                    // Same message still repeating: keep the file small.
                    return;
                }
            }
        } else {
            let dropped = repeat.as_ref().map_or(0, |(_, count)| *count);
            if dropped > FLUSH_REPEAT_COUNT {
                summary = Some(format!(
                    "{}          … previous line repeated {dropped} times",
                    timestamp(now_millis())
                ));
            }
            *repeat = Some((rendered.clone(), 1));
        }
    }

    if rotate_if_needed(path).is_err() {
        WRITE_FAILED.store(true, Ordering::SeqCst);
        return;
    }

    let mut line = String::new();
    if let Some(s) = summary {
        line.push_str(&s);
        line.push('\n');
    }
    line.push_str(&rendered);
    line.push('\n');
    if let Ok(mut f) = OpenOptions::new().create(true).append(true).open(path) {
        let _ = f.write_all(line.as_bytes());
        let _ = f.flush();
    } else {
        WRITE_FAILED.store(true, Ordering::SeqCst);
    }
}

/// Lib-crate names of this workspace — the `module_path!()` roots whose
/// DEBUG/TRACE records survive the verbose-mode filter in [`install_logger`].
///
/// Verbose mode (`SOFTISP_VERBOSE` / the `softisp-verbose` marker) lifts the
/// logger's max level to Debug so per-frame pipeline diagnostics are captured,
/// but third-party DEBUG is pure noise: `naga::front::wgsl::lower`
/// WGSL-lowering lines alone fill the 512 KiB log within ~86 s and rotate away
/// the startup diagnostics verbose mode exists to capture. INFO and above from
/// every crate still pass — the filter only narrows DEBUG/TRACE.
///
/// Entries are exact lib-crate names (package names with `-` replaced by `_`,
/// or the `[lib] name` when overridden): `softisp` is the anw lib (package
/// `softisp-anw`), `softisp_shim` the shim APK's lib, and
/// `softisp_app_support` this support crate shared by both. A record matches when
/// its module path equals the entry exactly or continues at a `::` boundary
/// (`cam_isp::...` matches; a hypothetical `cam_isp_fake::...` does not).
///
/// Today only a handful of these actually emit DEBUG (`cam_isp` MNN profiling
/// and tensor cache, `cam_burn` stats readback, `cam_hal_android` HAL3
/// callbacks, `softisp` presenter/engine-loader/AHB diagnostics); the rest are
/// listed so the whitelist defines the workspace boundary, not today's call
/// sites. The vendored `tract_wgpu` / `cubecl_wgpu` backends are deliberately
/// absent: tract-wgpu's timing telemetry is `log::info!` (it passes the INFO
/// floor) and it has no DEBUG call sites; cubecl's DEBUG is driver/feature
/// noise. The `burn*`/`tract*` registry crates are third-party: workspace
/// diagnostics flow through `cam_burn`/`cam_tract`, never through them.
///
/// To extend: when a new workspace crate needs DEBUG visibility, add its lib
/// crate name here — the `module_path!()` root, i.e. the name other crates
/// `use` it by.
const WORKSPACE_MODULES: &[&str] = &[
    // App crates: the anw lib is `softisp` (package softisp-anw); the shim
    // APK hot-loads it and its own lib is `softisp_shim`; the app-support
    // crate (crash log, startup, flags) is shared by both.
    "softisp",
    "softisp_shim",
    "softisp_app_support",
    // cam-rust engine crates.
    "cam_isp",
    "cam_types",
    "cam_engine_common",
    "cam_core",
    "cam_hal",
    "cam_hal_android",
    "cam_hal_linux",
    "cam_onnx",
    "cam_motion",
    "cam_binder",
    "cam_native_android",
    "cam_disp",
    "cam_ipa",
    "cam_burn",
    "cam_tract",
    "cam_mnn",
    "cam_cpu",
    "cam_vulkan",
    "cam_rectifier",
    "onnx_ir_burn_ir",
    // Remaining workspace members.
    "libcamera_ipa",
    "cam_ipa_sk",
    "isp_rectifier",
];

/// Whether `module_path` belongs to a workspace crate (see [`WORKSPACE_MODULES`]).
///
/// The match is exact-crate or `::`-prefixed: `cam_isp` and
/// `cam_isp::control::ae` match the `cam_isp` entry, `cam_isp_fake::noise`
/// does not. An empty path matches nothing; hand-built records without a
/// module path are rejected by the caller (`None` → not verifiable → noise).
fn is_workspace_module(module_path: &str) -> bool {
    WORKSPACE_MODULES.iter().any(|&name| {
        module_path == name
            || module_path
                .strip_prefix(name)
                .is_some_and(|rest| rest.starts_with("::"))
    })
}

/// Whether a record at `level` from `module_path` survives the logger's module
/// filter. Only DEBUG/TRACE are narrowed; INFO/WARN/ERROR from any crate pass
/// (tract-wgpu timing, engine rev stamps, camera diagnostics). The max-level
/// gate in [`install_logger`] still applies on top: non-verbose runs never see
/// DEBUG records at all, so this filter is inert there.
fn record_passes_filter(level: log::Level, module_path: Option<&str>) -> bool {
    !matches!(level, log::Level::Debug | log::Level::Trace)
        || module_path.is_some_and(is_workspace_module)
}

/// Install the `log` logger: Android logcat **plus** this file.
///
/// Without the file half, the whole diagnostic trail is invisible whenever
/// logcat cannot be read — which is the normal case on a Termux-driven device
/// (`logcat` needs the READ_LOGS grant, and the ring buffers are only 256 KiB,
/// so a busy system drains them before the log is collected). Everything that
/// distinguishes "ISP fails" from "ISP succeeds but nothing is drawn" lives in
/// those `log::` records.
///
/// Records are forwarded with [`write_line_deduped`] so a per-frame message
/// cannot rotate the file out from under the startup diagnostics. In verbose
/// mode the max level is Debug, but DEBUG/TRACE records from outside
/// [`WORKSPACE_MODULES`] are dropped before either sink sees them:
/// third-party DEBUG (naga's WGSL lowering) would otherwise flood logcat and
/// the file alike.
pub fn install_logger() {
    struct FileLogger;

    impl log::Log for FileLogger {
        fn enabled(&self, _meta: &log::Metadata<'_>) -> bool {
            // The `log!` macro path never consults this (its level gate is the
            // static max level set in install_logger), so the module filter
            // lives in log() where both sinks share one decision.
            true
        }

        fn log(&self, record: &log::Record<'_>) {
            // One decision point for both sinks: third-party DEBUG would
            // rotate the 512 KiB file away before the startup diagnostics are
            // read, and logcat keeps the same narrowed view.
            if !record_passes_filter(record.level(), record.module_path()) {
                return;
            }

            // logcat first: it keeps the structured view (pace, tag filters)
            // that file grep cannot replace.
            #[cfg(target_os = "android")]
            android_logger::AndroidLogger::log(&android_logger::AndroidLogger::default(), record);

            let level = match record.level() {
                log::Level::Error => "ERROR",
                log::Level::Warn => "WARN",
                log::Level::Info => "INFO",
                log::Level::Debug => "DEBUG",
                log::Level::Trace => "TRACE",
            };
            write_line_deduped(level, record.target(), &record.args().to_string(), true);
        }

        fn flush(&self) {}
    }

    static LOGGER: FileLogger = FileLogger;
    if log::set_logger(&LOGGER).is_ok() {
        // Per-frame diagnostics are verbose: keep them out of a normal run's
        // log, and enable them with SOFTISP_VERBOSE / softisp-verbose when the
        // AHB handoff or upload path needs tracing. INFO and above (including
        // the one-time switch state) are always captured.
        let max = if crate::runtime_config::VERBOSE.enabled() {
            log::LevelFilter::Debug
        } else {
            log::LevelFilter::Info
        };
        log::set_max_level(max);
    }
    // A second call (activity recreated) leaves the first logger installed:
    // `set_logger` fails and the existing one keeps writing.
}

/// Move an oversized log aside so the next append starts a fresh file.
fn rotate_if_needed(path: &Path) -> std::io::Result<()> {
    let too_big = match std::fs::metadata(path) {
        Ok(m) => m.len() >= MAX_LOG_BYTES,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(()),
        Err(e) => return Err(e),
    };
    if !too_big {
        return Ok(());
    }
    // A single rotated generation is enough: the previous one is discarded.
    let rotated = path.with_file_name(LOG_ROTATED_NAME);
    let _ = std::fs::remove_file(&rotated);
    std::fs::rename(path, rotated)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scratch(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join("softisp-crashlog-test");
        std::fs::create_dir_all(&dir).unwrap();
        dir.join(name)
    }

    #[test]
    fn timestamp_renders_expected_shape() {
        // 2026-01-02T03:04:05.006Z → "01-02 03:04:05.006"
        assert_eq!(timestamp(1_767_323_045_006), "01-02 03:04:05.006");
    }

    #[test]
    fn abort_message_range_finds_a_late_mapping() {
        // The abort-message mapping sits late in the real maps file, past the
        // 8 KiB the old reader loaded; the scan is line-based now.
        let maps = b"7b0000000000-7b0000100000 rw-p 00000000 00:00 0 [anon:dalvik-main space]\n\
                     78b7c51000-78b7c52000 rw-p 00000000 00:00 0 [anon:abort message]\n";
        assert_eq!(
            abort_message_range(maps),
            Some((0x78b7c51000, 0x78b7c52000))
        );
    }

    #[test]
    fn abort_message_range_is_none_without_the_mapping() {
        assert_eq!(
            abort_message_range(b"7b0000000000-7b0000100000 rw-p 00000000 00:00 0\n"),
            None
        );
    }

    #[test]
    fn timestamp_handles_leap_day() {
        // 2024-03-01T00:00:00.000Z (2024 is a leap year)
        assert_eq!(timestamp(1_709_251_200_000), "03-01 00:00:00.000");
    }

    #[test]
    fn timestamp_handles_non_leap_year() {
        // 2023-03-01T00:00:00.000Z
        assert_eq!(timestamp(1_677_628_800_000), "03-01 00:00:00.000");
    }

    #[test]
    fn is_leap_matches_gregorian_rules() {
        assert!(is_leap(2024));
        assert!(!is_leap(2023));
        assert!(!is_leap(2100)); // century, not leap
        assert!(is_leap(2000)); // 400-year rule
    }

    #[test]
    fn spec_path_is_the_first_candidate() {
        let cands = candidate_paths(None);
        assert_eq!(cands[0], PathBuf::from(LOG_PATH));
        assert!(
            cands
                .iter()
                .any(|p| p == Path::new("/sdcard/Download/softisp-app.log")),
            "expected the capitalised spelling too"
        );
    }

    #[test]
    fn fallback_dir_is_appended_last() {
        let fb = Path::new("/data/data/com.softisp.camera/files");
        assert_eq!(
            candidate_paths(Some(fb)).last().unwrap(),
            &fb.join("softisp-app.log")
        );
    }

    #[test]
    fn resolve_skips_unwritable_candidates() {
        let good = scratch("resolve-good.log");
        let _ = std::fs::remove_file(&good);
        // A path under a *file* can never be created, so it always fails.
        let blocker = scratch("resolve-blocker");
        std::fs::write(&blocker, b"x").unwrap();
        let impossible = blocker.join("nested/app.log");

        assert_eq!(
            resolve_log_path(&[impossible, good.clone()]),
            Some(good.clone()),
            "the first writable candidate must win"
        );
        let _ = std::fs::remove_file(&good);
        let _ = std::fs::remove_file(&blocker);
    }

    #[test]
    fn resolve_returns_none_when_everything_fails() {
        let blocker = scratch("resolve-none-blocker");
        std::fs::write(&blocker, b"x").unwrap();
        assert!(resolve_log_path(&[blocker.join("a/b/c.log")]).is_none());
        let _ = std::fs::remove_file(&blocker);
    }

    #[test]
    fn rotate_skips_missing_file() {
        let p = scratch("rotate-missing.log");
        let _ = std::fs::remove_file(&p);
        assert!(rotate_if_needed(&p).is_ok());
    }

    #[test]
    fn rotate_leaves_small_file_alone() {
        let p = scratch("rotate-small.log");
        std::fs::write(&p, vec![b'x'; 64]).unwrap();
        assert!(rotate_if_needed(&p).is_ok());
        assert!(p.exists(), "a small file must not be rotated");
        let _ = std::fs::remove_file(&p);
    }

    #[test]
    fn rotate_moves_oversized_file() {
        let p = scratch("rotate-big.log");
        let rotated = p.with_file_name(LOG_ROTATED_NAME);
        let _ = std::fs::remove_file(&rotated);
        // MAX_LOG_BYTES is a const, so pad to exactly the threshold: `>=` must
        // treat that as oversized.
        let payload = vec![b'x'; MAX_LOG_BYTES as usize];
        std::fs::write(&p, &payload).unwrap();
        assert!(rotate_if_needed(&p).is_ok());
        assert!(!p.exists(), "oversized file must be moved aside");
        assert!(rotated.exists(), "rotated generation must exist");
        assert_eq!(
            std::fs::read(&rotated).unwrap(),
            payload,
            "rotation must preserve the shim's pre-core log lines"
        );
        let _ = std::fs::remove_file(&rotated);
    }

    #[test]
    fn workspace_crates_keep_their_debug_records() {
        // Real module-path shapes from the DEBUG call sites: anw's lib is
        // `softisp`, cam-isp/cam-burn/cam-hal-android emit via bare `debug!`
        // or `log::debug!`, cam-core's hal_bridge uses `log::trace!`.
        for path in [
            "softisp",
            "softisp::ahb_output",
            "softisp::engine_loader",
            "softisp::pipeline_runner::worker",
            "softisp_shim",
            "softisp_app_support::crashlog",
            "cam_isp",
            "cam_mnn::engine::staged",
            "cam_burn::pipeline::exec",
            "cam_hal_android",
            "cam_core::hal_bridge",
            "cam_types",
        ] {
            assert!(is_workspace_module(path), "{path} must keep DEBUG");
        }
    }

    #[test]
    fn third_party_crates_are_rejected() {
        for path in [
            // The verbose-flood culprit: naga's WGSL lowering front.
            "naga::front::wgsl::lower",
            "naga::front::atomic_upgrade",
            "wgpu::core::context",
            "wgpu_hal::vulkan",
            "cubecl_wgpu::backend::vulkan",
            // Vendored backends stay out: tract-wgpu telemetry is INFO-only.
            "tract_wgpu::context",
            // Third-party registry crates.
            "tract_core::optim",
            "burn_core::module",
            "ash::extensions::khr",
            "hologram::parser",
            "prost::encoding",
        ] {
            assert!(!is_workspace_module(path), "{path} is third-party noise");
        }
    }

    #[test]
    fn workspace_match_respects_the_crate_boundary() {
        // Exact crate name and `::`-prefixed submodules match...
        assert!(is_workspace_module("cam_isp"));
        assert!(is_workspace_module("cam_isp::control::ae"));
        // ...but a longer crate name sharing the prefix does not.
        assert!(!is_workspace_module("cam_isp_fake::noise"));
        assert!(!is_workspace_module("cam_ispx"));
        // softisp vs softisp_shim are distinct entries: no prefix bleed either
        // way.
        assert!(is_workspace_module("softisp_shim::loader"));
        assert!(!is_workspace_module("softisp_extra::noise"));
        // Case-sensitive: Rust crate names are lowercase.
        assert!(!is_workspace_module("CAM_ISP::control"));
        // Unknown/empty origins match nothing.
        assert!(!is_workspace_module(""));
    }

    #[test]
    fn filter_keeps_info_and_above_and_narrows_debug_to_workspace() {
        // Third-party DEBUG/TRACE dropped...
        assert!(!record_passes_filter(
            log::Level::Debug,
            Some("naga::front::wgsl::lower")
        ));
        assert!(!record_passes_filter(log::Level::Trace, Some("wgpu::core")));
        // ...workspace DEBUG/TRACE kept.
        assert!(record_passes_filter(
            log::Level::Debug,
            Some("cam_mnn::sys")
        ));
        assert!(record_passes_filter(
            log::Level::Trace,
            Some("cam_core::hal_bridge")
        ));
        // ...INFO and above pass regardless of crate.
        for level in [log::Level::Info, log::Level::Warn, log::Level::Error] {
            assert!(record_passes_filter(
                level,
                Some("naga::front::wgsl::lower")
            ));
            assert!(record_passes_filter(level, Some("tract_wgpu::context")));
            assert!(record_passes_filter(level, None));
        }
        // A hand-built record without a module path is unverifiable: its
        // DEBUG is dropped like third-party noise.
        assert!(!record_passes_filter(log::Level::Debug, None));
    }
}
