use std::{
    env,
    fs,
    io,
    path::{Path, PathBuf},
    process,
};

/// Directory where the driver pipeline cache is persisted between launches.
/// Unset means no cache, which is the behaviour without this patch.
const CACHE_DIR_ENV: &str = "SOFTISP_PIPELINE_CACHE_DIR";

/// The wgpu driver pipeline cache, kept for the server's lifetime and saved on
/// drop.
///
/// On Vulkan the bytes go to `VkPipelineCache`, so a later launch reuses the
/// driver's SPIR-V -> ISA compilation instead of repeating it. Everything here
/// is optional: with no directory configured, no cache key (a non-Vulkan
/// adapter) or no `PIPELINE_CACHE` feature, the cache stays `None` and pipeline
/// creation is unchanged.
#[derive(Debug)]
pub(crate) struct PersistentPipelineCache {
    cache: Option<wgpu::PipelineCache>,
    path: Option<PathBuf>,
}

impl PersistentPipelineCache {
    pub(crate) fn new(device: &wgpu::Device) -> Self {
        let Some(dir) = env::var_os(CACHE_DIR_ENV) else {
            return Self::disabled();
        };
        let adapter_info = device.adapter_info();
        let Some(key) = wgpu::util::pipeline_cache_key(&adapter_info) else {
            log::warn!(
                "[cubecl-wgpu] {CACHE_DIR_ENV} is set, but adapter `{}` ({:?}) has no pipeline cache key",
                adapter_info.name,
                adapter_info.backend
            );
            return Self::disabled();
        };
        if !device.features().contains(wgpu::Features::PIPELINE_CACHE) {
            log::warn!(
                "[cubecl-wgpu] {CACHE_DIR_ENV} is set, but the device does not enable PIPELINE_CACHE"
            );
            return Self::disabled();
        }
        let path = PathBuf::from(dir).join(key);
        let data = match fs::read(path.as_path()) {
            Ok(data) => Some(data),
            Err(err) if err.kind() == io::ErrorKind::NotFound => None,
            Err(err) => {
                log::warn!(
                    "[cubecl-wgpu] could not read the pipeline cache at {}: {err}",
                    path.display()
                );
                None
            }
        };
        if let Some(data) = &data {
            log::debug!(
                "[cubecl-wgpu] loading {} bytes of pipeline cache from {}",
                data.len(),
                path.display()
            );
        }
        // SAFETY: `data`, when present, is exactly what a previous run saved
        // from `PipelineCache::get_data` under the same key (the adapter's
        // vendor/device pair), and the descriptor sets `fallback: true`, so
        // data the driver rejects (stale, foreign or from another wgpu version)
        // falls back to an empty cache instead of being used.
        let cache = unsafe {
            device.create_pipeline_cache(&wgpu::PipelineCacheDescriptor {
                label: Some("cubecl-wgpu pipeline cache"),
                data: data.as_deref(),
                fallback: true,
            })
        };
        Self {
            cache: Some(cache),
            path: Some(path),
        }
    }

    fn disabled() -> Self {
        Self {
            cache: None,
            path: None,
        }
    }

    /// The cache to pass to `ComputePipelineDescriptor::cache`.
    pub(crate) fn get(&self) -> Option<&wgpu::PipelineCache> {
        self.cache.as_ref()
    }

    fn save(&self) {
        let (Some(cache), Some(path)) = (&self.cache, &self.path) else {
            return;
        };
        let Some(data) = cache.get_data() else {
            log::debug!("[cubecl-wgpu] the driver returned no pipeline cache data");
            return;
        };
        if data.is_empty() {
            return;
        }
        if let Err(err) = create_cache_dir(path) {
            log::warn!("[cubecl-wgpu] could not create the pipeline cache directory: {err}");
            return;
        }
        // The write is atomic: a crash or a full disk leaves the previous cache
        // (or nothing) rather than a truncated file, which the next run would
        // hand to the driver.
        let temp = temp_path(path);
        if let Err(err) = fs::write(temp.as_path(), data.as_slice()) {
            log::warn!(
                "[cubecl-wgpu] could not write the pipeline cache to {}: {err}",
                temp.display()
            );
            let _ = fs::remove_file(temp.as_path());
            return;
        }
        if let Err(err) = fs::rename(temp.as_path(), path.as_path()) {
            log::warn!(
                "[cubecl-wgpu] could not move the pipeline cache into {}: {err}",
                path.display()
            );
            let _ = fs::remove_file(temp.as_path());
            return;
        }
        log::debug!(
            "[cubecl-wgpu] saved {} bytes of pipeline cache to {}",
            data.len(),
            path.display()
        );
    }
}

impl Drop for PersistentPipelineCache {
    fn drop(&mut self) {
        self.save();
    }
}

fn create_cache_dir(path: &Path) -> io::Result<()> {
    match path.parent() {
        Some(dir) => fs::create_dir_all(dir),
        None => Ok(()),
    }
}

fn temp_path(path: &Path) -> PathBuf {
    let name = path
        .file_name()
        .map(|name| name.to_string_lossy())
        .unwrap_or_else(|| "pipeline_cache".into());
    path.with_file_name(format!("{name}.{}.tmp", process::id()))
}
