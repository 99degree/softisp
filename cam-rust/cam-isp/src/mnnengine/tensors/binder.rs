//! Tensor write queue: coalesces every family's writes by tensor name and
//! owns the reusable upload buffers. Split out of `mnnengine/tensors/mod.rs`.

use super::*;

/// Look up a cached tensor handle by name prefix (fast — no CString alloc).
pub(super) fn find<'a>(
    pool: &'a [(String, crate::mnn_sys::MnnTensorSafe)],
    name: &str,
) -> Option<&'a crate::mnn_sys::MnnTensorSafe> {
    pool.iter().find(|(n, _)| n == name).map(|(_, t)| t)
}

// Defaults and per-frame overrides frequently target the same tensor.
// Queue writes by name and upload each tensor once with its FINAL
// value: on Vulkan every copyFromHostTensor is a separate host→device
// transfer with its own barrier, and that per-call latency dominated
// the frame budget (~60 uploads, ~174 ms/frame at 800x600).
pub(super) enum PendingWrite {
    /// Uploaded with an explicit `[1]` shape — MNN reports a rank-0
    /// tensor's shape as empty, so an empty-shape upload carries no
    /// elements.
    Scalar(f32),
    Array(Vec<f32>),
    /// `extra_input_defaults` are serialized f32 values.
    Raw(Vec<u8>),
}
pub(super) type Pending = HashMap<String, PendingWrite>;

/// Queues tensor writes by name and owns the reusable upload buffers.
///
/// Every family writer takes `&mut TensorBinder`, so a write never has to
/// thread `pending` and `cache` through by hand. Uploading happens once in
/// [`TensorBinder::flush`] after all families have queued their values.
pub(super) struct TensorBinder<'a> {
    pub(super) pending: Pending,
    pub(super) cache: &'a mut UploadCache,
}

impl<'a> TensorBinder<'a> {
    pub(super) fn new(cache: &'a mut UploadCache) -> Self {
        Self {
            pending: HashMap::new(),
            cache,
        }
    }

    pub(super) fn write_f32(&mut self, name: &str, val: f32) {
        self.pending
            .insert(name.to_owned(), PendingWrite::Scalar(val));
    }

    pub(super) fn write_array(&mut self, name: &str, vals: &[f32]) {
        let mut buf = self.cache.take_f32(name, vals.len());
        buf.extend_from_slice(vals);
        self.pending
            .insert(name.to_owned(), PendingWrite::Array(buf));
    }

    pub(super) fn write_raw(&mut self, name: &str, data: &[u8]) {
        let mut buf = self.cache.take_raw(name, data.len());
        buf.extend_from_slice(data);
        self.pending.insert(name.to_owned(), PendingWrite::Raw(buf));
    }
}

// Colour-critical tensors only: one compact line per frame keeps the
// on-device log readable while showing which value the GPU actually got.
const TRACE_NAMES: &[&str] = &[
    "DEMOSAICCCMBLOCK/W",
    "BAYERWBBLOCK/BAYER_GAINS",
    "BayerWbBlock/gains",
    "CCMBLOCK/CCM_MATRIX",
    "CcmBlock_ccm/matrix",
    "saturation/scale",
    "ToneBlock/exposure",
    "ToneBlock/contrast",
    "ToneBlock/brightness",
    "ToneBlock/inv_gamma",
    "FcsBlock/gain",
    "isp_pipeline/wb",
    "isp_pipeline/ccm",
    "isp_pipeline/gamma",
    "DisplayBlock/gamma",
    "DisplayBlock/one",
    "isp_unpack32_blc/blc_vals",
    "isp_unpack32_blc/max_val",
    "NormalizeBlock/max_val",
];
pub(super) fn trace_name(name: &str) -> bool {
    TRACE_NAMES.contains(&name)
}
