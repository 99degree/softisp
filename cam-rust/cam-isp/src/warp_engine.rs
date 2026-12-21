//! GPU warp parameters (GDC + EIS) — the non-MNN half of the former
//! `warp_engine.rs`.
//!
//! `GpuWarpEngine` (the MNN-session warp runner) moved to `cam-mnn`
//! (`cam_mnn::warp`) in backend extraction C2; the params type stays here
//! because the cam-isp-side orchestrators (`unified_pipeline`) and the
//! controller param plumbing use it without any MNN dependency.

/// Parameters for GPU warp (GDC + EIS).
#[derive(Debug, Clone, Copy, Default)]
pub struct GpuWarpParams {
    /// GDC radial distortion coefficient k1
    pub gdc_k1: f32,
    /// GDC radial distortion coefficient k2
    pub gdc_k2: f32,
    /// GDC radial distortion coefficient k3
    pub gdc_k3: f32,
    /// EIS horizontal displacement in normalized [-1,1] coords
    pub eis_dx: f32,
    /// EIS vertical displacement in normalized [-1,1] coords
    pub eis_dy: f32,
    /// Digital zoom factor [1.0, 4.0]. GDC strength scales inversely.
    pub zoom: f32,
    /// VCM focus motor position [0.0, 1.0]. 0=infinity, 1=macro.
    /// Focus breathing changes effective focal length, affecting distortion.
    pub vcm_position: f32,
}

impl GpuWarpParams {
    /// Default breathing factor: ~15% focal length change from infinity to macro.
    /// This is lens-specific; calibrate per module for production.
    const BREATHING: f32 = 0.15;

    /// Create identity (no warp) parameters.
    pub fn identity() -> Self {
        Self {
            gdc_k1: 0.0,
            gdc_k2: 0.0,
            gdc_k3: 0.0,
            eis_dx: 0.0,
            eis_dy: 0.0,
            zoom: 1.0,
            vcm_position: 0.0,
        }
    }

    /// Create GDC parameters with given k1, k2, k3.
    pub fn gdc(k1: f32, k2: f32, k3: f32) -> Self {
        Self {
            gdc_k1: k1,
            gdc_k2: k2,
            gdc_k3: k3,
            eis_dx: 0.0,
            eis_dy: 0.0,
            zoom: 1.0,
            vcm_position: 0.0,
        }
    }

    /// Create EIS parameters with given displacement.
    pub fn eis(dx: f32, dy: f32) -> Self {
        Self {
            gdc_k1: 0.0,
            gdc_k2: 0.0,
            gdc_k3: 0.0,
            eis_dx: dx,
            eis_dy: dy,
            zoom: 1.0,
            vcm_position: 0.0,
        }
    }

    /// Set digital zoom factor. GDC strength scales inversely.
    pub fn with_zoom(mut self, zoom: f32) -> Self {
        self.zoom = zoom.max(1.0);
        self
    }

    /// Set VCM focus motor position [0.0, 1.0].
    /// Affects effective focal length via focus breathing.
    pub fn with_vcm(mut self, pos: f32) -> Self {
        self.vcm_position = pos.clamp(0.0, 1.0);
        self
    }

    /// Create warp params from ISP controller params.
    /// Extracts zoom and VCM position for GDC correction.
    ///
    /// Zero callers since C2 — kept as the API slot for the future cam-mnn
    /// orchestration (plan §9.2-C2 keeps `GpuWarpParams` + its stub impl in
    /// cam-isp; the MNN-session warp runner lives in `cam_mnn::warp`).
    pub fn from_isp_params(
        gdc_k1: f32,
        gdc_k2: f32,
        gdc_k3: f32,
        isp: &crate::isp_params::IspParams,
    ) -> Self {
        Self {
            gdc_k1,
            gdc_k2,
            gdc_k3,
            eis_dx: 0.0,
            eis_dy: 0.0,
            zoom: isp.zoom.max(1.0),
            vcm_position: isp.vcm_position.clamp(0.0, 1.0),
        }
    }

    /// Combined focal factor: accounts for both digital zoom and
    /// focus breathing (VCM position).
    ///   zoom=1.0, vcm=0.0 → factor=1.0 (wide, infinity)
    ///   zoom=2.0, vcm=0.5 → factor=2.0 * 1.075 = 2.15
    pub fn focal_factor(&self) -> f32 {
        self.zoom * (1.0 + self.vcm_position * Self::BREATHING)
    }

    /// Effective k1 accounting for digital zoom and focus breathing.
    /// Distortion magnitude is inversely proportional to effective
    /// focal length: at higher zoom or closer focus (VCM→1.0),
    /// the cropped/breathing FOV has less visible distortion.
    pub fn effective_k1(&self) -> f32 {
        self.gdc_k1 / self.focal_factor()
    }

    /// Effective k2.
    pub fn effective_k2(&self) -> f32 {
        self.gdc_k2 / self.focal_factor()
    }

    /// Effective k3.
    pub fn effective_k3(&self) -> f32 {
        self.gdc_k3 / self.focal_factor()
    }

    /// Check if any warp is needed (non-identity).
    pub fn needs_warp(&self) -> bool {
        self.gdc_k1.abs() > 1e-6
            || self.gdc_k2.abs() > 1e-6
            || self.gdc_k3.abs() > 1e-6
            || self.eis_dx.abs() > 1e-6
            || self.eis_dy.abs() > 1e-6
    }
}
