//! Android proximity + gyroscope sensors → warp-block stabilization.
//!
//! The warp block consumes a per-frame sampling grid (`ProcessParams::warp_grid`).
//! This module produces that grid from the gyro-driven [`EisEngine`] and gates
//! it with the proximity sensor:
//!
//! * **proximity far** (user looking at the screen) — the full EIS grid is fed
//!   to the warp block;
//! * **proximity near** (device covered / held against the face) — the grid is
//!   frozen toward identity with a smoothed gain, so a stale motion estimate
//!   cannot shake an image the user is not looking at.
//!
//! The sensor connection is Android-only (`ASensorManager` /
//! `ASensorEventQueue` / `ALooper` from `libandroid.so`); the gain and grid
//! math are plain Rust and unit-tested on the host.

use cam_isp::eis::{EisEngine, GyroSample};
use cam_types::mmap_buffer::MmapVec;

/// Proximity distance (sensor units, usually cm) at or below which the device
/// is considered covered.
const NEAR_ENTER: f32 = 3.0;
/// Proximity distance at or above which the device is considered uncovered
/// again (hysteresis band between this and [`NEAR_ENTER`]).
const NEAR_EXIT: f32 = 5.0;
/// EMA alpha applied to the stabilization gain each frame.
const GAIN_ALPHA: f32 = 0.25;

/// Proximity-driven stabilization gain with hysteresis and EMA.
///
/// The raw sensor reading is noisy and often binary, so the near/far decision
/// uses two thresholds and the emitted gain is smoothed instead of switching
/// instantly.
#[derive(Debug, Clone)]
pub struct ProximityStabilizer {
    near: bool,
    gain: f32,
    near_enter: f32,
    near_exit: f32,
    alpha: f32,
}

impl Default for ProximityStabilizer {
    fn default() -> Self {
        Self::new()
    }
}

impl ProximityStabilizer {
    pub fn new() -> Self {
        Self {
            near: false,
            gain: 1.0,
            near_enter: NEAR_ENTER,
            near_exit: NEAR_EXIT,
            alpha: GAIN_ALPHA,
        }
    }

    /// Override the hysteresis thresholds and EMA alpha (used by tests).
    pub fn with_tuning(mut self, near_enter: f32, near_exit: f32, alpha: f32) -> Self {
        self.near_enter = near_enter;
        self.near_exit = near_exit.max(near_enter);
        self.alpha = alpha.clamp(0.0, 1.0);
        self
    }

    /// Feed one raw proximity reading (`None` when no sensor is present) and
    /// return the smoothed stabilization gain in `[0, 1]`.
    ///
    /// With no sensor the near state never changes, so the gain settles at its
    /// current value (1.0 by default = full stabilization).
    pub fn update(&mut self, raw: Option<f32>) -> f32 {
        if let Some(distance) = raw {
            if !self.near && distance <= self.near_enter {
                self.near = true;
            } else if self.near && distance >= self.near_exit {
                self.near = false;
            }
        }
        let target = if self.near { 0.0 } else { 1.0 };
        self.gain += (target - self.gain) * self.alpha;
        self.gain = self.gain.clamp(0.0, 1.0);
        self.gain
    }

    pub fn gain(&self) -> f32 {
        self.gain
    }

    pub fn is_near(&self) -> bool {
        self.near
    }
}

/// Warp-grid producer: gyro EIS compensation scaled by the proximity gain.
///
/// Owns the grid buffer so the caller can hand `&[f32]` to
/// `ProcessParams::warp_grid` without allocating per frame.
#[derive(Debug)]
pub struct WarpStabilizer {
    eis: EisEngine,
    proximity: ProximityStabilizer,
    imu: ImuFusion,
    grid: MmapVec<f32>,
    dims: (u32, u32),
}

impl Default for WarpStabilizer {
    fn default() -> Self {
        Self::new()
    }
}

impl WarpStabilizer {
    pub fn new() -> Self {
        let mut eis = EisEngine::new();
        eis.enabled = true;
        Self {
            eis,
            proximity: ProximityStabilizer::new(),
            imu: ImuFusion::new(),
            grid: MmapVec::empty(),
            dims: (0, 0),
        }
    }

    /// Push one gyro sample (timestamped angular velocity, rad/s).
    pub fn push_gyro(&mut self, sample: GyroSample) {
        self.eis.push_sample(sample);
    }

    /// Fuse one IMU sample (gyro + optional accelerometer) and feed the gyro
    /// to EIS. Returns the fused orientation.
    pub fn push_imu(&mut self, gyro: GyroSample, accel: Option<[f32; 3]>) -> ImuState {
        let state = self
            .imu
            .update([gyro.x, gyro.y, gyro.z], accel, gyro.timestamp_ns);
        self.eis.push_sample(gyro);
        state
    }

    /// Latest fused orientation.
    pub fn imu_state(&self) -> ImuState {
        self.imu.state()
    }

    /// Feed a proximity reading; returns the smoothed gain.
    pub fn update_proximity(&mut self, raw: Option<f32>) -> f32 {
        self.proximity.update(raw)
    }

    pub fn gain(&self) -> f32 {
        self.proximity.gain()
    }

    /// Recompute the warp grid for a frame.
    ///
    /// Returns `None` on the first frame (EIS has no compensation yet) or when
    /// the frame size is degenerate. Otherwise the grid is `[1, H, W, 2]`
    /// normalized sampling coordinates, with the EIS displacement blended
    /// toward identity by the proximity gain.
    pub fn update(
        &mut self,
        frame_ts_ns: i64,
        focal_px: f32,
        width: u32,
        height: u32,
    ) -> Option<&[f32]> {
        if width == 0 || height == 0 {
            return None;
        }
        let comp = self.eis.update(frame_ts_ns, focal_px, width, height)?;
        let gain = self.proximity.gain();
        let len = (width as usize) * (height as usize) * 2;
        if let Err(error) = self.grid.ensure(len) {
            log::warn!("warp grid mmap failed: {error}");
            return None;
        }
        EisEngine::write_warp_grid(width, height, &comp, self.grid.as_mut_slice());
        if self.dims != (width, height) || gain < 1.0 {
            scale_toward_identity(self.grid.as_mut_slice(), width, height, gain);
        }
        self.dims = (width, height);
        Some(self.grid.as_slice())
    }

    /// The most recently computed grid (empty before the first `update`).
    pub fn grid(&self) -> &[f32] {
        self.grid.as_slice()
    }
}

/// Blend a `[1, H, W, 2]` sampling grid toward the identity grid.
///
/// `gain = 1` leaves the grid untouched, `gain = 0` yields the identity grid
/// (no warp). The identity value for pixel `x` matches
/// [`EisEngine::compute_warp_grid`] with zero compensation: `2*x/w - 1`.
pub fn scale_toward_identity(grid: &mut [f32], width: u32, height: u32, gain: f32) {
    let gain = gain.clamp(0.0, 1.0);
    if gain >= 1.0 {
        return;
    }
    let (w, h) = (width as usize, height as usize);
    if grid.len() < w * h * 2 {
        return;
    }
    for y in 0..h {
        for x in 0..w {
            let idx = (y * w + x) * 2;
            let ix = 2.0 * x as f32 / width as f32 - 1.0;
            let iy = 2.0 * y as f32 / height as f32 - 1.0;
            grid[idx] = ix + (grid[idx] - ix) * gain;
            grid[idx + 1] = iy + (grid[idx + 1] - iy) * gain;
        }
    }
}

// ── Android NDK sensor connection ───────────────────────────────

/// One batched sensor read: the latest proximity distance, gyro samples and
/// accelerometer samples (all timestamped on the sensor clock).
#[derive(Debug, Default)]
pub struct SensorReading {
    pub proximity: Option<f32>,
    pub gyro: Vec<GyroSample>,
    /// Accelerometer readings `(timestamp_ns, [x, y, z])` in m/s².
    pub accel: Vec<(i64, [f32; 3])>,
}

/// Fused orientation estimate from a complementary filter.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ImuState {
    /// Rotation about the viewing axis, degrees.
    pub roll_deg: f32,
    /// Rotation about the horizontal axis, degrees.
    pub pitch_deg: f32,
    /// Integrated heading (no magnetometer), degrees.
    pub yaw_deg: f32,
}

/// Gyro + accelerometer fusion via a complementary filter.
///
/// The gyro integrates fast but drifts; the accelerometer gives an absolute
/// gravity reference but is noisy and motion-sensitive. The filter trusts the
/// gyro for short-term changes and slowly pulls roll/pitch toward the accel
/// estimate (yaw has no absolute reference and is gyro-only).
#[derive(Debug, Clone)]
pub struct ImuFusion {
    state: ImuState,
    /// Weight of the gyro prediction (0.9–0.99 typical).
    alpha: f32,
    last_ts_ns: i64,
}

impl Default for ImuFusion {
    fn default() -> Self {
        Self::new()
    }
}

impl ImuFusion {
    pub fn new() -> Self {
        Self {
            state: ImuState::default(),
            alpha: 0.98,
            last_ts_ns: 0,
        }
    }

    pub fn with_alpha(mut self, alpha: f32) -> Self {
        self.alpha = alpha.clamp(0.0, 1.0);
        self
    }

    pub fn state(&self) -> ImuState {
        self.state
    }

    /// Fuse one IMU sample. `gyro` is angular velocity in rad/s, `accel` is
    /// specific force in m/s² (gravity points along +Z when the device lies
    /// flat). Returns the updated orientation.
    pub fn update(&mut self, gyro: [f32; 3], accel: Option<[f32; 3]>, ts_ns: i64) -> ImuState {
        let dt = if self.last_ts_ns > 0 && ts_ns > self.last_ts_ns {
            ((ts_ns - self.last_ts_ns) as f32 / 1e9).min(0.1)
        } else {
            0.0
        };
        self.last_ts_ns = ts_ns;

        let rad_to_deg = 180.0 / std::f32::consts::PI;
        // Gyro prediction.
        let mut roll = self.state.roll_deg + gyro[0] * rad_to_deg * dt;
        let mut pitch = self.state.pitch_deg + gyro[1] * rad_to_deg * dt;
        let yaw = self.state.yaw_deg + gyro[2] * rad_to_deg * dt;

        // Gravity correction from the accelerometer (roll/pitch only).
        if let Some([ax, ay, az]) = accel {
            let norm = (ax * ax + ay * ay + az * az).sqrt();
            if norm > 1e-3 {
                let roll_acc = ay.atan2(az) * rad_to_deg;
                let pitch_acc = (-ax).atan2((ay * ay + az * az).sqrt()) * rad_to_deg;
                roll = self.alpha * roll + (1.0 - self.alpha) * roll_acc;
                pitch = self.alpha * pitch + (1.0 - self.alpha) * pitch_acc;
            }
        }

        self.state = ImuState {
            roll_deg: roll,
            pitch_deg: pitch,
            yaw_deg: yaw,
        };
        self.state
    }
}

/// Android proximity + gyroscope event source.
///
/// Must be created and polled on the same thread (the sensor event queue is
/// bound to that thread's `ALooper`).
#[cfg(target_os = "android")]
pub struct SensorSource {
    manager: *mut ndk_sys::ASensorManager,
    queue: *mut ndk_sys::ASensorEventQueue,
    proximity: *const ndk_sys::ASensor,
    gyro: *const ndk_sys::ASensor,
    accel: *const ndk_sys::ASensor,
}

#[cfg(target_os = "android")]
unsafe impl Send for SensorSource {}

#[cfg(target_os = "android")]
impl SensorSource {
    /// Open the default proximity and gyroscope sensors on this thread.
    ///
    /// Returns `None` when the platform has neither sensor or the queue cannot
    /// be created, so callers degrade to no stabilization gating.
    pub fn open() -> Option<Self> {
        use ndk_sys::*;
        unsafe {
            let looper = ALooper_prepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS as i32);
            if looper.is_null() {
                return None;
            }
            let manager = ASensorManager_getInstance();
            if manager.is_null() {
                return None;
            }
            let proximity = ASensorManager_getDefaultSensor(manager, ASENSOR_TYPE_PROXIMITY);
            let gyro = ASensorManager_getDefaultSensor(manager, ASENSOR_TYPE_GYROSCOPE);
            let accel = ASensorManager_getDefaultSensor(manager, ASENSOR_TYPE_ACCELEROMETER);
            if proximity.is_null() && gyro.is_null() && accel.is_null() {
                return None;
            }
            let queue =
                ASensorManager_createEventQueue(manager, looper, 3, None, std::ptr::null_mut());
            if queue.is_null() {
                return None;
            }
            if !proximity.is_null() {
                ASensorEventQueue_enableSensor(queue, proximity);
                // Proximity is slow; 10 Hz is plenty.
                ASensorEventQueue_setEventRate(queue, proximity, 100_000);
            }
            if !gyro.is_null() {
                ASensorEventQueue_enableSensor(queue, gyro);
                // 100 Hz matches the EIS ring buffer's design rate.
                ASensorEventQueue_setEventRate(queue, gyro, 10_000);
            }
            if !accel.is_null() {
                ASensorEventQueue_enableSensor(queue, accel);
                ASensorEventQueue_setEventRate(queue, accel, 10_000);
            }
            Some(Self {
                manager,
                queue,
                proximity,
                gyro,
                accel,
            })
        }
    }

    /// Drain the looper and queue without blocking, appending to `out`.
    pub fn poll(&self, out: &mut SensorReading) {
        use ndk_sys::*;
        unsafe {
            let mut fd = 0;
            let mut events = 0;
            let mut data: *mut std::ffi::c_void = std::ptr::null_mut();
            // A bounded drain: one dispatch per queued event, never blocking.
            for _ in 0..16 {
                ALooper_pollOnce(0, &mut fd, &mut events, &mut data);
                let mut buf: [ASensorEvent; 16] = std::mem::zeroed();
                let n = ASensorEventQueue_getEvents(self.queue, buf.as_mut_ptr(), buf.len());
                if n <= 0 {
                    break;
                }
                for event in buf.iter().take(n as usize) {
                    if event.type_ == ASENSOR_TYPE_PROXIMITY {
                        out.proximity = Some(event.__bindgen_anon_1.__bindgen_anon_1.distance);
                    } else if event.type_ == ASENSOR_TYPE_GYROSCOPE {
                        let v = event
                            .__bindgen_anon_1
                            .__bindgen_anon_1
                            .vector
                            .__bindgen_anon_1
                            .v;
                        out.gyro.push(GyroSample {
                            timestamp_ns: event.timestamp,
                            x: v[0],
                            y: v[1],
                            z: v[2],
                        });
                    } else if event.type_ == ASENSOR_TYPE_ACCELEROMETER {
                        let v = event
                            .__bindgen_anon_1
                            .__bindgen_anon_1
                            .vector
                            .__bindgen_anon_1
                            .v;
                        out.accel.push((event.timestamp, v));
                    }
                }
            }
        }
    }
}

#[cfg(target_os = "android")]
impl Drop for SensorSource {
    fn drop(&mut self) {
        use ndk_sys::*;
        unsafe {
            if !self.proximity.is_null() {
                ASensorEventQueue_disableSensor(self.queue, self.proximity);
            }
            if !self.gyro.is_null() {
                ASensorEventQueue_disableSensor(self.queue, self.gyro);
            }
            if !self.accel.is_null() {
                ASensorEventQueue_disableSensor(self.queue, self.accel);
            }
            ASensorManager_destroyEventQueue(self.manager, self.queue);
        }
    }
}

// ── Host fallback ───────────────────────────────────────────────

/// No-op sensor source on non-Android targets.
#[cfg(not(target_os = "android"))]
#[derive(Debug, Default)]
pub struct SensorSource;

#[cfg(not(target_os = "android"))]
impl SensorSource {
    pub fn open() -> Option<Self> {
        None
    }

    pub fn poll(&self, _out: &mut SensorReading) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn proximity_hysteresis_and_gain() {
        let mut p = ProximityStabilizer::new().with_tuning(3.0, 5.0, 0.5);
        // Far → gain stays at 1.
        assert_eq!(p.update(Some(10.0)), 1.0);
        assert!(!p.is_near());

        // Enter near at <= 3.0, gain decays toward 0.
        p.update(Some(0.0));
        assert!(p.is_near());
        let g = p.update(Some(0.0));
        assert!(g < 0.75, "gain should have decayed, got {g}");

        // Inside the hysteresis band (3..5) stays near.
        p.update(Some(4.0));
        assert!(p.is_near());

        // Exit near only at >= 5.0.
        p.update(Some(6.0));
        assert!(!p.is_near());
        let g = p.update(Some(6.0));
        assert!(g > 0.25, "gain should recover, got {g}");
    }

    #[test]
    fn no_sensor_keeps_gain() {
        let mut p = ProximityStabilizer::new();
        for _ in 0..10 {
            p.update(None);
        }
        assert_eq!(p.gain(), 1.0);
        assert!(!p.is_near());
    }

    #[test]
    fn identity_scaling_endpoints() {
        let (w, h) = (4u32, 3u32);
        let comp = [7.0, -5.0, 2.0];
        let original = EisEngine::compute_warp_grid(w, h, &comp);

        // gain 1 → unchanged.
        let mut grid = original.clone();
        scale_toward_identity(&mut grid, w, h, 1.0);
        assert_eq!(grid, original);

        // gain 0 → identity grid.
        let mut grid = original.clone();
        scale_toward_identity(&mut grid, w, h, 0.0);
        let identity = EisEngine::compute_warp_grid(w, h, &[0.0, 0.0, 0.0]);
        for (a, b) in grid.iter().zip(identity.iter()) {
            assert!((a - b).abs() < 1e-6, "expected identity, got {a} vs {b}");
        }
    }

    #[test]
    fn imu_accel_corrects_roll_and_pitch() {
        // Device lying flat: gravity along +Z → roll/pitch ≈ 0.
        let mut imu = ImuFusion::new().with_alpha(0.5);
        let mut state = ImuState::default();
        for i in 0..20 {
            state = imu.update(
                [0.0; 3],
                Some([0.0, 0.0, 9.81]),
                (i as i64 + 1) * 10_000_000,
            );
        }
        assert!(state.roll_deg.abs() < 1.0, "roll {}", state.roll_deg);
        assert!(state.pitch_deg.abs() < 1.0, "pitch {}", state.pitch_deg);

        // Tilted onto its left side: gravity along +Y → roll ≈ +90°.
        let mut imu = ImuFusion::new().with_alpha(0.5);
        for i in 0..40 {
            state = imu.update(
                [0.0; 3],
                Some([0.0, 9.81, 0.0]),
                (i as i64 + 1) * 10_000_000,
            );
        }
        assert!(
            (state.roll_deg - 90.0).abs() < 2.0,
            "roll {}",
            state.roll_deg
        );
    }

    #[test]
    fn imu_integrates_gyro_yaw_without_accel() {
        let mut imu = ImuFusion::new();
        // 1 rad/s about Z for 1 s → ~57.3° of yaw. Integrate in 10 × 100 ms
        // steps so no sample trips ImuFusion's 0.1 s dt clamp (the first
        // sample only establishes the time reference, dt = 0).
        let base = 1_000_000_000;
        imu.update([0.0, 0.0, 1.0], None, base);
        let mut state = ImuState::default();
        for i in 1..=10 {
            state = imu.update([0.0, 0.0, 1.0], None, base + i as i64 * 100_000_000);
        }
        assert!((state.yaw_deg - 57.3).abs() < 1.0, "yaw {}", state.yaw_deg);
    }

    #[test]
    fn imu_yaw_integration_clamps_large_dt() {
        let mut imu = ImuFusion::new();
        // A single 1 s step exceeds the 0.1 s stale-timestamp clamp: only
        // 0.1 s of rotation integrates → ~5.73°, not 57.3°.
        imu.update([0.0, 0.0, 1.0], None, 1_000_000_000);
        let state = imu.update([0.0, 0.0, 1.0], None, 2_000_000_000);
        assert!((state.yaw_deg - 5.73).abs() < 0.01, "yaw {}", state.yaw_deg);
    }

    #[test]
    fn warp_stabilizer_fuses_imu_into_state() {
        let mut s = WarpStabilizer::new();
        let gyro = GyroSample {
            timestamp_ns: 1_000_000_000,
            x: 0.0,
            y: 0.0,
            z: 0.0,
        };
        s.push_imu(gyro, Some([0.0, 9.81, 0.0]));
        let gyro2 = GyroSample {
            timestamp_ns: 1_050_000_000,
            ..gyro
        };
        let state = s.push_imu(gyro2, Some([0.0, 9.81, 0.0]));
        assert!(state.roll_deg > 0.0, "fused roll {}", state.roll_deg);
        assert_eq!(s.imu_state(), state);
    }

    #[test]
    fn warp_stabilizer_gates_grid_by_proximity() {
        let mut s = WarpStabilizer::new();
        // Establish a reference timestamp, feed motion, then update.
        s.push_gyro(GyroSample {
            timestamp_ns: 1_000_000_000,
            x: 0.5,
            y: -0.4,
            z: 0.2,
        });
        s.update(1_000_000_000, 500.0, 8, 8);
        s.push_gyro(GyroSample {
            timestamp_ns: 1_033_000_000,
            x: 0.5,
            y: -0.4,
            z: 0.2,
        });
        // Far: full grid.
        s.update_proximity(Some(10.0));
        let full = s.update(1_033_000_000, 500.0, 8, 8).map(<[f32]>::to_vec);
        let full = full.expect("compensation on second frame");

        // Drive near and let the gain decay to ~0, then the grid is identity.
        for _ in 0..40 {
            s.update_proximity(Some(0.0));
        }
        s.push_gyro(GyroSample {
            timestamp_ns: 1_066_000_000,
            x: 0.5,
            y: -0.4,
            z: 0.2,
        });
        let gated = s.update(1_066_000_000, 500.0, 8, 8).map(<[f32]>::to_vec);
        let gated = gated.expect("compensation on third frame");
        let identity = EisEngine::compute_warp_grid(8, 8, &[0.0, 0.0, 0.0]);
        let max_diff = gated
            .iter()
            .zip(identity.iter())
            .map(|(a, b)| (a - b).abs())
            .fold(0.0f32, f32::max);
        assert!(
            max_diff < 0.02,
            "near grid should be ~identity, max diff {max_diff}"
        );
        assert_ne!(full, gated);
    }
}
