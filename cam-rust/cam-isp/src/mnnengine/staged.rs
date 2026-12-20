//! Staged execution: prepare, run, finish and the blocking wrapper. Split
//! out of `mnnengine/mod.rs`.

use super::*;
use cam_types::frame_bytes::FrameBytes;
// Only the mnn-gated staged path narrows pool bytes into a mapping.
#[cfg(feature = "mnn")]
use cam_engine_common::display::f32_to_u8_into;
#[cfg(feature = "mnn")]
use cam_types::mmap_buffer::MmapVec;

impl MnnEngine {
    #[cfg(feature = "mnn")]
    pub fn prepare(&self, p: &ProcessParams) -> crate::error::IspResult<PreparedFrame<'_>> {
        let t_prep_start = Instant::now();
        let w = p.width;
        let h = p.height;
        let smax = p.sensor_max;
        let tw = p.target_width;
        let bayer_pattern = p.bayer_pattern;

        // Snapshot 3A before inference; holding the controller lock across the
        // MNN call would serialise every frame against the 3A maths.
        let ctrl = self.controller.lock().ok().map(|c| ControllerState {
            awb: c.get_awb_gains(),
            ccm: c.get_ccm(),
            tone: c.get_tone_params(),
            frames: c.frame_count,
            exposure_gain: c.get_effective_exposure_gain(),
            lsc: c.get_lsc_strength(),
        });
        let params = FrameParamsBuilder {
            normalizes_at_input: self.normalizes_at_input,
        }
        .resolve(ctrl.as_ref(), p);

        if !self.initialized {
            return Err(crate::error::IspError::Config("not init".into()));
        }

        let pool = self
            .pool
            .as_ref()
            .ok_or(crate::error::IspError::Config("no pool".into()))?;
        let mut slot = pool.acquire();
        let interp = &pool.interp;
        let t_start = Instant::now();
        let prep_setup_ns = (t_start - t_prep_start).as_nanos() as u64;
        debug!(
            "pipeline timer prepare_acquire={:?}",
            t_start - t_prep_start
        );

        // Reserve the worst-case H*W*4 output capacity: the graph's real output
        // geometry is only known after inference, and MNN silently overflows a
        // smaller buffer.
        let zero_copy = p.output_buffer.is_some();
        // An AHB output must be bound to the output tensor *before* the first
        // resize: MNN's Vulkan backend imports the AHB in `onAcquire`, which
        // only runs while the session tensors have no backing memory. Binding
        // it later leaves a normal device buffer in place and the CPU mapping
        // stays black. The same binding is reused for every frame on this
        // worker, so the two engines never contend for an output slot.
        let output_ahb = zero_copy
            && p.output_ahb.is_some_and(|binding| {
                let required = (tw as usize)
                    .saturating_mul(h as usize)
                    .saturating_mul(16)
                    .saturating_mul(4);
                if binding.len < required {
                    warn!(
                        "AHB output {}B is smaller than fused worst case {}B; using host copy",
                        binding.len, required
                    );
                    false
                } else {
                    true
                }
            });
        // An AHB input must be bound to the input tensor *before* the first
        // resize: MNN's Vulkan backend imports the AHB in `onAcquire`, which
        // only runs while the session tensors have no backing memory. Binding
        // it later leaves a normal host-upload buffer in place and the GPU
        // still pays a host→device copy. The same binding is reused for every
        // frame on this worker.
        let input_ahb = p.input_ahb.is_some_and(|binding| {
            let required = self.expected_input_elements.unwrap_or(0) as usize;
            if required == 0 {
                warn!("AHB input import skipped: expected input element count unknown");
                false
            } else if binding.len < required * 2 {
                warn!(
                    "AHB input {}B is smaller than model input {}B; using host upload",
                    binding.len,
                    required * 2
                );
                false
            } else {
                true
            }
        });
        let (out_ptr, max_out, buf_id) = if let Some(&(buf_ptr, buf_len)) = p.output_buffer.as_ref()
        {
            let max_out = (buf_len / 4) as i32;
            if max_out <= 0 {
                return Err(crate::error::IspError::Config(
                    "output_buffer too small for zero-copy inference".into(),
                ));
            }
            (buf_ptr as *mut f32, max_out, None)
        } else {
            let needed_capacity = (tw * h * 4) as usize;
            let mut pool = self.buf_pool.lock().unwrap();
            let (buf_id, buf) = pool.acquire(needed_capacity);
            (std::ptr::null_mut(), buf.len() as i32, Some(buf_id))
        };

        let mode = self.input_mode.unwrap_or(InputMode::RawInt);
        let packed_words = matches!(self.model_input_type, Some((0, 32)));
        let shape = if matches!(
            mode,
            InputMode::SplitInt32 | InputMode::SplitInt16 | InputMode::SplitFloat
        ) {
            vec![1, 2, h as i32, (w / 2).max(1) as i32]
        } else if packed_words {
            vec![1, 1, h as i32, (w / 2).max(1) as i32]
        } else {
            vec![1, 1, h as i32, w as i32]
        };

        let output_name = if interp
            .get_output(&slot.sess, "DisplayBlock/frame")
            .is_some()
        {
            "DisplayBlock/frame".to_string()
        } else {
            match interp.output_names(&slot.sess).first() {
                Some(n) => n.clone(),
                None => "DisplayBlock/frame".to_string(),
            }
        };
        let output_name_c =
            CString::new(output_name.as_str()).unwrap_or_else(|_| c"DisplayBlock/frame".to_owned());

        // set_shape is cheap; resizeSession is expensive on Vulkan, so only
        // propagate shapes when this slot has not seen this geometry before.
        let t_tensor_before = Instant::now();
        let needs_resize = slot.resized_for != Some((w, h));
        // The gain map follows the controller's LSC EMA, not the geometry.
        // Quantise it so a steady 3A costs one scalar compare per frame while
        // a real lens-shading change still rebuilds the map.
        let lsc_strength = ctrl.as_ref().map_or(0.0, |c| c.lsc);
        let lsc_bucket = Self::lsc_strength_bucket(lsc_strength);
        let sess_key = slot.sess.as_ptr() as usize;
        if needs_resize {
            if input_ahb {
                let frame_input_c = self
                    .frame_input_c
                    .as_ref()
                    .map_or(std::ptr::null(), |c| c.as_ptr());
                if frame_input_c.is_null() {
                    warn!("AHB input import skipped: frame input name is unknown");
                } else {
                    let binding = p.input_ahb.as_ref().expect("AHB input binding");
                    let rc = unsafe {
                        crate::mnn_sys::mnn_import_ahb_as_device_memory(
                            interp.as_ptr(),
                            slot.sess.as_ptr(),
                            binding.ptr,
                            frame_input_c,
                            1,
                        )
                    };
                    if rc != 0 {
                        warn!(
                            "AHB input import for '{}' failed: rc={rc}; using host upload",
                            self.frame_input_name.as_deref().unwrap_or("")
                        );
                    }
                }
            }
            if output_ahb {
                let binding = p.output_ahb.as_ref().expect("AHB output binding");
                let rc = unsafe {
                    crate::mnn_sys::mnn_import_ahb_as_device_memory(
                        interp.as_ptr(),
                        slot.sess.as_ptr(),
                        binding.ptr,
                        output_name_c.as_ptr(),
                        0,
                    )
                };
                if rc != 0 {
                    warn!(
                        "AHB output import for '{}' failed: rc={rc}; using host copy fallback",
                        output_name
                    );
                }
            }
            // Must run BEFORE `resizeSession` so the Mul broadcast check sees
            // consistent shapes (see `write_vignetting_gain`).
            Self::write_vignetting_gain(&slot.tensor_pool, interp, &slot.sess, h, w, lsc_strength);
            self.lsc_buckets
                .lock()
                .unwrap()
                .insert(sess_key, lsc_bucket);
            let frame_t = interp
                .get_input(&slot.sess, self.frame_input_name.as_deref().unwrap_or(""))
                .or_else(|| interp.get_first_input(&slot.sess));
            if let Some(t) = frame_t {
                let _ = t.set_shape(interp.as_ptr(), slot.sess.as_ptr(), &shape);
            }
            if let Err(e) = slot.sess.resize() {
                return Err(crate::error::IspError::Mnn(format!(
                    "session resize failed for {w}x{h} (mode={mode:?}): {e}. \
                     The graph cannot be resized to this input geometry — check \
                     that every shape-dependent block got concrete_h/concrete_w \
                     at build time."
                )));
            }
            slot.resized_for = Some((w, h));
            slot.refresh_tensors(interp);
        } else if self.lsc_buckets.lock().unwrap().get(&sess_key).copied() != Some(lsc_bucket) {
            // Geometry is unchanged but the 3A moved the lens-shading target
            // across a bucket: rebuild the map and re-upload it through the
            // same host-write path the resize uses (`set_shape` +
            // `upload_f32`, never the dedup cache). No `resizeSession` — the
            // tensor shapes already match this geometry.
            Self::write_vignetting_gain(&slot.tensor_pool, interp, &slot.sess, h, w, lsc_strength);
            self.lsc_buckets
                .lock()
                .unwrap()
                .insert(sess_key, lsc_bucket);
        }

        let (tensors, cache) = slot.extra_inputs();
        self.set_extra_inputs(
            tensors,
            cache,
            params.ccm.as_ref(),
            &params.tone,
            params.bayer.as_ref(),
            params.awb.as_ref(),
            bayer_pattern,
            p.isp_params.as_ref(),
            p.warp_grid,
            p.warp_shading,
            params.input_scale,
            smax,
            p.blc_values.as_ref(),
            params.exposure_gain,
        );
        let prep_tensors_ns = (Instant::now() - t_tensor_before).as_nanos() as u64;
        debug!(
            "pipeline stage=tensor_assign needs_resize={} elapsed={:?}",
            needs_resize,
            std::time::Duration::from_nanos(prep_tensors_ns)
        );

        let out_tensor = interp.get_output(&slot.sess, &output_name);
        let out_type = out_tensor.as_ref().map_or(4, |t| t.data_type());
        let out_shape = out_tensor.as_ref().map(|t| t.shape()).unwrap_or_default();
        let layout = Self::derive_output_layout(
            &out_shape,
            out_type,
            p.output_format,
            self.has_fused_display,
            p.target_width,
            p.target_height,
        );
        if layout.channel_mismatch {
            CHANNEL_MISMATCH.report(|| {
                warn!(
                    "output channel mismatch: graph produced {} channels, {:?} expects {}. \
                 The profile's `output_format` and `ProcessParams::output_format` \
                 must agree, or every plane lands in the wrong place.",
                    layout.graph_channels,
                    p.output_format,
                    p.output_format.channel_count()
                );
            });
        }
        OUTPUT_LAYOUT.report(|| {
            info!(
                "output layout: name='{}' type={} shape={:?} pixels={} channels={} elem={} \
                 packed_u32={} packed_display={} raw={}",
                output_name,
                out_type,
                out_shape,
                layout.pixels,
                layout.graph_channels,
                layout.graph_elem,
                layout.packed_u32,
                layout.packed_display,
                layout.is_raw_output
            );
        });
        let t_prep_end = Instant::now();
        debug!(
            "pipeline timer prepare_total={:?}",
            t_prep_end - t_prep_start
        );
        Ok(PreparedFrame {
            slot,
            meta: PreparedMeta {
                w,
                h,
                target_width: tw,
                target_height: p.target_height,
                sensor_max: smax,
                bayer_pattern,
                output_format: p.output_format,
                mode,
                shape,
                output_name,
                output_name_c,
                layout,
                out_ptr,
                max_out,
                buf_id,
                zero_copy,
                output_ahb,
                input_generation: p.input_ahb.map_or(0, |binding| binding.fences.generation),
                input_ahb_ptr: p.input_ahb.map_or(null_mut(), |binding| binding.ptr),
                output_generation: p.output_ahb.map_or(0, |binding| binding.fences.generation),
                prep_setup_ns,
                prep_tensors_ns,
            },
            t_prep_start,
            t_prep_end,
        })
    }

    /// Run a frame whose controller tensors are already uploaded.
    ///
    /// `p` must describe the same geometry/format and zero-copy buffers used
    /// for [`Self::prepare`] and must not change the controller-derived fields
    /// it captured; the staged path deliberately does not upload them twice.
    /// The returned
    /// [`PendingStats`] holds the session open for the deferred 3A readback.
    /// Call [`Self::finish`] after the frame has been presented.
    #[cfg(feature = "mnn")]
    pub fn run_prepared<'a>(
        &self,
        prepared: PreparedFrame<'a>,
        p: &ProcessParams,
    ) -> crate::error::IspResult<(IspFrame, PendingStats<'a>)> {
        let PreparedFrame {
            mut slot,
            mut meta,
            t_prep_start,
            t_prep_end,
        } = prepared;
        if p.width != meta.w || p.height != meta.h {
            return Err(crate::error::IspError::Config(format!(
                "prepared geometry {}x{} does not match frame {}x{}",
                meta.w, meta.h, p.width, p.height
            )));
        }
        if let Some(binding) = p.input_ahb.as_ref() {
            let generation = binding.fences.generation;
            if generation != meta.input_generation {
                return Err(crate::error::IspError::Config(format!(
                    "prepared input AHB generation {} does not match frame generation {}",
                    meta.input_generation, generation
                )));
            }
            if binding.fences.acquire.is_valid() {
                warn!(
                    "input AHB acquire fence fd {} is not waited by the MNN Vulkan path yet; \
                     staged inference must not consume it until P2b lands",
                    binding.fences.acquire.fd
                );
            }
        }
        if let Some(binding) = p.output_ahb.as_ref() {
            let generation = binding.fences.generation;
            if generation != meta.output_generation {
                return Err(crate::error::IspError::Config(format!(
                    "prepared output AHB generation {} does not match frame generation {}",
                    meta.output_generation, generation
                )));
            }
        }

        // A camera AHB is a different buffer on every capture. `prepare()` may
        // have bound the pooled slot while the frame arrived with the reader's
        // AHB. Re-acquire only the frame-input tensor after changing its device
        // pointer: a full `resizeSession` reallocates every pipeline tensor and
        // fails with OUT_OF_MEMORY on Vulkan.
        let pool = self
            .pool
            .as_ref()
            .ok_or(crate::error::IspError::Config("no pool".into()))?;
        let interp = &pool.interp;
        let frame_name_ptr = self
            .frame_input_c
            .as_ref()
            .map_or(std::ptr::null(), |c| c.as_ptr());
        let frame_input_ptr = p.input_ahb.map_or(null_mut(), |binding| binding.ptr);
        if !self.ahb_import_available.load(Ordering::Relaxed) {
            meta.input_ahb_ptr = null_mut();
        } else if frame_input_ptr != meta.input_ahb_ptr {
            if frame_name_ptr.is_null() {
                warn!("input AHB rebind skipped: frame input name is unknown");
            } else {
                let capacity_ok = match p.input_ahb.as_ref() {
                    Some(binding) => {
                        let required = self.expected_input_elements.unwrap_or(0) as usize;
                        let needed = required.saturating_mul(4);
                        let mut described = 0u64;
                        let actual = if unsafe {
                            crate::mnn_sys::mnn_ahb_capacity_bytes(binding.ptr, &mut described)
                        } == 0
                        {
                            described as usize
                        } else {
                            binding.len
                        };
                        if needed > 0 && actual < needed {
                            warn!(
                                "camera AHB {}B cannot back a {}B Vulkan tensor; using host upload",
                                actual, needed
                            );
                            self.ahb_import_available.store(false, Ordering::Relaxed);
                            false
                        } else {
                            true
                        }
                    }
                    None => true,
                };
                let next_ptr = if capacity_ok {
                    frame_input_ptr
                } else {
                    null_mut()
                };
                match slot.sess.rebind_ahb(next_ptr, frame_name_ptr, 0) {
                    Ok(()) => {
                        meta.input_ahb_ptr = next_ptr;
                        slot.refresh_tensors(interp);
                    }
                    Err((rc, detail)) => {
                        if rc == -7 {
                            return Err(crate::error::IspError::Config(format!(
                                "input AHB rebind left tensor without device memory: {detail}"
                            )));
                        }
                        warn!(
                            "input AHB rebind failed: rc={rc}; {detail}; \
                             disabling AHB import for this engine, using host upload"
                        );
                        meta.input_ahb_ptr = null_mut();
                        self.ahb_import_available.store(false, Ordering::Relaxed);
                    }
                }
            }
        }

        // MNN can replace a tensor's backend memory during execution. Verify
        // the frame input immediately before inference so a dropped AHB flag
        // cannot silently turn the run into a host upload. The host bytes stay
        // intact as the fallback when this rebind fails.
        if self.ahb_input_rebind && !frame_name_ptr.is_null() && !meta.input_ahb_ptr.is_null() {
            let mut bound_ptr = null_mut();
            let rc = unsafe {
                crate::mnn_sys::mnn_tensor_ahb_binding(
                    interp.as_ptr(),
                    slot.sess.as_ptr(),
                    frame_name_ptr,
                    &mut bound_ptr,
                )
            };
            if rc != 0 {
                warn!("input AHB binding query failed: rc={rc}; using host upload");
            } else if bound_ptr != meta.input_ahb_ptr {
                match slot.sess.rebind_ahb(meta.input_ahb_ptr, frame_name_ptr, 0) {
                    Ok(()) => slot.refresh_tensors(interp),
                    Err((rc, detail)) => {
                        if rc == -7 {
                            return Err(crate::error::IspError::Config(format!(
                                "input AHB rebind left tensor without device memory: {detail}"
                            )));
                        }
                        warn!(
                            "input AHB binding was lost and rebind failed: rc={rc}; {detail}; \
                             using host upload"
                        );
                        meta.input_ahb_ptr = null_mut();
                    }
                }
            }
        }
        let sess = &slot.sess;
        INPUT_MEMORY.report(|| {
            if !frame_name_ptr.is_null() {
                let flags = unsafe {
                    crate::mnn_sys::mnn_input_memory_flags(
                        interp.as_ptr(),
                        sess.as_ptr(),
                        frame_name_ptr,
                    )
                };
                // MNN_MEMORY_AHARDWAREBUFFER (0x2000) makes both run helpers skip
                // the host upload; anything else means `p.buf` is uploaded.
                info!(
                    "input binding: flags=0x{flags:x} ahb_backed={} frame_ahb={:p} bound_ahb={:p} \
                 ahb_import_available={} host_buf={}B",
                    flags == 0x2000,
                    frame_input_ptr,
                    meta.input_ahb_ptr,
                    self.ahb_import_available.load(Ordering::Relaxed),
                    p.buf.len()
                );
            }
        });
        if meta.zero_copy {
            let (ptr, len) = p.output_buffer.ok_or(crate::error::IspError::Config(
                "prepared zero-copy frame lost its output buffer".into(),
            ))?;
            if ptr as *mut f32 != meta.out_ptr {
                return Err(crate::error::IspError::Config(format!(
                    "prepared output pointer {:p} does not match frame pointer {:p}",
                    meta.out_ptr, ptr
                )));
            }
            if (len / 4) as i32 != meta.max_out {
                return Err(crate::error::IspError::Config(format!(
                    "output buffer {}B does not match prepared capacity {}B",
                    len,
                    meta.max_out.saturating_mul(4)
                )));
            }
        }

        let w = meta.w;
        let h = meta.h;
        let mut buf_guard = self.buf_pool.lock().unwrap();
        let out_ptr = if meta.zero_copy {
            meta.out_ptr
        } else {
            let id = meta.buf_id.ok_or(crate::error::IspError::Config(
                "prepared buffer id missing".into(),
            ))?;
            let buf = buf_guard.buffer_mut(id);
            if buf.len() < meta.max_out as usize {
                return Err(crate::error::IspError::Config(format!(
                    "output buffer {} shrank below prepared capacity {}",
                    id, meta.max_out
                )));
            }
            buf.as_mut_ptr()
        };
        let max_out = meta.max_out;
        let mode = meta.mode;

        INPUT_PROBE.report(|| {
            if p.buf.len() >= 2 {
                let u16s: &[u16] = unsafe {
                    std::slice::from_raw_parts(p.buf.as_ptr() as *const u16, p.buf.len() / 2)
                };
                let step = (u16s.len() / 4096).max(1);
                let (mut min, mut max, mut sum, mut count) = (u16::MAX, 0u16, 0u64, 0usize);
                for &v in u16s.iter().step_by(step) {
                    min = min.min(v);
                    max = max.max(v);
                    sum += v as u64;
                    count += 1;
                }
                let first = u16s
                    .iter()
                    .take(4)
                    .map(|v| format!("{v:04x}"))
                    .collect::<Vec<_>>()
                    .join(" ");
                info!(
                    "input probe: mode={:?} {}x{} buf={}B samples={} min={} max={} mean={:.1} \
                 first=[{first}]",
                    mode,
                    w,
                    h,
                    p.buf.len(),
                    u16s.len(),
                    min,
                    max,
                    sum as f64 / count.max(1) as f64
                );
            }
        });

        let split_scratch_i32: Option<std::sync::MutexGuard<'_, Vec<i32>>>;
        let split_scratch_16: Option<std::sync::MutexGuard<'_, Vec<i16>>>;
        let scratch_f32: Option<std::sync::MutexGuard<'_, Vec<f32>>>;
        match mode {
            InputMode::SplitInt32 => {
                let pairs = ((w / 2).max(1) as usize) * h as usize;
                let mut guard = self.split_scratch.lock().unwrap();
                if guard.len() != pairs * 2 {
                    guard.resize(pairs * 2, 0);
                }
                let u16s: &[u16] = unsafe {
                    std::slice::from_raw_parts(p.buf.as_ptr() as *const u16, p.buf.len() / 2)
                };
                for i in 0..pairs {
                    guard[i] = u16s[2 * i] as i32;
                    guard[pairs + i] = u16s[2 * i + 1] as i32;
                }
                split_scratch_i32 = Some(guard);
                split_scratch_16 = None;
                scratch_f32 = None;
            }
            InputMode::SplitInt16 => {
                let pairs = ((w / 2).max(1) as usize) * h as usize;
                let mut guard = self.split_scratch_i16.lock().unwrap();
                if guard.len() != pairs * 2 {
                    guard.resize(pairs * 2, 0);
                }
                let u16s: &[u16] = unsafe {
                    std::slice::from_raw_parts(p.buf.as_ptr() as *const u16, p.buf.len() / 2)
                };
                for i in 0..pairs {
                    guard[i] = u16s[2 * i] as i16;
                    guard[pairs + i] = u16s[2 * i + 1] as i16;
                }
                split_scratch_i32 = None;
                split_scratch_16 = Some(guard);
                scratch_f32 = None;
            }
            InputMode::SplitFloat => {
                let pairs = ((w / 2).max(1) as usize) * h as usize;
                let mut guard = self.scratch_f32.lock().unwrap();
                if guard.len() != pairs * 2 {
                    guard.resize(pairs * 2, 0.0);
                }
                let u16s: &[u16] = unsafe {
                    std::slice::from_raw_parts(p.buf.as_ptr() as *const u16, p.buf.len() / 2)
                };
                for i in 0..pairs {
                    guard[i] = u16s[2 * i] as f32;
                    guard[pairs + i] = u16s[2 * i + 1] as f32;
                }
                split_scratch_i32 = None;
                split_scratch_16 = None;
                scratch_f32 = Some(guard);
            }
            InputMode::RawFloat => {
                let total = (w as usize) * (h as usize);
                let mut guard = self.scratch_f32.lock().unwrap();
                if guard.len() != total {
                    guard.resize(total, 0.0);
                }
                let u16s: &[u16] = unsafe {
                    std::slice::from_raw_parts(p.buf.as_ptr() as *const u16, p.buf.len() / 2)
                };
                for i in 0..total {
                    guard[i] = u16s[i] as f32;
                }
                split_scratch_i32 = None;
                split_scratch_16 = None;
                scratch_f32 = Some(guard);
            }
            InputMode::RawInt => {
                split_scratch_i32 = None;
                split_scratch_16 = None;
                scratch_f32 = None;
            }
        }

        let output_name_ptr = &meta.output_name_c;
        let (buffer_ptr, buffer_type_code, buffer_type_bits, path_str) = match mode {
            InputMode::SplitInt32 => (
                split_scratch_i32.as_ref().unwrap().as_ptr() as *const c_void,
                0,
                32,
                "packed_split",
            ),
            InputMode::SplitInt16 => (
                split_scratch_16.as_ref().unwrap().as_ptr() as *const c_void,
                0,
                16,
                "packed_split_i16",
            ),
            InputMode::SplitFloat => (
                scratch_f32.as_ref().unwrap().as_ptr() as *const c_void,
                2,
                32,
                "split_f32",
            ),
            InputMode::RawFloat => (
                scratch_f32.as_ref().unwrap().as_ptr() as *const c_void,
                2,
                32,
                "raw_f32",
            ),
            InputMode::RawInt => {
                let (code, bits) = self.model_input_type.unwrap_or((0, 16));
                let input_ptr = if let Some(&(ptr, _)) = p.input_buffer.as_ref() {
                    ptr as *const c_void
                } else {
                    p.buf.as_ptr() as *const c_void
                };
                (input_ptr, code, bits, "raw_zero_copy")
            }
        };
        // TODO(engine-seams): RawInt passes the INT32 frame buffer verbatim (shape [1,1,H,W/2]
        // when model_input_type==(0,32), staged.rs:125-126). If MNN accepts the gpu_split head's
        // integer ops, RawInt is the mnn binding for LITE post-flip; no engine-side lane split
        // needed. See docs/isp/20261219-engine-profile-matrix.md
        let input_shape = &meta.shape;
        debug!(
            "pipeline stage=write_input buf={}B -> mode={:?} shape=[1,{},{},{}]",
            p.buf.len(),
            mode,
            input_shape[1],
            input_shape[2],
            input_shape[3]
        );
        let t_infer_start = Instant::now();
        let t_infer_end: Instant;
        let mut n: i32;
        // The display AHB mapping is gralloc-padded; pass its row pitch so the
        // C++ output copy writes rows at the real stride instead of shearing
        // the picture. `0` keeps the tight path byte-identical.
        let output_row_stride = p.output_ahb.map_or(0, |binding| binding.row_stride) as i32;
        unsafe {
            if meta.zero_copy {
                // A camera AHB was rebound above when its pointer changed; a
                // stable pooled input AHB remains bound from prepare().
                let mut imported_output = false;
                if !meta.output_ahb {
                    // Without the prepared AHB binding the output tensor owns
                    // its device memory; import per call and copy back below.
                    if let Some(binding) = p.output_ahb.as_ref() {
                        let rc = crate::mnn_sys::mnn_import_ahb_as_device_memory(
                            interp.as_ptr(),
                            sess.as_ptr(),
                            binding.ptr as *const c_void,
                            output_name_ptr.as_ptr(),
                            0,
                        );
                        if rc != 0 {
                            warn!(
                                "AHB import for output '{}' failed: rc={rc}",
                                meta.output_name
                            );
                        } else {
                            imported_output = true;
                        }
                    }
                }
                if meta.output_ahb {
                    // No copyToHostTensor: the GPU wrote into the caller's AHB.
                    let output_ahb_ptr = p.output_ahb.map_or(std::ptr::null(), |b| b.ptr);
                    n = crate::mnn_sys::mnn_run_ahb_output(
                        interp.as_ptr(),
                        sess.as_ptr(),
                        frame_name_ptr,
                        output_name_ptr.as_ptr(),
                        buffer_ptr,
                        buffer_type_code,
                        buffer_type_bits,
                        input_shape.as_ptr(),
                        input_shape.len() as i32,
                        max_out,
                        output_ahb_ptr,
                    );
                    if n == -10 {
                        // Import did not survive resize: fall back to a copy
                        // into the same AHB mapping rather than drop the frame.
                        // Report the MNN-side cause and the host pool snapshot
                        // so a lost binding cannot be confused with an
                        // exhausted or undersized pool.
                        let detail = mnn_last_error_string();
                        warn!(
                            "AHB output binding lost on '{}'; falling back to host copy. \
                             MNN: {} | host pool: {} | AHB slot: {}B, generation {}",
                            meta.output_name,
                            detail,
                            buf_guard.status(),
                            max_out.saturating_mul(4),
                            meta.output_generation
                        );
                        n = crate::mnn_sys::mnn_run_true_zero_copy(
                            interp.as_ptr(),
                            sess.as_ptr(),
                            frame_name_ptr,
                            output_name_ptr.as_ptr(),
                            buffer_ptr,
                            buffer_type_code,
                            buffer_type_bits,
                            input_shape.as_ptr(),
                            input_shape.len() as i32,
                            out_ptr,
                            max_out,
                            output_row_stride,
                        );
                    }
                } else {
                    n = crate::mnn_sys::mnn_run_true_zero_copy(
                        interp.as_ptr(),
                        sess.as_ptr(),
                        frame_name_ptr,
                        output_name_ptr.as_ptr(),
                        buffer_ptr,
                        buffer_type_code,
                        buffer_type_bits,
                        input_shape.as_ptr(),
                        input_shape.len() as i32,
                        out_ptr,
                        max_out,
                        output_row_stride,
                    );
                }
                // Input AHB stays bound for the worker lifetime (bound before
                // resize in prepare()); do not release per frame.
                if imported_output {
                    let rc = crate::mnn_sys::mnn_release_ahb_device_memory(
                        interp.as_ptr(),
                        sess.as_ptr(),
                        output_name_ptr.as_ptr(),
                    );
                    if rc != 0 {
                        warn!(
                            "AHB release for output '{}' failed: rc={rc}",
                            meta.output_name
                        );
                    }
                }
            } else {
                n = crate::mnn_sys::mnn_run_with_output(
                    interp.as_ptr(),
                    sess.as_ptr(),
                    frame_name_ptr,
                    buffer_ptr,
                    buffer_type_code,
                    buffer_type_bits,
                    input_shape.as_ptr(),
                    input_shape.len() as i32,
                    output_name_ptr.as_ptr(),
                    out_ptr,
                    max_out,
                );
            }
            t_infer_end = Instant::now();
            let info_c = crate::mnn_sys::MNN_GetSessionInfoString(sess.as_ptr());
            if !info_c.is_null() {
                let info = CStr::from_ptr(info_c).to_string_lossy();
                debug!("MNN profiling info:\n{}", info);
            }
        }

        if n <= 0 {
            let detail = mnn_last_error_string();
            error!(
                "MNN inference failed: n={} (input={}x{}, output_name='{}', path={})",
                n, w, h, meta.output_name, path_str
            );
            if detail.is_empty() {
                error!("  This usually means the MNN IspChainFusion pass computed wrong output dimensions.");
                error!("  Check that RawInputBlock has concrete_h and concrete_w set (not -1).");
            } else {
                error!("  MNN reported: {detail}");
            }
            let reason = if detail.is_empty() {
                format!("MNN inference failed: n={n} (input={w}x{h})")
            } else {
                format!("MNN inference failed: n={n} (input={w}x{h}): {detail}")
            };
            return Err(crate::error::IspError::Mnn(reason));
        }
        STAGE_PROBE.report(|| {
            // Stage tensors live at the pipeline (input) resolution, which can
            // be far larger than the output layout — a layout-sized buffer makes
            // MNN return -5 (buffer too small) and hides where zeros appear.
            let need = (w as usize)
                .saturating_mul(h as usize)
                .saturating_mul(4)
                .max(1);
            let mut probe = vec![0f32; need];
            for name in [
                "NormalizeBlcUnpack32Cfa/frame",
                "DEMOSAICCCMBLOCK/W",
                "DemosaicCcmBlock/frame",
                "ToneBlock/frame",
                "aux_hook_out/out",
                "RotateBlock/frame",
            ] {
                match interp.read_output_floats(sess, name, &mut probe) {
                    Some(n) => {
                        let s = &probe[..n];
                        let (mut mn, mut mx, mut sum) = (f32::MAX, f32::MIN, 0f64);
                        let mut bad = 0usize;
                        for &v in s {
                            if !v.is_finite() {
                                bad += 1;
                                continue;
                            }
                            mn = mn.min(v);
                            mx = mx.max(v);
                            sum += v as f64;
                        }
                        info!(
                            "stage probe {name}: n={n} min={mn:.4} max={mx:.4} mean={:.4} \
                             nonfinite={bad}",
                            sum / n.max(1) as f64
                        );
                        if name == "ToneBlock/frame" || name == "aux_hook_out/out" {
                            let head: Vec<String> =
                                s.iter().take(8).map(|v| format!("{v:.4}")).collect();
                            info!("stage probe {name} head: [{}]", head.join(", "));
                        }
                    }
                    None => info!("stage probe {name}: not readable"),
                }
            }
        });
        debug!(
            "pipeline stage=infer_done path={} ({}x{} -> {} elts) infer={:?}",
            path_str,
            w,
            h,
            n,
            t_infer_end - t_infer_start
        );

        let t_output_meta = Instant::now();
        let layout = meta.layout;
        let out_type = layout.out_type;
        let oh = layout.out_h;
        let ow = layout.out_w;
        let graph_channels = layout.graph_channels;

        let n_valid = n.max(0) as usize;
        let out_elems = n_valid.min(layout.pixels * layout.graph_channels);
        let graph_elem = layout.graph_elem;
        let valid_bytes = out_elems * graph_elem;
        let narrow = !(layout.packed_u32 || layout.is_raw_output || layout.packed_display);
        let home = output_home(meta.output_ahb, meta.zero_copy);
        let data_out: FrameBytes = match home {
            // MNN wrote the frame straight into the caller's AHB; the pixels
            // are not in host memory and the presenter reads the handle.
            OutputHome::Ahb => FrameBytes::default(),
            // The AHB binding was unusable, so MNN wrote into the caller's
            // host-mapped buffer. The returned frame references that buffer
            // through `external_data` (zero_copy implies `output_buffer`,
            // re-verified above) and `frame.data` stays empty — copying the
            // bytes into a host buffer was ~5 MB/frame of churn that only the
            // diagnostics below sampled and then dropped. Sample the buffer
            // in place instead.
            OutputHome::CallerBuffer => FrameBytes::default(),
            OutputHome::PoolBuffer if narrow => {
                let id = meta.buf_id.expect("pool buffer id");
                let buf = buf_guard.buffer_mut(id);
                let buf_bytes = unsafe {
                    std::slice::from_raw_parts_mut(buf.as_mut_ptr() as *mut u8, valid_bytes)
                };
                // Narrow the f32 display bytes straight into a fresh mapping:
                // the same one-byte-per-element write the old heap `Vec`
                // paid, minus the scudo churn — the mapping's pages return
                // to the kernel when the frame drops.
                let mut map = MmapVec::<u8>::zeroed(valid_bytes / 4).map_err(|e| {
                    crate::error::IspError::Memory(format!("pool output mmap failed: {e}"))
                })?;
                f32_to_u8_into(buf_bytes, map.as_mut_slice());
                FrameBytes::from_mmap(map)
            }
            OutputHome::PoolBuffer => {
                let id = meta.buf_id.expect("pool buffer id");
                let buf = buf_guard.buffer_mut(id);
                let buf_bytes =
                    unsafe { std::slice::from_raw_parts(buf.as_ptr() as *const u8, valid_bytes) };
                // The pool buffer is engine scratch the buf_guard returns for
                // reuse, so the frame must own its bytes: copy them into an
                // anonymous mapping — one copy, the same byte count the old
                // heap `to_vec` paid — and hand the mapping to the frame.
                MmapVec::<u8>::from_slice(buf_bytes)
                    .map_err(|e| {
                        crate::error::IspError::Memory(format!("pool output mmap failed: {e}"))
                    })
                    .map(FrameBytes::from_mmap)?
            }
        };
        // Borrowed view of the finished pixels for the diagnostics below:
        // the buffer MNN wrote for the Ahb/CallerBuffer homes, the owned
        // frame bytes for the pool home.
        let out_probe: &[u8] = match home {
            OutputHome::PoolBuffer => &data_out[..],
            _ => unsafe { std::slice::from_raw_parts(out_ptr as *const u8, valid_bytes) },
        };
        let t_output_copy = Instant::now();

        OUTPUT_WORDS.report(|| {
            if !narrow && home != OutputHome::Ahb && out_probe.len() >= 32 {
                let words: Vec<i32> = out_probe[..32]
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .map(|b| i32::from_le_bytes(*b))
                    .collect();
                let mut probe = vec![0f32; (ow * oh * graph_channels).max(8)];
                let n = interp.read_output_floats(sess, "DisplayBlock/frame", &mut probe);
                let direct: Vec<i32> = probe.iter().take(8).map(|v| v.to_bits() as i32).collect();
                info!(
                    "output words: out[0..8]={:?} tensor[0..8]={:?} (read n={:?}, {} words)",
                    &words[..8],
                    direct,
                    n,
                    out_probe.len() / 4
                );
                for iname in ["DisplayBlock/pack_pair_w", "DisplayBlock/pack_pair_b"] {
                    if let Some(t) = interp.get_input(sess, iname) {
                        let p = unsafe { crate::mnn_sys::mnn_tensor_get_host_data(t.handle()) };
                        if !p.is_null() {
                            let vals: Vec<String> = (0..8)
                                .map(|i| format!("{:.0}", unsafe { *p.add(i) }))
                                .collect();
                            info!("input {iname} host[0..8]: [{}]", vals.join(", "));
                        } else {
                            info!("input {iname}: host data null");
                        }
                    } else {
                        info!("input {iname}: not found");
                    }
                }
            }
        });

        if !data_out.is_empty() {
            let step = (data_out.len() / 128).max(1) | 1;
            if data_out.iter().step_by(step).all(|&b| b == 0) {
                let mut probe = vec![0.0f32; (oh * ow * graph_channels).max(4)];
                let disp_n = interp.read_output_floats(sess, "DisplayBlock/frame", &mut probe);
                let disp_max = probe.iter().fold(0.0f32, |m, v| m.max(v.abs()));
                warn!(
                    "black frame: bytes={} branch={} out_type={} out_elems={} graph={}x{} \
                     needs_resize={} session_display={:?} session_max_abs={:.4}",
                    data_out.len(),
                    if meta.zero_copy {
                        "zero_copy"
                    } else if layout.packed_u32 {
                        "packed_u32"
                    } else if layout.is_raw_output {
                        "raw"
                    } else if layout.packed_display {
                        "packed"
                    } else {
                        "narrow"
                    },
                    out_type,
                    out_elems,
                    ow,
                    oh,
                    meta.w != p.width || meta.h != p.height,
                    disp_n,
                    disp_max
                );
            }
        } else if !out_probe.is_empty() {
            // The GPU wrote into the AHB (or the caller-buffer fallback), so
            // the only way to tell a black result from a lost binding is to
            // sample the mapping we handed MNN. A silent all-zero buffer
            // presents as an all-black screen.
            let step = (out_probe.len() / 128).max(1) | 1;
            if out_probe.iter().step_by(step).all(|&b| b == 0) {
                warn!(
                    "black output: bytes={valid_bytes} home={home:?} out_elems={out_elems} \
                     graph={ow}x{oh} map={:p} generation={} needs_resize={}",
                    out_ptr,
                    meta.output_generation,
                    meta.w != p.width || meta.h != p.height
                );
            }
        }

        let measure_stats = self.stats_enabled.load(Ordering::Relaxed)
            && if self.stats_countdown.load(Ordering::Relaxed) == 0 {
                self.stats_countdown
                    .store(self.stats_interval.max(1) - 1, Ordering::Relaxed);
                true
            } else {
                self.stats_countdown.fetch_sub(1, Ordering::Relaxed);
                false
            };

        let t_frame_done = Instant::now();
        debug!(
            "pipeline timer path={} setup={:?} tensor_assign={:?} infer={:?} \
             output_meta={:?} output_copy={:?} frame={:?} stats_deferred={}",
            path_str,
            std::time::Duration::from_nanos(meta.prep_setup_ns),
            std::time::Duration::from_nanos(meta.prep_tensors_ns),
            t_infer_end - t_infer_start,
            t_output_meta - t_infer_end,
            t_output_copy - t_output_meta,
            t_frame_done - t_prep_start,
            measure_stats
        );
        // Every branch below ends with caller-owned memory (`external_data`)
        // or the staged `data_out` assigned exactly once. `IspFrame::new`
        // would zero a w·h·4 buffer that is immediately overwritten (~5 MB
        // @1080p, ~33 MB @4K per frame), so the frame starts from an empty
        // `FrameBytes` and receives its payload once.
        let mut frame = IspFrame::new_external(ow as u32, oh as u32, FrameFormat::Rgba8888);
        if meta.zero_copy {
            if let Some(&(ptr, _)) = p.output_buffer.as_ref() {
                frame.external_data = Some(ExternalBuffer {
                    ptr,
                    len: out_elems * graph_elem,
                });
            } else {
                frame.data = data_out;
            }
        } else {
            frame.data = data_out;
        }
        frame.params = p.isp_params.clone().unwrap_or_default();
        frame.aux = Some(IspAuxOutput {
            stats_measured: measure_stats,
            timing: Some(FramePhaseTimings {
                setup_ns: meta.prep_setup_ns,
                tensor_upload_ns: meta.prep_tensors_ns,
                inference_ns: (t_infer_end - t_infer_start).as_nanos() as u64,
                output_meta_ns: (t_output_meta - t_infer_end).as_nanos() as u64,
                output_copy_ns: (t_output_copy - t_output_meta).as_nanos() as u64,
                readback_ns: 0,
            }),
            ..Default::default()
        });
        frame.timestamp_ns = p.timestamp_ns;
        frame.prep_duration_ns = (t_prep_end - t_prep_start).as_nanos() as u64;
        frame.inference_duration_ns = (t_infer_end - t_infer_start).as_nanos() as u64;
        frame.total_duration_ns = (t_frame_done - t_prep_start).as_nanos() as u64;

        Ok((
            frame,
            PendingStats {
                slot,
                measure_stats,
                bayer_pattern: meta.bayer_pattern,
                t_prep_start,
            },
        ))
    }

    /// Read the deferred 3A statistics and update the controller.
    ///
    /// Call after the frame from [`Self::run_prepared`] has been presented. The
    /// returned total includes this phase, so `process()` keeps its old timing
    /// semantics while staged callers see pixels before this GPU→CPU stall.
    #[cfg(feature = "mnn")]
    pub fn finish(&self, pending: PendingStats<'_>) -> StagedFinish {
        let PendingStats {
            slot,
            measure_stats,
            bayer_pattern,
            t_prep_start,
        } = pending;
        let t_finish_start = Instant::now();
        let mut calib_vals: Option<[f32; 24]> = None;

        if measure_stats {
            let interp = slot.interp();
            let sess = &slot.sess;
            let mut cm_vals: Option<[f32; 3]> = None;
            let mut ts_vals: Option<[f32; 6]> = None;
            let mut hist_vals: Option<[f32; 16]> = None;
            let mut zone_data: Option<ZoneData> = None;

            fn read_output_f32(
                interp: &crate::mnn_sys::MnnInterpreterSafe,
                sess: &crate::mnn_sys::MnnSessionSafe,
                name: &str,
                max_n: usize,
            ) -> Option<Vec<f32>> {
                let mut buf = vec![0.0f32; max_n];
                let n = interp.read_output_floats(sess, name, &mut buf)?;
                let n = n.min(max_n);
                if n == 0 {
                    None
                } else {
                    Some(buf.into_iter().take(n).collect())
                }
            }

            {
                let names = interp.output_names(sess);
                debug!(
                    "session exposes {} outputs: {}",
                    names.len(),
                    names.join(", ")
                );
            }

            match read_output_f32(interp, sess, "ChannelMeansBlock/frame", 8) {
                Some(vals) => match vals.len() {
                    4 => {
                        let planes: [f32; 4] = [vals[0], vals[1], vals[2], vals[3]];
                        let rgb = crate::bayer_planes::planes_to_rgb(&planes, bayer_pattern);
                        debug!(
                            "stats: planes [{:.4}, {:.4}, {:.4}, {:.4}] (pattern {}) -> rgb [{:.4}, {:.4}, {:.4}]",
                            vals[0], vals[1], vals[2], vals[3], bayer_pattern,
                            rgb[0], rgb[1], rgb[2]
                        );
                        cm_vals = Some(rgb);
                    }
                    3 => {
                        debug!(
                            "stats: rgb channel means [{:.4}, {:.4}, {:.4}]",
                            vals[0], vals[1], vals[2]
                        );
                        cm_vals = Some([vals[0], vals[1], vals[2]]);
                    }
                    n => debug!(
                        "stats: ChannelMeansBlock/frame has {n} values; expected 3 (RGB) \
                         or 4 (CFA sites R,Gr,Gb,B)"
                    ),
                },
                None => debug!(
                    "stats: ChannelMeansBlock/frame unreadable - the controller gets no feedback"
                ),
            }
            if let Some(vals) = read_output_f32(interp, sess, "ToneStatsBlock/frame", 6) {
                let mut ts = [0.0f32; 6];
                let n = vals.len().min(6);
                ts[..n].copy_from_slice(&vals[..n]);
                ts_vals = Some(ts);
            }
            if let Some(vals) = read_output_f32(interp, sess, "CoarseHistogramBlock/frame", 16) {
                let mut hist = [0.0f32; 16];
                let n = vals.len().min(16);
                hist[..n].copy_from_slice(&vals[..n]);
                // The graph emits absolute per-bin counts; update_histogram
                // expects fractions summing to 1.0.
                crate::stats::normalize_histogram_counts(&mut hist);
                hist_vals = Some(hist);
            }
            if let Some(vals) = read_output_f32(interp, sess, "CalibrationBlock/frame", 24) {
                let mut cal = [0.0f32; 24];
                let n = vals.len().min(24);
                cal[..n].copy_from_slice(&vals[..n]);
                calib_vals = Some(cal);
            }
            if let Some(t) = interp.get_output(sess, "ZoneStatsBlock/frame") {
                if let Some(bytes) = t.as_bytes() {
                    let floats: &[f32] = unsafe {
                        std::slice::from_raw_parts(bytes.as_ptr() as *const f32, bytes.len() / 4)
                    };
                    let shape = t.shape();
                    if shape.len() >= 4 {
                        let rows = shape[2] as usize;
                        let cols = shape[3] as usize;
                        let mut zone_rgb = vec![vec![[0.0f32; 3]; cols]; rows];
                        for r in 0..rows {
                            for c in 0..cols {
                                let idx = r * cols + c;
                                if idx * 3 + 2 < floats.len() {
                                    zone_rgb[r][c][0] = floats[idx * 3];
                                    zone_rgb[r][c][1] = floats[idx * 3 + 1];
                                    zone_rgb[r][c][2] = floats[idx * 3 + 2];
                                }
                            }
                        }
                        zone_data = Some((rows, cols, zone_rgb));
                    }
                }
            }

            if let Ok(mut ctrl) = self.controller.lock() {
                let zone_init_needed = zone_data.is_some()
                    && !ctrl.zone_stats_enabled
                    && zone_data
                        .as_ref()
                        .map(|(r, c, _)| *r > 0 && *c > 0)
                        .unwrap_or(false);
                if zone_init_needed {
                    if let Some((rows, cols, _)) = zone_data.as_ref() {
                        ctrl.init_zone_stats(*rows, *cols);
                    }
                }
                let stats = ctrl.write_stats();
                if let Some(cm) = cm_vals {
                    stats.channel_means = cm;
                }
                if let Some(ts) = ts_vals {
                    let n = ts.len().min(6);
                    stats.tone_stats[..n].copy_from_slice(&ts[..n]);
                }
                if let Some(hist) = hist_vals {
                    let n = hist.len().min(16);
                    stats.histogram[..n].copy_from_slice(&hist[..n]);
                    stats.histogram_valid = true;
                }
                if let Some((_rows, _cols, zone_rgb)) = zone_data {
                    stats.zone_stats = zone_rgb;
                    stats.zone_stats_valid = true;
                }
                // `hist_constrained_gain` is owned by `update_histogram` below:
                // seeding it from the clipped fraction here was a second,
                // un-smoothed update of the same AE state every frame.
                ctrl.rotate_stats();
                let ps = ctrl.process_stats();
                let p_cm = ps.channel_means;
                let p_ts = [ps.tone_stats[0], ps.tone_stats[1], ps.tone_stats[2]];
                let p_hist = ps.histogram;
                let p_hist_ok = ps.histogram_valid;
                if p_cm[0] > 0.0 || p_cm[1] > 0.0 || p_cm[2] > 0.0 {
                    ctrl.update_channel_stats(&p_cm);
                }
                if p_ts[0] > 0.0 {
                    ctrl.update_tone_stats(&p_ts);
                }
                if p_hist_ok {
                    let n = p_hist.len().min(16);
                    ctrl.update_histogram(&p_hist[..n]);
                }
            }
        }

        let t_finish_end = Instant::now();
        debug!(
            "pipeline timer finish measured={} elapsed={:?} total={:?}",
            measure_stats,
            t_finish_end - t_finish_start,
            t_finish_end - t_prep_start
        );
        StagedFinish {
            calibration_stats: calib_vals,
            total_duration_ns: (t_finish_end - t_prep_start).as_nanos() as u64,
            readback_ns: (t_finish_end - t_finish_start).as_nanos() as u64,
        }
    }

    /// Prepare, run and finish in one call.
    ///
    /// The frame is returned only after the 3A readback, preserving the old
    /// `process()` contract. Camera loops that need lower latency should call
    /// [`Self::prepare`], [`Self::run_prepared`] and [`Self::finish`] directly.
    #[cfg(feature = "mnn")]
    pub fn process_staged(
        &self,
        p: &ProcessParams,
    ) -> crate::error::IspResult<(IspFrame, PendingStats<'_>)> {
        let prepared = self.prepare(p)?;
        self.run_prepared(prepared, p)
    }

    pub(super) fn process(&self, p: &ProcessParams) -> crate::error::IspResult<IspFrame> {
        #[cfg(feature = "mnn")]
        {
            let (mut frame, pending) = self.process_staged(p)?;
            let finished = self.finish(pending);
            if let Some(aux) = frame.aux.as_mut() {
                aux.calibration_stats = finished.calibration_stats;
                if let Some(timing) = aux.timing.as_mut() {
                    timing.readback_ns = finished.readback_ns;
                }
            }
            frame.total_duration_ns = finished.total_duration_ns;
            return Ok(frame);
        }

        #[cfg(not(feature = "mnn"))]
        {
            let mut frame = IspFrame::new(p.target_width, p.height, FrameFormat::Rgba8888);
            frame.data = FrameBytes::from(vec![128u8; (p.target_width * p.height * 4) as usize]);
            Ok(frame)
        }
    }
}
