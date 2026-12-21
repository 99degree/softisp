//! MNN session construction. Split out of `mnnengine/mod.rs`.

use super::*;

impl MnnEngine {
    pub(super) fn build_session(
        &mut self,
        head: Box<dyn IspBlock>,
        aux: Vec<Box<dyn IspBlock>>,
        _warp: Option<Box<dyn IspBlock>>,
        opset: i64,
    ) -> cam_isp::error::IspResult<()> {
        info!("MNN build backend={}", self.backend.id());

        // Derive the decode contract from the assembled chain shape (head then
        // aux, mirroring this engine's composition order).
        self.mode = {
            let mut chain: Vec<&dyn IspBlock> = Vec::with_capacity(1 + aux.len());
            chain.push(head.as_ref());
            for a in &aux {
                chain.push(a.as_ref());
            }
            cam_isp::contracts::derive_pipeline_mode(&chain)
        };

        {
            use crate::converter::{convert_onnx_buffer, MnnConvertOptions};
            use std::path::Path;

            let mut fp32_required = false;
            #[allow(clippy::type_complexity)]
            let mnn_result: (Vec<u8>, Option<Vec<(String, Vec<u8>)>>) = match &self.model_path {
                Some(p) => {
                    info!(
                        "build [tid={:?}]: reading pre-converted .mnn from {}",
                        std::thread::current().id(),
                        p
                    );
                    // The pre-converted file may declare several inputs (frame +
                    // runtime-fed weights); record the frame tensor name so the
                    // engine never relies on getSessionInput(nullptr) ordering.
                    self.frame_input_name = head.graph_input_name().map(str::to_string);
                    self.frame_input_c = self
                        .frame_input_name
                        .as_deref()
                        .and_then(|n| CString::new(n).ok());
                    let bytes = std::fs::read(p).map_err(|e| {
                        error!("Failed to read MNN model: {}", p);
                        cam_isp::error::IspError::Io(format!("read {}: {}", p, e))
                    })?;
                    (bytes, None)
                }
                None => {
                    // Build ONNX graph: head + aux as pipeline, stats as aux_blocks
                    // But we don't know which aux are stats — pass all as pipeline for now
                    // The head block's graph input name is the model's frame input
                    // tensor; multi-input models (runtime-fed weights) need it
                    // looked up by name, never via getSessionInput(nullptr).
                    self.frame_input_name = head.graph_input_name().map(str::to_string);
                    self.frame_input_c = self
                        .frame_input_name
                        .as_deref()
                        .and_then(|n| CString::new(n).ok());
                    let mut all: Vec<Box<dyn IspBlock>> = vec![head];
                    all.extend(aux);
                    let refs: Vec<&dyn IspBlock> = all.iter().map(|b| b.as_ref()).collect();
                    info!(
                        "build [tid={:?}]: composing ONNX from {} blocks",
                        std::thread::current().id(),
                        refs.len()
                    );
                    let onnx =
                        cam_isp::pipeline::GraphComposer::compose_from_vec(&refs, &[], opset)?;
                    info!(
                        "ONNX [tid={:?}]: {} bytes for MNN conversion",
                        std::thread::current().id(),
                        onnx.len()
                    );

                    // ── Precision is a correctness constraint, not a knob ──
                    //
                    // Every `isp.*` shader declares `float[]` storage buffers,
                    // but `VulkanBackend::getTensorSize` allocates two bytes per
                    // element when `mUseFP16`. A fused op therefore reads halves
                    // as floats: the same fused CCM gives mean 0.8007 at fp32 and
                    // 0.0000 at fp16, with nothing else changed.
                    //
                    // So a chain that contains a fused op cannot use fp16
                    // storage. Detect that here rather than making every caller
                    // know — and say so, because it halves the memory headroom.
                    //
                    // The test is `custom_op_types()`, not `opset_mode()`.
                    // `opset_mode()` defaults to `Custom` for every block that
                    // does not override it — Identity, Blc, Unary and the rest —
                    // so asking it made *every* chain look fused. That silently
                    // forced fp32 for the app's ordinary primitive pipeline, and
                    // four fp32 sessions at 2592x1940 do not fit: the process
                    // grew a 5 s gap allocating sessions and then died mid-frame.
                    //
                    // `custom_op_types()` is the precise signal: exactly the five
                    // blocks that can emit an `isp.*` Extra op declare it.
                    let has_fused = chain_has_fused_op(&all);
                    if has_fused {
                        if self.fp16_storage {
                            warn!(
                                "chain contains fused isp.* ops — forcing fp32 tensor storage \
                                 (their shaders declare float buffers; fp16 would hand them halves)"
                            );
                            self.fp16_storage = false;
                        }
                        fp32_required = true;
                    }

                    // Record whether the chain has fused display ops for output decoding.
                    self.has_fused_display = crate::engine::chain_has_fused_op_for_display(&all);

                    // Collect default values for extra inputs from every block
                    // before we discard the block list.  These replace the
                    // former baked Const initializers: the engine writes them
                    // into MNN Input tensors at inference time.
                    let mut block_defaults: Vec<(String, Vec<u8>)> = Vec::new();
                    for b in &all {
                        block_defaults.extend(b.extra_input_defaults());
                    }

                    // ── fp16 cannot hold every graph input ──
                    //
                    // The primitive PackedRgb pack Conv carries `255×2^16`
                    // weights (`DisplayBlock/pack_pair_w` = 16711680) and the
                    // legacy per-pixel pack `2^16` (65536) — both above the
                    // fp16 maximum of 65504. `VulkanBackend::getTensorSize`
                    // stores every float tensor at two bytes per element when
                    // `mUseFP16`, so those weights and the conv's ~1.6e7
                    // output become `+Inf`, and `Cast(INT32)` maps Inf to 0:
                    // the frame comes out black on every driver. The
                    // upstream convs are unaffected because their weights are
                    // O(1), which is why only DisplayBlock dies.
                    //
                    // This is the same correctness constraint as the fused-op
                    // rule above, not a quality knob: fp16 is only sound while
                    // every float graph input stays inside that range.
                    // Non-float inputs (shapes, sizes, axes) are skipped — an
                    // INT32 payload decoded as f32 is meaningless.
                    const FP16_MAX: f32 = 65504.0;
                    let non_float: std::collections::HashSet<String> = all
                        .iter()
                        .flat_map(|b| b.extra_inputs())
                        .filter(|(_, elem, _)| *elem != 1)
                        .map(|(name, _, _)| name)
                        .collect();
                    let wide_float = block_defaults.iter().any(|(name, bytes)| {
                        if non_float.contains(name) {
                            return false;
                        }
                        bytes
                            .as_chunks::<4>()
                            .0
                            .iter()
                            .any(|b| f32::from_le_bytes(*b).abs() > FP16_MAX)
                    });
                    if wide_float {
                        if self.fp16_storage {
                            warn!(
                                "graph input exceeds the fp16 range (|v| > {FP16_MAX}) — forcing \
                                 fp32 tensor storage (fp16 would round it to +Inf and the pack \
                                 Conv's Cast would emit 0)"
                            );
                            self.fp16_storage = false;
                        }
                        fp32_required = true;
                    }

                    // Save ONNX for inspection (debug only)
                    if cfg!(debug_assertions) {
                        let _ = std::fs::write(".mnn_last_pipeline.onnx", &onnx);
                    }

                    let opts = MnnConvertOptions {
                        preserve_input_type: self.preserve_input_type,
                        allow_custom_op: true,
                        ..Default::default()
                    };
                    info!(
                        "preserve_input_type: {}, optimize_level: {}",
                        self.preserve_input_type, opts.optimize_level
                    );

                    // In-process buffer conversion — zero disk writes
                    info!(
                        "MNN convert: starting ONNX->MNN ({} bytes ONNX)",
                        onnx.len()
                    );
                    let bytes = convert_onnx_buffer(&onnx).map_err(|e| {
                        cam_isp::error::IspError::Conversion(format!("convert: {}", e))
                    })?;
                    info!("MNN convert: produced {} bytes", bytes.len());
                    (bytes, Some(block_defaults))
                }
            };

            let requested_pool_size = self.pool_size.max(1);
            let pool_size = if fp32_required {
                1
            } else {
                requested_pool_size
            };
            if pool_size != requested_pool_size {
                info!(
                    "fp32 chain — capping MNN session pool from {} to 1 (fp32 doubles \
                     per-session memory)",
                    requested_pool_size
                );
            }

            if mnn_result.0.is_empty() {
                error!("MNN model bytes are empty");
                return Err(cam_isp::error::IspError::Mnn(
                    "MNN model bytes empty".into(),
                ));
            }
            info!(
                "MNN load: creating interpreter from {} bytes",
                mnn_result.0.len()
            );
            let interp = MnnInterpreterSafe::from_buffer(&mnn_result.0).ok_or_else(|| {
                error!(
                    "Failed to load MNN model from buffer ({} bytes)",
                    mnn_result.0.len()
                );
                cam_isp::error::IspError::Mnn(format!("load fail ({} bytes)", mnn_result.0.len()))
            })?;
            info!("MNN load: interpreter ready");

            // Read declared inputs from the MNN flatbuffer (no Vulkan session).
            let mnn_inputs =
                crate::sys::MnnInterpreterSafe::model_inputs_from_buffer_bytes(&mnn_result.0)
                    .map_err(|e| {
                        cam_isp::error::IspError::Mnn(format!("read model inputs: {}", e))
                    })?;

            let preferred_frame = self.frame_input_name.clone();
            let frame_info = if let Some(ref name) = preferred_frame {
                mnn_inputs
                    .iter()
                    .find(|i| {
                        let s = std::ffi::CStr::from_bytes_until_nul(&i.name)
                            .unwrap_or_default()
                            .to_string_lossy();
                        s == name.as_str()
                    })
                    .or_else(|| mnn_inputs.first())
            } else {
                mnn_inputs.first()
            };
            let (input_code, input_bits, input_ndim, input_dims) = match frame_info {
                Some(info) => {
                    let ndim = info.ndim.max(0) as usize;
                    let mut dims4 = [0i32; 4];
                    let copy_len = ndim.min(4);
                    dims4[..copy_len].copy_from_slice(&info.dims[..copy_len]);
                    (info.type_code, info.type_bits, ndim, dims4)
                }
                None => (0, 0, 0, [0; 4]),
            };
            // Record the type whenever the tensor existed. `input_ndim` is the
            // real "we found a tensor" signal (INT32 is halide code 0).
            self.model_input_type = if input_ndim > 0 {
                Some((input_code, input_bits))
            } else {
                None
            };
            let is_float = input_code == 2; // halide_type_float
            let expected_elems: i64 = input_dims[..input_ndim].iter().map(|&d| d as i64).product();
            self.expected_input_elements = if expected_elems > 0 {
                Some(expected_elems as u32)
            } else {
                None
            };
            let split = input_ndim == 4 && input_dims[1] == 2;
            let mode = if split {
                if is_float {
                    InputMode::SplitFloat
                } else if input_bits == 16 {
                    InputMode::SplitInt16
                } else {
                    InputMode::SplitInt32
                }
            } else if is_float {
                InputMode::RawFloat
            } else {
                InputMode::RawInt
            };
            self.input_mode = Some(mode);
            info!(
                "MNN model input type: code={}, bits={} mode={:?} ndim={} dims={:?} expected_elems={}",
                input_code, input_bits, mode, input_ndim, input_dims, expected_elems
            );

            let extra_names: Vec<String> = mnn_inputs
                .iter()
                .filter_map(|i| {
                    let s = std::ffi::CStr::from_bytes_until_nul(&i.name)
                        .ok()?
                        .to_string_lossy()
                        .into_owned();
                    if Some(s.as_str()) != preferred_frame.as_deref() {
                        Some(s)
                    } else {
                        None
                    }
                })
                .collect();
            info!(
                "MNN model inputs: {} total (1 frame + {} extras)",
                1 + extra_names.len(),
                extra_names.len()
            );
            debug!("MNN model input names: {}", extra_names.join(", "));
            info!(
                "MNN creating session pool: requested={}, used={}, fp16={}, backend={:?}",
                requested_pool_size, pool_size, self.fp16_storage, self.backend
            );

            let pool = SessionPool::new(
                interp,
                self.backend.to_sys(),
                pool_size,
                4,
                self.fp16_storage,
                extra_names,
            )?;
            self.pool_size = pool.len();
            info!(
                "MNN engine loaded ({} bytes, backend={:?}, {} sessions, {} extra inputs)",
                mnn_result.0.len(),
                self.backend,
                self.pool_size,
                pool.tensor_count()
            );
            self.pool = Some(pool);
            self.missing_inputs_reported.lock().unwrap().clear();
            // A rebuild swaps the pool: the recorded buckets describe sessions
            // that no longer exist.
            self.lsc_buckets.lock().unwrap().clear();
            // Cache block-provided default values for extra inputs (formerly
            // baked as Const initializers).  These are written before each
            // inference; isp_params per-frame values take precedence.
            if let Some(defaults) = mnn_result.1 {
                let mut cache = self.default_inputs.lock().unwrap();
                *cache = defaults;
            }
        }

        self.initialized = true;
        Ok(())
    }
}
