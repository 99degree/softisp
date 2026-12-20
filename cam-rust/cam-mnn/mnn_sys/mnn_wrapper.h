/**
 * C wrapper around MNN C++ API for use with Rust FFI.
 *
 * Exposes a minimal set of functions needed for ISP pipeline inference:
 *   - Load model from buffer
 *   - Create session with configurable backend
 *   - Resize session for input dimensions
 *   - Run inference
 *   - Get/set tensor data
 *
 * Compile with Android NDK:
 *   ${CROSS_COMPILE}clang++ -std=c++17 -c mnn_wrapper.cpp \
 *     -I${MNN_INCLUDE} -o mnn_wrapper.o
 *   Then link with -lMNN at build time.
 */

#ifndef MNN_WRAPPER_H
#define MNN_WRAPPER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Forward types matching MNNForwardType.h
 */
typedef enum {
    MNN_BACKEND_CPU = 0,
    MNN_BACKEND_OPENCL = 3,
    MNN_BACKEND_OPENGL = 6,
    MNN_BACKEND_VULKAN = 7,
    MNN_BACKEND_METAL = 9,
    MNN_BACKEND_NN = 11,
} MnnBackendType;

/**
 * Session info codes matching MNN::Interpreter::SessionInfoCode.
 */
typedef enum {
    MNN_MODEL_INFO_MEMORY = 0,
    MNN_MODEL_INFO_FLOPS = 1,
    MNN_MODEL_INFO_BACKENDS = 2,
    MNN_MODEL_INFO_RESIZE_STATUS = 3,
    MNN_MODEL_INFO_THREAD_NUMBER = 4,
} MnnModelInfo;

/**
 * MNN data types (matching MNN::Tensor::getType().code)
 */
#define MNN_DATA_TYPE_FLOAT  1
#define MNN_DATA_TYPE_INT32 3
#define MNN_DATA_TYPE_UINT8 5
#define MNN_DATA_TYPE_INT16 6
#define MNN_DATA_TYPE_INT64 8

/**
 * Opaque handles for MNN objects.
 */
typedef void* MnnInterpreter;
typedef void* MnnSession;
typedef void* MnnTensor;

/**
 * Create an Interpreter from a model file (.mnn format).
 * @param path    Path to the .mnn model file.
 * @return Opaque handle, or NULL on failure.
 */
MnnInterpreter mnn_interpreter_create_from_file(const char* path);

/**
 * Create an Interpreter from a model buffer.
 * @param buffer  Pointer to the serialized MNN model data.
 * @param size    Size of the buffer in bytes.
 * @return Opaque handle, or NULL on failure.
 */
MnnInterpreter mnn_interpreter_create_from_buffer(const void* buffer, size_t size);

#define MNN_MODEL_INPUT_NAME_LEN 128
#define MNN_MODEL_INPUT_MAX_DIMS 8

/**
 * Declared graph input, read from the MNN flatbuffer without creating a session.
 *
 * `type_code` uses MNN's halide convention: 0=int, 1=uint, 2=float.
 */
typedef struct {
    uint8_t name[MNN_MODEL_INPUT_NAME_LEN];
    int32_t ndim;
    int32_t dims[MNN_MODEL_INPUT_MAX_DIMS];
    int32_t type_code;
    int32_t type_bits;
} MnnModelInputInfo;

/**
 * Read all `OpType_Input` declarations from a serialized MNN model.
 *
 * This avoids a throwaway session just to inspect the first input tensor. On a
 * full-resolution fp32 Vulkan graph that probe allocates the entire pipeline
 * once before the real session pool is built.
 *
 * @return Input count on success, -1 when the buffer is not a valid MNN model.
 */
int mnn_model_inputs_from_buffer(const void* buffer, size_t size,
                                 MnnModelInputInfo* out, int max_inputs);

/**
 * Destroy an Interpreter.
 */
void mnn_interpreter_destroy(MnnInterpreter interpreter);

/**
 * Create a Session from an Interpreter.
 * @param interpreter   Opaque handle from mnn_interpreter_create_from_buffer.
 * @param backend       Desired backend (MNN_BACKEND_*).
 * @param num_threads   Number of CPU threads (used for CPU backend).
 * @param precision     0 = Precision_Normal (fp16 tensor storage when the GPU
 *                      supports it, half the memory), 1 = Precision_High.
 * @return Opaque handle, or NULL on failure.
 */
MnnSession mnn_session_create(MnnInterpreter interpreter, MnnBackendType backend, int num_threads,
                              int precision);

/**
 * Release a Session.
 * @param session  Opaque handle from mnn_session_create.
 */
void mnn_session_release(MnnInterpreter interpreter, MnnSession session);

/**
 * Resize the session after setting input tensor dimensions.
 * Must be called before running, and after any shape changes.
 */
int mnn_session_resize(MnnInterpreter interpreter, MnnSession session);

/**
 * Run the session (forward inference).
 * @return 0 on success, non-zero on failure.
 */
int mnn_session_run(MnnInterpreter interpreter, MnnSession session);

/**
 * Get an input tensor by name (deprecated - use V2).
 * @param session  Session handle.
 * @param name     Tensor name (can be NULL for first input).
 * @return Opaque tensor handle, or NULL.
 */

/**
 * Get an output tensor by name (deprecated - use V2).
 * @param session  Session handle.
 * @param name     Tensor name (can be NULL for first output).
 * @return Opaque tensor handle, or NULL.
 */

/**
 * Get an input tensor by name.
 * @param interpreter Interpreter handle.
 * @param session  Session handle.
 * @param name     Tensor name (can be NULL for first input).
 * @return Opaque tensor handle, or NULL.
 */
MnnTensor mnn_session_get_input_v2(MnnInterpreter interpreter, MnnSession session, const char* name);

/**
 * Get an output tensor by name.
 * @param interpreter Interpreter handle.
 * @param session  Session handle.
 * @param name     Tensor name (can be NULL for first output).
 * @return Opaque tensor handle, or NULL.
 */
MnnTensor mnn_session_get_output_v2(MnnInterpreter interpreter, MnnSession session, const char* name);

/**
 * Number of tensors the session exposes as outputs.
 *
 * "Registered as a graph output in the ONNX" and "reachable through
 * `getSessionOutput`" are not the same thing: the converter keeps the op but can
 * drop the output registration, and then `getSessionOutput(name)` returns null
 * with no diagnostic. This lets a caller say which it is.
 */
int mnn_session_output_count(MnnInterpreter interpreter, MnnSession session);

/**
 * Name of the `index`-th session output, or nullptr when out of range.
 *
 * The returned pointer is owned by MNN; copy it before the session is freed.
 */
const char* mnn_session_output_name(MnnInterpreter interpreter, MnnSession session, int index);

/**
 * Copy one session output into `out`, returning the byte count (0 on failure).
 *
 * Required for any tensor that lives on the GPU: `host<float>()` is null for a
 * Vulkan-backed tensor, so reading the raw host pointer yields nothing.
 */
int mnn_session_read_output(MnnInterpreter interpreter, MnnSession session, const char* name,
                           void* out, int max_bytes);

/**
 * Get the shape of a tensor.
 * @param tensor   Tensor handle.
 * @param dims     Output buffer for dimensions (at least 4 ints).
 * @return Number of dimensions written.
 */
int mnn_tensor_get_shape(MnnTensor tensor, int* dims, int max_dims);

/**
 * Get the element type of a tensor (4=float32, 5=int32, etc.).
 */
int mnn_tensor_get_type(MnnTensor tensor);

/**
 * Get the element bit width of a tensor (8, 16, 32, 64), 0 on error.
 */
int mnn_tensor_get_bits(MnnTensor tensor);

/**
 * Report the tensor's raw device binding. `out_ptr` receives the device
 * pointer (an AHardwareBuffer* when memory type is 14) and `out_memory_type`
 * receives MNN's memory type flags.
 */
int mnn_tensor_get_device_binding(MnnTensor tensor, void** out_ptr, int* out_memory_type);

/**
 * Get a mutable pointer to the tensor's host data.
 * For CPU tensors, this returns a pointer to the data buffer.
 * @param tensor  Tensor handle.
 * @return Pointer to data, or NULL if not host-readable.
 */
float* mnn_tensor_get_host_data(MnnTensor tensor);

/**
 * Set the shape of a tensor (requires interpreter for resizeTensor).
 * After setting shape, call mnn_session_resize to apply.
 * @param interpreter Interpreter handle.
 * @param session Session handle.
 * @param tensor  Tensor handle.
 * @param dims    Dimensions array.
 * @param ndim    Number of dimensions.
 * @return 0 on success.
 */
int mnn_tensor_set_shape(MnnInterpreter interpreter, MnnSession session, MnnTensor tensor, const int* dims, int ndim);

/**
 * Get raw host data pointer (void*) for any tensor element type.
 * The pointer is valid until the tensor is destroyed or resized.
 * Use mnn_tensor_get_type() to interpret the data correctly.
 * @param tensor Tensor handle.
 * @return Pointer to data, or NULL if not host-accessible.
 */
void* mnn_tensor_get_host_data_raw(MnnTensor tensor);

/**
 * Get the size in bytes of the tensor's data buffer.
 * @param tensor Tensor handle.
 * @return Size in bytes, or 0 on error.
 */
size_t mnn_tensor_get_data_size(MnnTensor tensor);

/**
 * Upload host bytes into a session tensor for the next inference.
 *
 * Writing through `mnn_tensor_get_host_data_raw` is only visible to backends
 * that execute in place; the Vulkan backend owns a separate device buffer, so
 * such writes never reach the GPU. This goes through `copyFromHostTensor`,
 * which performs the host→device transfer for whichever backend the session
 * uses.
 *
 * `type_code`/`type_bits` describe the *host* data (use 2/32 for f32, 0/32 for
 * int32); MNN converts to the tensor's own type.
 *
 * @return 0 on success, negative on error.
 */
int mnn_tensor_upload(
    MnnTensor tensor,
    const void* data,
    size_t bytes,
    int type_code,
    int type_bits,
    const int* shape,
    int ndim);

/**
 * Get the model buffer for saving in MNN format.
 * After loading an ONNX model via mnn_interpreter_create_from_buffer,
 * this returns the internal MNN format buffer.
 * @param interpreter  Interpreter handle.
 * @param out_size     Output parameter for buffer size.
 * @return Pointer to model buffer, or NULL on failure.
 *         The pointer is valid until interpreter is destroyed.
 */

/**
 * Save model buffer to file.
 * Convenience function to write the model buffer to disk.
 * @param interpreter  Interpreter handle.
 * @param path         File path to save.
 * @return 0 on success, non-zero on failure.
 */

/**
 * Run inference with proper host-tensor management.
 * Creates host tensors with copyFromHostTensor / copyToHostTensor.
 * @param interpreter Interpreter handle.
 * @param session Session handle.
 * @param in_data Float32 input data.
 * @param in_shape Input shape array.
 * @param in_ndim Number of dimensions.
 * @param out_data Output buffer (float32).
 * @param max_out Max number of output elements.
 * @return Number of output elements written, or -1 on error.
 */
int mnn_run_host_tensors(MnnInterpreter interpreter, MnnSession session,
                          const float* in_data, const int* in_shape, int in_ndim,
                          float* out_data, int max_out);

/**
 * Run inference with FP16 output support.
 * For models with Cast(FLOAT→FLOAT16) at the end, reads raw float16 output.
 * Output buffer must hold at least max_out * 2 bytes (uint16_t per element).
 * @return Number of output elements written, or -1 on error.
 */

/**
 * Set a named input tensor from float32 host data.
 * For multi-input models (HEAVY profile) where extra inputs
 * (fcs_gain, ldci_strength, ee_gain) must be set before inference.
 * @param name  Input tensor name (e.g. "FcsBlock/fcs_gain_scaled").
 * @param data  Float32 data to copy into the tensor.
 * @param shape Shape of the data.
 * @param ndim  Number of dimensions.
 * @return 0 on success, -1 null args, -2 tensor not found, -3 alloc fail.
 */
int mnn_set_input_float(MnnInterpreter interpreter, MnnSession session,
                         const char* name, const float* data,
                         const int* shape, int ndim);

/**
 * Zero-copy inference: wrap existing buffer directly as host tensor.
 * If buffer type matches model input type, no alloc/copy for input.
 * @param interpreter Interpreter handle.
 * @param session Session handle.
 * @param buffer      Pointer to existing frame buffer.
 * @param buffer_type_code Halide type code: 0=INT, 1=UINT, 2=FLOAT.
 * @param buffer_type_bits Bit width: 8, 16, 32.
 * @param in_shape    Input shape array.
 * @param in_ndim     Number of dimensions.
 * @param out_data    Output buffer (float32).
 * @param max_out     Max number of output elements.
 * @return Number of output elements written, or -1 on error.
 */
int mnn_run_with_buffer(MnnInterpreter interpreter, MnnSession session,
                          const void* buffer, int buffer_type_code, int buffer_type_bits,
                          const int* in_shape, int in_ndim,
                          float* out_data, int max_out);

// ── Zero-copy inference ────────────────────────────────────────────────
extern "C" int mnn_run_zero_copy(
    MnnInterpreter interpreter,
    MnnSession session,
    const void* buffer,
    const int* in_shape,
    int in_ndim,
    float* out_data,
    int max_out
);

// ── True zero-copy inference ──────────────────────────────────────────────────

/**
 * Import an Android `AHardwareBuffer` as Vulkan device memory so MNN's Vulkan
 * backend can read/write it directly instead of allocating its own device
 * buffers and doing host<->GPU copies.
 *
 * This wrapper only records the caller's AHardwareBuffer on the tensor with
 * `Tensor::setDevicePtr(..., MNN_MEMORY_AHARDWAREBUFFER)`. The modified MNN
 * Vulkan fork imports it later in `onAcquire` during session resize. The fd
 * obtained here is diagnostic only and is closed immediately.
 *
 * The buffer must be allocated and bound before the first resize. MNN fits its
 * device buffer to the tensor, so a buffer adopted after allocation cannot be
 * converted to an AHB in place. The caller owns and keeps the AHB mapped; MNN
 * does not acquire or release it.
 *
 * @param interpreter   MNN interpreter handle.
 * @param session       MNN session handle (Vulkan backend).
 * @param ahb           AHardwareBuffer* to import.
 * @param tensor_name   Name of the session tensor to bind (e.g. input or output).
 * @param read_only     true for input tensors (MNN only reads), false for output.
 * @return 0 on success, negative on failure.
 */
int mnn_import_ahb_as_device_memory(
    MnnInterpreter interpreter,
    MnnSession session,
    void* ahb,
    const char* tensor_name,
    int read_only);

/**
 * Rebind an already-resized tensor to a different AHardwareBuffer (or clear
 * the binding when `ahb` is NULL) and re-acquire only that tensor's backend
 * memory. This avoids a session-wide `tryResizeSession`, which reallocates the
 * whole pipeline and has failed with OUT_OF_MEMORY on camera AHB swaps.
 *
 * `storage_type`: 0 = DYNAMIC_SEPERATE (session inputs), 1 = DYNAMIC (session
 * outputs), 2 = STATIC.
 */
int mnn_rebind_ahb_device_memory(
    MnnInterpreter interpreter,
    MnnSession session,
    void* ahb,
    const char* tensor_name,
    int storage_type);

/**
 * Report the AHardwareBuffer currently backing a named session tensor.
 * `*out_ahb` is null when MNN has dropped or replaced the AHB binding.
 */
int mnn_tensor_ahb_binding(
    MnnInterpreter interpreter,
    MnnSession session,
    const char* tensor_name,
    void** out_ahb);

/**
 * Report the byte capacity of an AHardwareBuffer as MNN's Vulkan importer sees
 * it. BLOB buffers encode capacity in width; pixel formats use their real
 * bytes-per-pixel. Returns 0 on success and -1 when `ahb` is not usable.
 */
int mnn_ahb_capacity_bytes(void* ahb, uint64_t* out_bytes);

/**
 * Release a previously imported AHardwareBuffer device memory binding.
 * Call when the AHardwareBuffer is no longer needed by MNN.
 */
int mnn_release_ahb_device_memory(
    MnnInterpreter interpreter,
    MnnSession session,
    const char* tensor_name);

/**
 * Run inference with an AHB-backed output tensor and return WITHOUT
 * `copyToHostTensor`. The output tensor must already be bound to an
 * `AHardwareBuffer` via `mnn_import_ahb_as_device_memory`; the Vulkan backend
 * writes straight into that buffer's device memory, so the caller reads the
 * result from its own CPU mapping after this call.
 *
 * `Tensor::wait(MAP_TENSOR_READ, true)` waits MNN's internal Vulkan fence; it is
 * not an AHB acquire/release fence. `output_ahb` is the same AHardwareBuffer bound in
 * prepare; it is verified as a real AHB and checked for enough capacity before
 * the session runs. A shape change that would make MNN re-acquire the output
 * returns -10 so the caller can use the host-copy fallback instead.
 *
 * @return output element count on success, negative on failure.
 */
int mnn_run_ahb_output(
    MnnInterpreter interpreter,
    MnnSession session,
    const char* input_name,
    const char* output_name,
    const void* buffer,
    int buffer_type_code,
    int buffer_type_bits,
    const int* in_shape,
    int in_ndim,
    int max_out,
    void* output_ahb);

// ── Get model input type ──────────────────────────────────────────────────
extern "C" int mnn_get_model_input_type(MnnInterpreter interpreter, MnnSession session,
    int* out_code, int* out_bits);

// ── Benchmark with GPU synchronization ─────────────────────────────────

/**
 * Query the actual forward type a session is using (post-fallback).
 * Returns MNNForwardType: 0=CPU, 7=Vulkan, etc.
 */
int mnn_get_actual_backend(
    MnnInterpreter interpreter,
    MnnSession session
);

/**
 * Benchmark a session with proper GPU synchronization.
 * Uses map/unmap on input+output tensors to force GPU→CPU sync,
 * giving accurate end-to-end latency (not async-fire-and-forget).
 *
 * @param interpreter  Handle.
 * @param session      Handle.
 * @param warmup       Number of warm-up iterations (not timed).
 * @param loops        Number of timed iterations.
 * @param precision    BackendConfig::PrecisionMode (0=high, 1=normal, 2=low).
 * @param out_costs_ms Output buffer for per-iteration costs in milliseconds.
 *                     Must hold at least `loops` floats.
 * @param max_costs    Capacity of out_costs_ms.
 * @return Actual number of cost values written, or -1 on error.
 */
int mnn_benchmark_sync(
    MnnInterpreter interpreter,
    MnnSession session,
    int warmup,
    int loops,
    int precision,
    float* out_costs_ms,
    int max_costs
);

/**
 * Force MNN Vulkan backend registration.
 * Calls MNNVulkanFuseRegister and manually registers the Vulkan runtime creator.
 * Returns 1 on success, 0 on failure.
 */
int ensure_mnn_vulkan_registered(void);

/**
 * Human-readable reason for the most recent `mnn_run_with_output` failure.
 *
 * The Rust side only learns a negative return code, which cannot distinguish
 * a shape mismatch from a backend compute error. This returns a message set on
 * every failure path (cleared at the start of each run), or "" on success.
 * The pointer stays valid until the next run on any session.
 */
const char* mnn_last_error(void);

#ifdef __cplusplus
}
#endif

#endif /* MNN_WRAPPER_H */
