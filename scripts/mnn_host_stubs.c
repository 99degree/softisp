/* Host stand-ins for bionic-only APIs that MNN's Vulkan buffer backend
 * calls unconditionally. On the device they resolve to liblog / libc; a
 * Linux CI host has neither, and linking libMNN_Vulkan.so into the test
 * binaries fails with undefined references to them.
 *
 * Call sites at the MNN pin (91de780ed):
 *   - VulkanFuse.cpp:64/65/81/91 — ispSetVlog / ispVlog call
 *     __system_property_set/get and __android_log_print directly.
 *   - MNN_PRINT / MNN_ERROR expand to __android_log_print under
 *     MNN_USE_LOGCAT, which the build defines for the vulkan target
 *     (VulkanDevice.cpp:89 and friends).
 *
 * Host semantics: an empty property value makes ispVlog() return false
 * (`propVal[0] != '\0' && strcmp(propVal, "0") != 0`), so ISP tracing
 * stays off unless explicitly enabled via ISP_DEBUG_VLOG or
 * ispSetVlog() — and even then its stderr twin fprintf's already.
 * Log calls are dropped; there is no logcat to write to.
 *
 * Linked into the MNN shared libraries through
 * CMAKE_SHARED_LINKER_FLAGS in .github/workflows/ci.yml.
 */

int __android_log_print(int prio, const char* tag, const char* fmt, ...) {
    (void)prio;
    (void)tag;
    (void)fmt;
    return 0;
}

int __system_property_get(const char* name, char* value) {
    (void)name;
    if (value) {
        value[0] = '\0';
    }
    return 0;
}

int __system_property_set(const char* name, const char* value) {
    (void)name;
    (void)value;
    return 0;
}
