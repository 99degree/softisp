#!/usr/bin/env python3
"""Unit-style smoke test for the generated Vulkan passthrough loader.

Builds a fake Vulkan backend + generated loader with the Android NDK clang++
and verifies device commands are resolved via vkGetDeviceProcAddr (not
instance GIPA). Runs on-device in Termux/Android.
"""
from __future__ import annotations

import os
import pathlib
import subprocess
import tempfile
import textwrap

ROOT = pathlib.Path(__file__).resolve().parents[1]
NDK = pathlib.Path(os.environ.get("ANDROID_NDK_ROOT", pathlib.Path.home() / "android-sdk/ndk/29.0.14206865"))
CXX = NDK / "toolchains/llvm/prebuilt/linux-x86_64/bin/aarch64-linux-android24-clang++"


def run(cmd: list[str], **kw) -> subprocess.CompletedProcess[str]:
    p = subprocess.run(cmd, text=True, capture_output=True, **kw)
    if p.returncode != 0:
        raise SystemExit(f"command failed ({p.returncode}): {' '.join(cmd)}\n{p.stdout}\n{p.stderr}")
    return p


def write(path: pathlib.Path, content: str) -> None:
    path.write_text(content)


def main() -> None:
    if not CXX.exists():
        raise SystemExit(f"NDK clang++ not found: {CXX}")
    # Ensure loader is generated.
    run(["python3", str(ROOT / "scripts/gen_vulkan_loader.py")], cwd=ROOT)

    with tempfile.TemporaryDirectory(prefix="softisp-vk-test-", dir=os.environ.get("TMPDIR", "/data/data/com.termux/files/usr/tmp")) as td:
        tmp = pathlib.Path(td)
        write(tmp / "fake_vulkan.cpp", textwrap.dedent(r'''
            #include <vulkan/vulkan.h>
            #include <cstring>
            static VkInstance g_fake_instance = reinterpret_cast<VkInstance>(0x1111);
            static VkDevice g_fake_device = reinterpret_cast<VkDevice>(0x2222);
            static VkFence g_fake_fence = reinterpret_cast<VkFence>(0x3333);
            static int g_fence_via_device = 0;
            static int g_fence_via_instance = 0;
            static VKAPI_ATTR VkResult VKAPI_CALL fakeCreateInstance(const VkInstanceCreateInfo*, const VkAllocationCallbacks*, VkInstance* instance) { if (instance) *instance = g_fake_instance; return VK_SUCCESS; }
            static VKAPI_ATTR void VKAPI_CALL fakeDestroyInstance(VkInstance, const VkAllocationCallbacks*) {}
            static VKAPI_ATTR VkResult VKAPI_CALL fakeEnumeratePhysicalDevices(VkInstance, uint32_t* count, VkPhysicalDevice* devs) { if (!devs) { *count = 1; return VK_SUCCESS; } devs[0] = reinterpret_cast<VkPhysicalDevice>(0x4444); *count = 1; return VK_SUCCESS; }
            static VKAPI_ATTR VkResult VKAPI_CALL fakeCreateDevice(VkPhysicalDevice, const VkDeviceCreateInfo*, const VkAllocationCallbacks*, VkDevice* device) { if (device) *device = g_fake_device; return VK_SUCCESS; }
            static VKAPI_ATTR void VKAPI_CALL fakeDestroyDevice(VkDevice, const VkAllocationCallbacks*) {}
            static VKAPI_ATTR VkResult VKAPI_CALL fakeCreateFenceFromDevice(VkDevice, const VkFenceCreateInfo*, const VkAllocationCallbacks*, VkFence* fence) { g_fence_via_device++; if (fence) *fence = g_fake_fence; return VK_SUCCESS; }
            static VKAPI_ATTR void VKAPI_CALL fakeDestroyFenceFromDevice(VkDevice, VkFence, const VkAllocationCallbacks*) {}
            static VKAPI_ATTR VkResult VKAPI_CALL fakeCreateFenceFromInstance(VkDevice, const VkFenceCreateInfo*, const VkAllocationCallbacks*, VkFence* fence) { g_fence_via_instance++; if (fence) *fence = g_fake_fence; return VK_SUCCESS; }
            static VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL fakeGetDeviceProcAddr(VkDevice, const char* name) {
                if (std::strcmp(name, "vkCreateFence") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeCreateFenceFromDevice);
                if (std::strcmp(name, "vkDestroyFence") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeDestroyFenceFromDevice);
                if (std::strcmp(name, "vkDestroyDevice") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeDestroyDevice);
                return nullptr;
            }
            static VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL fakeGetInstanceProcAddr(VkInstance, const char* name) {
                if (std::strcmp(name, "vkGetInstanceProcAddr") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeGetInstanceProcAddr);
                if (std::strcmp(name, "vkGetDeviceProcAddr") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeGetDeviceProcAddr);
                if (std::strcmp(name, "vkCreateInstance") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeCreateInstance);
                if (std::strcmp(name, "vkDestroyInstance") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeDestroyInstance);
                if (std::strcmp(name, "vkEnumeratePhysicalDevices") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeEnumeratePhysicalDevices);
                if (std::strcmp(name, "vkCreateDevice") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeCreateDevice);
                if (std::strcmp(name, "vkDestroyDevice") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeDestroyDevice);
                if (std::strcmp(name, "vkCreateFence") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeCreateFenceFromInstance);
                return nullptr;
            }
            extern "C" VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL vkGetInstanceProcAddr(VkInstance instance, const char* name) { return fakeGetInstanceProcAddr(instance, name); }
            extern "C" int softisp_test_fence_via_device() { return g_fence_via_device; }
            extern "C" int softisp_test_fence_via_instance() { return g_fence_via_instance; }
        '''))
        write(tmp / "fake_vulkan_gdpa_missing.cpp", textwrap.dedent(r'''
            #include <vulkan/vulkan.h>
            #include <cstring>
            static VkInstance g_fake_instance = reinterpret_cast<VkInstance>(0x1111);
            static VkDevice g_fake_device = reinterpret_cast<VkDevice>(0x2222);
            static VkFence g_fake_fence = reinterpret_cast<VkFence>(0x3333);
            static int g_fence_via_device = 0;
            static int g_fence_via_instance = 0;
            static VKAPI_ATTR VkResult VKAPI_CALL fakeCreateInstance(const VkInstanceCreateInfo*, const VkAllocationCallbacks*, VkInstance* instance) { if (instance) *instance = g_fake_instance; return VK_SUCCESS; }
            static VKAPI_ATTR void VKAPI_CALL fakeDestroyInstance(VkInstance, const VkAllocationCallbacks*) {}
            static VKAPI_ATTR VkResult VKAPI_CALL fakeEnumeratePhysicalDevices(VkInstance, uint32_t* count, VkPhysicalDevice* devs) { if (!devs) { *count = 1; return VK_SUCCESS; } devs[0] = reinterpret_cast<VkPhysicalDevice>(0x4444); *count = 1; return VK_SUCCESS; }
            static VKAPI_ATTR VkResult VKAPI_CALL fakeCreateDevice(VkPhysicalDevice, const VkDeviceCreateInfo*, const VkAllocationCallbacks*, VkDevice* device) { if (device) *device = g_fake_device; return VK_SUCCESS; }
            static VKAPI_ATTR void VKAPI_CALL fakeDestroyDevice(VkDevice, const VkAllocationCallbacks*) {}
            static VKAPI_ATTR VkResult VKAPI_CALL fakeCreateFence(VkDevice, const VkFenceCreateInfo*, const VkAllocationCallbacks*, VkFence* fence) { g_fence_via_instance++; if (fence) *fence = g_fake_fence; return VK_SUCCESS; }
            static VKAPI_ATTR void VKAPI_CALL fakeDestroyFence(VkDevice, VkFence, const VkAllocationCallbacks*) {}
            static VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL fakeGetDeviceProcAddr(VkDevice, const char* name) { if (std::strcmp(name, "vkDestroyDevice") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeDestroyDevice); return nullptr; }
            static VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL fakeGetInstanceProcAddr(VkInstance, const char* name) {
                if (std::strcmp(name, "vkGetInstanceProcAddr") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeGetInstanceProcAddr);
                if (std::strcmp(name, "vkGetDeviceProcAddr") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeGetDeviceProcAddr);
                if (std::strcmp(name, "vkCreateInstance") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeCreateInstance);
                if (std::strcmp(name, "vkDestroyInstance") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeDestroyInstance);
                if (std::strcmp(name, "vkEnumeratePhysicalDevices") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeEnumeratePhysicalDevices);
                if (std::strcmp(name, "vkCreateDevice") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeCreateDevice);
                if (std::strcmp(name, "vkDestroyDevice") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeDestroyDevice);
                if (std::strcmp(name, "vkCreateFence") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeCreateFence);
                if (std::strcmp(name, "vkDestroyFence") == 0) return reinterpret_cast<PFN_vkVoidFunction>(fakeDestroyFence);
                return nullptr;
            }
            extern "C" VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL vkGetInstanceProcAddr(VkInstance instance, const char* name) { return fakeGetInstanceProcAddr(instance, name); }
            extern "C" int softisp_test_fence_via_device() { return g_fence_via_device; }
            extern "C" int softisp_test_fence_via_instance() { return g_fence_via_instance; }
        '''))
        write(tmp / "test_loader.cpp", textwrap.dedent(r'''
            #include <vulkan/vulkan.h>
            #include <dlfcn.h>
            #include <cstdio>
            #include <cstdlib>
            #include <cstring>
            int main() {
                const char* loader = getenv("SOFTISP_TEST_LOADER");
                const char* backend = getenv("SOFTISP_TEST_BACKEND");
                const char* expect = getenv("SOFTISP_TEST_EXPECT");
                if (!loader || !backend) return 2;
                void* loader_handle = dlopen(loader, RTLD_NOW | RTLD_LOCAL);
                if (!loader_handle) { fprintf(stderr, "dlopen loader failed: %s\n", dlerror()); return 3; }
                auto gipa = reinterpret_cast<PFN_vkGetInstanceProcAddr>(dlsym(loader_handle, "vkGetInstanceProcAddr"));
                auto create_instance = reinterpret_cast<PFN_vkCreateInstance>(gipa(VK_NULL_HANDLE, "vkCreateInstance"));
                auto enum_phys = reinterpret_cast<PFN_vkEnumeratePhysicalDevices>(gipa(VK_NULL_HANDLE, "vkEnumeratePhysicalDevices"));
                auto create_device = reinterpret_cast<PFN_vkCreateDevice>(gipa(VK_NULL_HANDLE, "vkCreateDevice"));
                auto gdpa = reinterpret_cast<PFN_vkGetDeviceProcAddr>(gipa(VK_NULL_HANDLE, "vkGetDeviceProcAddr"));
                VkInstance instance = VK_NULL_HANDLE; VkInstanceCreateInfo ici{}; ici.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
                if (create_instance(&ici, nullptr, &instance) != VK_SUCCESS) return 6;
                uint32_t count = 0; enum_phys(instance, &count, nullptr); VkPhysicalDevice phys = VK_NULL_HANDLE; count = 1; enum_phys(instance, &count, &phys);
                VkDevice device = VK_NULL_HANDLE; VkDeviceCreateInfo dci{}; dci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
                if (create_device(phys, &dci, nullptr, &device) != VK_SUCCESS) return 8;
                auto create_fence = reinterpret_cast<PFN_vkCreateFence>(gdpa(device, "vkCreateFence"));
                auto destroy_fence = reinterpret_cast<PFN_vkDestroyFence>(gdpa(device, "vkDestroyFence"));
                VkFenceCreateInfo fci{}; fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO; VkFence fence = VK_NULL_HANDLE;
                if (create_fence(device, &fci, nullptr, &fence) != VK_SUCCESS) return 10;
                destroy_fence(device, fence, nullptr);
                void* backend_handle = dlopen(backend, RTLD_NOW | RTLD_LOCAL);
                auto via_device = reinterpret_cast<int(*)()>(dlsym(backend_handle, "softisp_test_fence_via_device"));
                auto via_instance = reinterpret_cast<int(*)()>(dlsym(backend_handle, "softisp_test_fence_via_instance"));
                int d = via_device(); int i = via_instance();
                fprintf(stderr, "counters device=%d instance=%d\n", d, i);
                if (expect && strcmp(expect, "instance") == 0) return (i >= 1) ? 0 : 14;
                return (d == 1 && i == 0) ? 0 : 13;
            }
        '''))

        def cxx(*args: str) -> None:
            run([str(CXX), *args])

        cxx('-shared', '-fPIC', '-std=c++17', '-O2', '-o', str(tmp / 'libfake_vulkan.so'), str(tmp / 'fake_vulkan.cpp'), '-ldl', '-llog')
        cxx('-shared', '-fPIC', '-std=c++17', '-O2', '-o', str(tmp / 'libfake_vulkan_gdpa_missing.so'), str(tmp / 'fake_vulkan_gdpa_missing.cpp'), '-ldl', '-llog')

        # Build loader variant pointing at fake system loader path by patching source.
        src = (ROOT / 'vulkan_loader/softisp_vulkan_loader.cpp').read_text()
        patched = tmp / 'loader_test.cpp'
        patched.write_text(src.replace('/system/lib64/libvulkan.so', str(tmp / 'libfake_vulkan.so')))
        cxx('-shared', '-fPIC', '-std=c++17', '-O2', '-DSOFTISP_VULKAN_VARIANT=0', '-Wl,-soname,vulkan.system.so', '-o', str(tmp / 'vulkan.system.test.so'), str(patched), '-ldl', '-llog')
        patched2 = tmp / 'loader_test2.cpp'
        patched2.write_text(src.replace('/system/lib64/libvulkan.so', str(tmp / 'libfake_vulkan_gdpa_missing.so')))
        cxx('-shared', '-fPIC', '-std=c++17', '-O2', '-DSOFTISP_VULKAN_VARIANT=0', '-Wl,-soname,vulkan.system.so', '-o', str(tmp / 'vulkan.system.test2.so'), str(patched2), '-ldl', '-llog')

        cxx('-std=c++17', '-O2', '-o', str(tmp / 'test_loader'), str(tmp / 'test_loader.cpp'), '-ldl', '-llog')

        env = os.environ.copy()
        env.update({
            'SOFTISP_TEST_LOADER': str(tmp / 'vulkan.system.test.so'),
            'SOFTISP_TEST_BACKEND': str(tmp / 'libfake_vulkan.so'),
            'SOFTISP_VULKAN_PLATFORM': 'generic',
        })
        p = run([str(tmp / 'test_loader')], env=env)
        print(p.stderr.strip())

        env.update({
            'SOFTISP_TEST_LOADER': str(tmp / 'vulkan.system.test2.so'),
            'SOFTISP_TEST_BACKEND': str(tmp / 'libfake_vulkan_gdpa_missing.so'),
            'SOFTISP_TEST_EXPECT': 'instance',
        })
        p = run([str(tmp / 'test_loader')], env=env)
        print(p.stderr.strip())

    print('vulkan loader dispatch tests: OK')


if __name__ == '__main__':
    main()
