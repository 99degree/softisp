# libcamera ABI drop-in replacement — catalog, gap analysis, design

> **Status: UNVERIFIED DRAFT (subagent, 2026-12-20).** Nothing in this doc has
> been compiled or tested — the authoring agent cannot run cargo. Every
> statement about libcamera's binary surface was measured from the dumped
> artifacts described in §1; every statement about softisp is from reading the
> tree at base `2bf50fe5`. The assumption list in §9 is mandatory reading for
> whoever verifies this.
>
> **Provenance:** task brief
> `.agent/briefs/20261220-libcamera-abi-dropin.md` (user directive 2026-12-20:
> drop-in replacement for the libcamera ABI so libcamera clients run against
> softisp's pipeline). Per the brief's explicit user directive, this task has
> **no ROADMAP entry** — the brief + this doc are the durable record.
>
> **Licensing posture (clean-room):** libcamera is LGPL-2.1-or-later; softisp
> is GPL-3.0-or-later. This is an **ABI reverse-engineering exercise**: ABI
> facts (symbol names, vtable slot order, struct layouts, SONAMEs) were read
> from public headers and binary dumps only. No libcamera source was copied
> into this repo, no libcamera binary is linked or committed, and the
> downloaded artifacts live only in `.tmp/` (gitignored). The shim sources
> drafted in §6 are original work implementing observed ABI facts. Legal review
> of the interop posture is out of scope here and should precede any landing.

---

## 1. Acquired artifacts (Phase 1)

Grabbed 2026-12-20 from the Debian pool (no libcamera package exists in
Termux repos — confirmed by the brief):

| Artifact | Version | URL | SHA-256 |
|---|---|---|---|
| `libcamera0.8_0.8.0-4_arm64.deb` | libcamera **0.8.0**-4 (Debian, arm64) | `https://deb.debian.org/debian/pool/main/libc/libcamera/libcamera0.8_0.8.0-4_arm64.deb` | `4dd7778429565f445bb84556419f60ff050f3123171c9974f1f22099af853419` |
| `libcamera-dev_0.8.0-4_arm64.deb` (headers) | 0.8.0-4 | same pool dir, `libcamera-dev_0.8.0-4_arm64.deb` | `676434c6fd648e1a42e5be0c1a2e8f441afce35c772c058a3ebc33c3b71671a8` |
| `gstreamer1.0-libcamera_0.8.0-4_arm64.deb` (client probe) | 0.8.0-4 | same pool dir, `gstreamer1.0-libcamera_0.8.0-4_arm64.deb` | (not recorded; size ~ matches pool listing) |

- **Version pinned: libcamera 0.8.0** (header `version.h`:
  `LIBCAMERA_VERSION_MAJOR 0 / MINOR 8 / PATCH 0`). The pool also carries
  0.0.3, 0.3.2, 0.4.0, 0.5.2 (bpo13), 0.7.1 (bpo13); 0.8.0-4 is the newest
  non-backports build in `pool/main/libc/libcamera/`.
- Extraction: `dpkg-deb -x` into `.tmp/extract/` (runtime + dev) and
  `.tmp/extract-gst/` (client probe). Raw dumps in `.tmp/dumps/`:
  `libcamera-nm-raw.txt`, `libcamera-nm-demangled.txt`,
  `libcamera-dynamic.txt`, `libcamera-versions.txt`,
  `libcamera-objdump-T.txt` (+ `-base-` counterparts,
  `gst-libcamerasrc-undef*.txt`).
- Upstream source repo (for future header verification, not fetched here):
  libcamera lives at `https://git.linuxtv.org/libcamera.git` (mirror
  `https://github.com/libcamera/libcamera` is stale — the project moved to
  git.linuxtv.org; **unverified by this agent**, flagged in §9).

## 2. Library topology

libcamera 0.8 ships **two** shared objects; clients link both
(`libgstlibcamera.so` NEEDED list proves it):

| SONAME | Defined dyn syms | Role |
|---|---|---|
| `libcamera.so.0.8` | 4831 | Full camera API + all internal pipeline/IPA code |
| `libcamera-base.so.0.8` | 391 | Base machinery: `Object`, `Extensible`, `Signal(Base)`, `BoundMethod*`, `Message`, `EventDispatcher(Poll)`, `EventNotifier`, `Thread`, `Timer`, `UniqueFD`, `SharedFD`, logging |

`libcamera.so.0.8` NEEDED: `libcamera-base.so.0.8`, `libpisp.so.1`,
`libyuv.so.0`, `libEGL.so.1`, `libGLESv2.so.2`, `libgnutls.so.30`,
`liblttng-ust.so.1`, `libudev.so.1`, `libyaml-0.so.2`, `libstdc++.so.6`,
`libm`, `libgcc_s`, `libc`, `ld-linux-aarch64`. `libcamera-base.so.0.8`
NEEDED: `libdw`, `libstdc++`, `libgcc_s`, `libc`, `ld-linux`.

**A drop-in must provide BOTH SONAMEs** (two `.so` files; a single library
cannot carry two SONAMEs). The replacement's own NEEDED set is entirely our
choice — clients only resolve (a) the SONAMEs they declare and (b) their own
undefined symbols against whatever provides them.

**Symbol versioning: none for libcamera symbols.** `readelf -V` shows only
glibc/GLIBCXX/CXXABI/GNUTLS/LIBUDEV version nodes (inherited from the build
toolchain); every exported libcamera symbol is **unversioned**. A drop-in
therefore needs plain unversioned exports — no version script required
(adding one is harmless but pointless).

**Build environment of the grabbed lib:** ELF64 AArch64 DYN, GCC-built
against glibc ≤2.38 / libstdc++ (GLIBCXX up to 3.4.32 ⇒ GCC 13 era). It uses
the libstdc++ **dual ABI**: 77 exported symbols carry the `[abi:cxx11]`
(`B5cxx11`) tag (e.g. `_ZNK9libcamera6Camera2idB5cxx11Ev`). This matters for
§5.3 (stdlib coupling).

## 3. ABI catalog (Phase 2)

### 3.1 Symbol statistics (libcamera.so.0.8)

| Category | Count | Notes |
|---|---|---|
| Total defined dynamic symbols | 4831 | `nm -D --defined-only` |
| C++ (Itanium-mangled `_Z*`) | 4818 | 99.7% |
| C symbols | 13 | **all** lttng-ust tracepoint artifacts (`__start_lttng_ust_tracepoints_ptrs`, `lttng_ust_tracepoint_libcamera___request_*`, …). **No public C API exists** — zero `libcamera_*` C symbols. |
| vtables (`_ZTV*`) | 276 | incl. heavy template instantiation (BoundMethod packs/members, IPA proxies) |
| typeinfo (`_ZTI*` / `_ZTS*`) | 351 / 354 | |
| weak (`W`/`V`) | 1918 / 981 | templates + vtables/typeinfo |
| global text (`T`) | 1742 | |
| BSS/data (`B`/`D`/`R`) | 155 / 13 / 7 | incl. control-ID objects (§3.4) |

Only 3 vtables in the whole lib belong to non-libcamera classes (std
exception types). The symbol surface is dominated by **internal** code:
982 symbols in `libcamera::ipa::*`, 398 mentioning `PipelineHandler`, 148
`RPi::`, 73 `Vc4CameraData`, 70 `PiSPCameraData`, 58 `SoftwareIsp`, 33
`RkISP1CameraData`. **None of that internal surface is part of the client
contract** — a drop-in only needs the public API subset (§3.2, §3.3).

### 3.2 The public API surface — and the key polymorphism finding

Public classes (from the installed headers, cross-checked against the dump):

| Class | Polymorphic? | Vtable evidence | Client-contract notes |
|---|---|---|---|
| `Object` (base) | **yes** | `vtable for libcamera::Object`, 0x28 bytes (in libcamera-base): D1+D0+`message(Message*)` | virtual dtor + `message()`; subclasses Camera/CameraManager |
| `Extensible` | no | (its `Private` has a virtual dtor) | property-bag base; holds `unique_ptr<Private>` |
| `CameraManager` | via `Object` | `_ZTVN9libcamera13CameraManagerE` 0x28 | `final`-ish in practice; ctor/start/stop/cameras/get + 2 `Signal` members |
| `Camera` | via `Object` | `_ZTVN9libcamera6CameraE` 0x28 | **`class Camera final`** — clients cannot subclass; adds no virtuals of its own; 3 `Signal` members |
| `CameraConfiguration` | **yes — abstract** | `_ZTVN9libcamera19CameraConfigurationE` 0x28: D1+D0+`validate()` (pure virtual) | **the only public class clients are expected to implement/subclass** |
| `Stream` | **no** | none | plain struct-like holder of `StreamConfiguration configuration_` |
| `StreamConfiguration` | no | none | POD-ish struct (size/pixelFormat/bufferCount/…) |
| `Request` | **no** | none (only `Request::Private` vtable) | created via `Camera::createRequest`; not polymorphic |
| `FrameBuffer` | **yes (dtor only)** | `vtable for libcamera::FrameBuffer` | inline `virtual ~FrameBuffer() {}` ⇒ 2 dtor slots; planes+cookie+metadata |
| `FrameBufferAllocator` | no | none | |
| `ControlList`/`ControlIdMap`/`ControlInfoMap`/`ControlValue`/`ControlId`/`Control` | no | none | container/value classes |
| `Size`/`Point`/`Rectangle`/`SizeRange` | no | none | value classes |
| `PixelFormat`/`ColorSpace`/`StreamFormats`/`SensorConfiguration` | no | none | |
| `Fence` | no | none | wraps `UniqueFD` |
| `SignalBase`/`Signal<Args...>` | **no** | none | signals connect via `BoundMethodBase*` objects (client-side template instantiation) |
| `UniqueFD`/`SharedFD`/`Span`/`Flags` | no | none | fd/ptr wrappers (`SharedFD::Descriptor` has an internal `_Sp_counted` vtable — std machinery) |
| `Log`/`Loggable`/logging.h | `Loggable` yes | `vtable for libcamera::Loggable` (base lib) | logging macros used pervasively by clients |

**The central feasibility fact:** the polymorphic surface is tiny —
`Object` (dtor+message), `CameraConfiguration` (dtor+validate),
`FrameBuffer` (dtor) — and `Camera`/`CameraManager` inherit their vtables
from `Object` without adding virtuals. All the heavy lifting in the public
API is **plain non-virtual member functions with mangled names** plus
data symbols (control IDs). The brief's worry that "`Camera`/`Stream` are
polymorphic" is only half true: `Camera` has a vtable (from `Object`) but
zero client-visible virtual dispatch beyond dtor/`message`; `Stream` has no
vtable at all.

### 3.3 Empirical client requirement set — libcamerasrc (GStreamer)

Dumped `gstreamer1.0-libcamera_0.8.0-4_arm64.deb`'s
`libgstlibcamera.so` and extracted every undefined symbol resolving into
libcamera: **82 symbols total = 51 functions/methods + 31 control/property
data symbols** (`.tmp/dumps/gst-libcamerasrc-undef-libcamera.txt`). Full
list (demangled):

```
BoundMethodBase::activatePack(shared_ptr<BoundMethodPackBase>, bool)
Camera::{acquire, release, configure(CameraConfiguration*), controls() const,
         createRequest(uint64), generateConfiguration(span<StreamRole const>),
         id[abi:cxx11]() const, properties() const, queueRequest(Request*),
         start(ControlList const*), stop}()
CameraConfiguration::{at(uint), begin, end, size() const}
CameraManager::{CameraManager(), cameras() const, get(string_view), start()}
ColorSpace::{Raw, toString[abi:cxx11](optional<ColorSpace> const&)}
ControlList::{ControlList(), contains(uint) const, find(uint), get(uint) const,
              merge(ControlList const&, MergePolicy), set(uint, ControlValue const&)}
ControlValue::{ControlValue(ControlValue const&), data() const,
               set(ControlType, bool, void const*, size_t, size_t),
               toString[abi:cxx11]() const, ~ControlValue()}
FrameBuffer::{cookie() const, metadata() const, planes() const, setCookie(uint64)}
FrameBufferAllocator::{FrameBufferAllocator(shared_ptr<Camera>),
                       allocate(Stream*), buffers(Stream*) const, ~FrameBufferAllocator()}
PixelFormat::operator==(PixelFormat const&) const
Request::{addBuffer(Stream const*, FrameBuffer*, unique_ptr<Fence>&&),
          findBuffer(Stream const*) const, metadata() const, ~Request()}
SignalBase::connect(BoundMethodBase*)
StreamFormats::{pixelformats() const, range(PixelFormat const&) const,
                sizes(PixelFormat const&) const}
UniqueFD::reset(int)
+ 31 data symbols: libcamera::controls::{Ae*, Af*, AnalogueGain*, Awb*, Brightness,
  ColourCorrectionMatrix, ColourGains, Contrast, DigitalGain, ExposureTime*,
  ExposureValue, FrameDurationLimits, Gamma, LensPosition, Saturation,
  ScalerCrop, SensorTimestamp, Sharpness, controls} and
  libcamera::properties::{properties, draft::ColorFilterArrangement}
```

Notable: libcamerasrc does **not** reference the `CameraConfiguration` base
vtable (it uses library-generated configurations, not subclasses); it does
instantiate client-side templates (`BoundMethodPack<void, Request*>`,
`BoundMethodMember<GstLibcameraSrcState, void, Request*>`) whose vtables
derive from `BoundMethodBase`/`BoundMethodPackBase` in libcamera-base — so
those base vtables + `activatePack` + `SignalBase::connect` are hard link
requirements for any signal-using client. Other clients (raw apps) *may*
subclass `CameraConfiguration`; the shim must export its vtable anyway
(it's cheap: 3 slots).

### 3.4 Control-ID and property data symbols

Control IDs are **BSS data objects** (`ControlId` instances, ~0xb8 bytes
each), e.g. `_ZN9libcamera8controls8AeEnableE` at `.bss` size 0xb8;
`controls::controls` (the `ControlIdMap`) is 0x38 bytes;
`properties::properties` likewise. 131 `controls::`-prefixed symbols exist in
total (incl. vendor namespaces `controls::rpi::*`). A drop-in must export
each control-ID symbol clients reference, as data objects of the right
layout/size, or at minimum symbols that resolve (clients deref them as
`ControlId*` keys into `ControlInfoMap` — layout coupling noted in §5.3).

### 3.5 IPA / plugin surface

The dump contains the IPA machinery (`libcamera::ipa::*`, 982 symbols;
`IPAModuleInterface`, per-SoC proxy vtables for mali-c55/rkisp1/raspberrypi/
vimc/**softisp** — yes, upstream libcamera already has a `softisp` IPA
interface, `ipa/softisp_ipa_interface.h`; pure naming coincidence, unrelated
to this project). IPA modules are dlopen'd `.so`s exporting
`ipa_module_info()`/factory symbols. **Milestone 1 recommendation: ignore
IPAs entirely** — a drop-in that presents V4L2 cameras directly needs no IPA
modules (libcamera's own `vcm`/`simple` pipelines run without them); IPA
support is a later milestone if ever. Note the repo already has the
*inverse* integration: `libcamera-ipa/` (workspace member) is a Rust IPA
plugin that lets softisp serve as an IPA module **to** real libcamera
(`cam-rust/cam-ipa` stable API behind it) — that work stays valid and
orthogonal to a drop-in.

## 4. Gap analysis vs softisp (Phase 3)

Evidence at base `2bf50fe5`.

| libcamera surface | softisp counterpart | Gap |
|---|---|---|
| V4L2 pipeline handlers (raw ioctls, dmabuf export, per-frame controls) | `cam-rust/cam-hal-linux/src/v4l2/adapter.rs:15-48` (`V4l2CameraAdapter`, rscam-based, callback thread); `lib.rs:40-52` `create_v4l2_adapter`, `lib.rs:60-70` `list_v4l2_devices` | rscam is a high-level MMAP wrapper: **no V4L2 control ioctls** (`VIDIOC_S_CTRL/G_CTRL`), no `VIDIOC_EXPBUF` dmabuf export, no multi-planar API, no frame-interval/selection enums. A faithful drop-in capture path needs raw ioctl V4L2 (new module) or extending the rscam usage. |
| `FrameBuffer` (per-plane fd+offset+length, cookie, `FrameMetadata{sequence,timestamp}`, release fence) | `cam-rust/cam-types/src/isp_io.rs:81-94` `IspIoBuffer {fd, len, layout, backing, acquire, release}`; `isp_io.rs:127-181` memfd boundary ctor; `cam-hal-linux/src/dmabuf.rs:20-60` dma-heap/ION allocator with memfd fallback | fd-only model maps 1:1 on the **fd** axis (dma-buf ⇒ `IoBacking::Device`, memfd ⇒ `Host`). Missing: **multi-plane** representation (one fd per plane + offset/length), **cookie**, **metadata** (sequence/timestamp), per-buffer release-fence wiring into libcamera's `Fence`/`releaseFence()`. |
| `ControlList`/`ControlId`/`ControlInfoMap` + 3A controls (AeEnable, ExposureTime, AnalogueGain, …) | `cam-rust/cam-isp/src/controller_api.rs:10-33` `ControllerApi` trait (frame→`IspParams`); no control-ID model anywhere in the tree | Biggest semantic gap: libcamera's control model is **string-keyed IDs with typed min/max/default + per-control V4L2 mapping**; softisp has a monolithic `IspParams` struct + controller trait. Drop-in needs: a `ControlId`/`ControlInfoMap` equivalent, `ControlList` storage, and a control→V4L2-ioctl (or control→`IspParams` field) translation table. The 31 control IDs libcamerasrc references are a bounded, enumerable set (§3.3). |
| `Camera`/`CameraManager`/`CameraConfiguration` (enumerate, generateConfiguration, configure, start/stop) | HAL adapters' config paths: `cam-hal-linux/src/v4l2/stream.rs:11-17` `StreamConfig{width,height,format,fps,bytes_per_line}`; `cam-rust/cam-hal/src/camera.rs` `ICameraAdapter` trait | No enumeration-by-id model, no `generateConfiguration`/`validate()` flow, no per-stream role/format negotiation. Shim must synthesize `StreamConfiguration`s from V4L2 `VIDIOC_ENUM_FMT`/`ENUM_FRAME_SIZE` (or a fixed table for milestone 1). |
| `EventDispatcher`/`EventNotifier`/epoll event loop (libcamera-base) | none — softisp is synchronous/compute-bound (AGENTS.md §4); capture runs on adapter-owned threads (`v4l2/adapter.rs:18-22` thread_handle) | The shim needs *some* event delivery for `bufferCompleted`/`requestCompleted` signals. Recommendation: shim-owned capture thread emits signals directly (clients already tolerate cross-thread emission — libcamerasrc mutex-protects its state); no tokio, no libcamera-style dispatcher in milestone 1. Full `EventDispatcher` fidelity is a later concern. |
| IPA modules (dlopen'd `.so`s) | none (drop-in direction); inverse exists: `libcamera-ipa/` + `cam-rust/cam-ipa` | Defer (see §3.5). |
| Logging (`Log`/`Loggable`/`LIBCAMERA_LOG_*`) | `log` crate used throughout | Shim maps libcamera log calls to `log` crate; clients' own logging is unaffected. |
| `UniqueFD`/`SharedFD` | raw fds via `libc` (e.g. `isp_io.rs:135`) | Trivial wrappers in the shim. |

### 4.1 Hard constraint: C++ ABI from Rust

libcamera's public API is C++: Itanium-mangled symbols, three vtables,
typeinfo for RTTI (`dynamic_cast`/`typeid` on `CameraConfiguration`
subclasses is plausible in client code), and `std::` types in signatures
(`std::string`, `std::vector`, `std::shared_ptr`, `std::unique_ptr`,
`std::span`, `std::map`, `std::optional`, `std::string_view`).

**Rust cannot emit Itanium vtables/typeinfo for arbitrary C++ classes.**
Technically `#[export_name = "_ZTV…"]` + hand-laid byte arrays could fake a
vtable/typeinfo object, but that requires hand-building `__class_type_info`/
`__si_class_type_info` structures, exact slot ordering, and correct
`typeinfo name` linkage — fragile, unauditable, and it still cannot
implement member functions whose signatures pass `std::` types by value/reference.
**Conclusion: the ABI surface must be C++.** Options considered:

- **(a) RECOMMENDED — C++ shim over a Rust cdylib.** A C++ shared library
  (built in `build.rs` via `cc`, exactly mirroring the existing MNN pattern:
  `cam-rust/cam-isp/build.rs` + `cam-rust/cam-isp/mnn_sys/*.cpp`) exports the
  full mangled symbol surface — vtables, typeinfo, methods, control-ID data
  objects — and translates every call into a flat C ABI (`extern "C"`:
  opaque handles, fds, pointers, lengths) into a Rust `cdylib` that hosts the
  real logic (V4L2 capture via a new raw-ioctl module, `IspIoBuffer`
  plumbing, controller integration). The shim absorbs all `std::` signatures;
  the Rust side never sees a `std::` type across the boundary. This inverts
  the MNN pattern (there: C++ wrapper *calls* Rust FFI; here: C++ shim *is*
  the ABI face and calls Rust) but reuses the same build wiring and the same
  licensing-clean separation.
- (b) Pure C++ implementation against softisp's C ABI — duplicates the shim
  in C++ and still needs a C ABI from Rust; strictly more work than (a) with
  no gain.
- (c) Non-virtual subset only — **insufficient**: signal-using clients hard-
  require `BoundMethodBase`/`BoundMethodPackBase` vtables + `SignalBase::connect`
  (§3.3), `CameraConfiguration` vtable is needed for subclassing clients, and
  RTTI may be exercised. Rejected.

### 4.2 Hard constraint: stdlib coupling (libc++ vs libstdc++)

The grabbed lib is libstdc++-built (GLIBCXX NEEDED; 77 `B5cxx11`-tagged
symbols). **The Itanium ABI standardizes mangling and vtable layout, but not
`std::` type layout** (`std::string`, `std::vector`, …). Consequences:

- A client built with **libstdc++** expects `B5cxx11`-tagged symbols and
  libstdc++ `std::string` layout for by-value/by-ref `std::` params
  (e.g. `Camera::id() -> const std::string&` returns a reference to
  shim-owned storage the client dereferences with *its* layout).
- A client built with **libc++** (Termux/Android default: clang/libc++)
  expects **untagged** symbols (`_ZNK9libcamera6Camera2idEv`, no `B5cxx11`)
  and libc++ `std::` layouts.
- **Rule for the shim: it must be built with the same C++ stdlib as its
  target clients, and for maximum compatibility export BOTH mangled
  variants** of every `std::`-touching function (tagged + untagged aliases —
  cheap: two thin wrappers per function). On Termux (the primary target:
  Termux-built GStreamer/libcamerasrc, clang/libc++), a libc++-built shim
  matches natively; the tagged aliases only matter for Debian-style clients.
- `std::string_view` params (e.g. `CameraManager::get`) are POD
  `{ptr,len}` in both stdlibs — safe cross-implementation.

### 4.3 Licensing posture

- Clean-room only (§header). No libcamera code copied; no libcamera binary
  linked; headers consulted for ABI facts only; artifacts confined to
  `.tmp/` (gitignored, never committed — §1.5).
- The resulting shim is original GPL-3.0-or-later code (softisp's license);
  it implements observed interface facts, which is the standard
  interoperability posture. **Caveat for the parent/user:** header *struct
  layouts* (e.g. `FrameBuffer::Plane`, `ControlId` size 0xb8) are arguably
  copyrightable expression in some jurisdictions; a conservative alternative
  is to derive layouts from the binary dumps alone (already done for the
  catalog here — sizes came from `objdump -T`, not header reading). Legal
  review before landing is recommended and out of scope for this draft.
- No new dependencies are introduced by the shim itself (C++ stdlib + Rust
  cdylib only). GPL-compatibility: unchanged.

### 4.4 No-async constraint (AGENTS.md §4)

The shim translates, it does not host an event runtime: capture stays on a
shim-owned thread (same shape as `V4l2CameraAdapter`'s existing thread,
`v4l2/adapter.rs:18-22`), signals are emitted from that thread, and all ISP
work remains synchronous. No tokio, no epoll dispatcher emulation in
milestone 1.

## 5. Drop-in architecture (Phase 4 design)

```
  libcamera client (libcamerasrc / app, linked against libcamera.so.0.8
                    + libcamera-base.so.0.8 SONAMEs)
        │  Itanium C++ ABI: mangled syms, vtables, std:: signatures
        ▼
┌─────────────────────────────────────────────────────────────┐
│ libcamera-shim/  (C++ sources, built by build.rs via cc)     │
│  - exports _ZTV*/_ZTI* vtables+typeinfo (Object, Camera,     │
│    CameraManager, CameraConfiguration, FrameBuffer,          │
│    BoundMethodBase/PackBase, EventDispatcher family)         │
│  - exports mangled methods (both B5cxx11 + untagged variants │
│    for std::-touching fns, §4.2)                             │
│  - exports control-ID data objects (controls::*,             │
│    properties::*)                                            │
│  - translates std:: ↔ flat C ABI (handles, fds, ptr+len)     │
│  - SONAMEs: libcamera.so.0.8 AND libcamera-base.so.0.8       │
│    (two link outputs from one crate)                         │
└──────────────────────────┬──────────────────────────────────┘
                           │ extern "C" flat ABI
                           ▼
┌─────────────────────────────────────────────────────────────┐
│ Rust cdylib (e.g. cam-libcamera-shim crate)                  │
│  - V4L2 raw-ioctl capture (new module; dma-buf/DMABUF mem,   │
│    VIDIOC_EXPBUF where needed)                               │
│  - IspIoBuffer plumbing (cam-types/isp_io.rs)                │
│  - control translation table → V4L2 controls / IspParams     │
│  - ControllerApi integration (controller_api.rs)             │
│  - capture thread; synchronous ISP; signal callbacks up      │
└─────────────────────────────────────────────────────────────┘
```

Two SONAMEs from one crate: build two cdylib targets (`cdylib` per
`[lib]` name) or one C++ lib + a tiny base lib; the base lib is small
(Object/Extensible/SignalBase/BoundMethodBase/UniqueFD/SharedFD/logging
surface, 391 syms) and could even be folded into the main lib **only if**
clients' `libcamera-base.so.0.8` NEEDED entry is satisfied — it is not
optional, so ship both files. (The base shim's NEEDED set can be minimal:
just the Rust cdylib + libc++ + libc.)

Symbol export strategy:
- A generated export list (from the dump) drives which mangled symbols the
  shim defines; a `version script`-free plain export is sufficient (§2).
- Vtables/typeinfo are emitted by the C++ compiler itself when the shim
  declares the classes — **the shim declares libcamera-ABI-compatible class
  declarations** (same inheritance, same virtual order, same member layout
  as observed) and lets clang emit correct Itanium vtables. This is the
  clean way to get `_ZTV*` right: declare, don't hand-assemble.
- Data symbols (control IDs) are defined as real C++ objects of the observed
  type/layout in the shim's BSS.

### 5.1 New crate vs extend `cam-hal-linux` — recommendation

**Recommendation: new top-level crate pair** (`libcamera-shim/` for the C++
shim + `cam-rust/cam-libcamera/` for the Rust side, or a single crate with
`build.rs`-compiled C++ like `cam-isp` does for MNN), **not** an extension of
`cam-hal-linux`. Rationale:

1. `cam-hal-linux` is a thin rscam-based `ICameraAdapter` for the existing
   HAL trait (`cam-rust/cam-hal`); the drop-in needs a *different* capture
   stack (raw ioctls, dmabuf memory, per-frame controls) and a *different*
   ABI face (C++ Itanium). Mixing them would entangle two incompatible
   consumers in one crate and violate the crate's current contract.
2. AGENTS.md §4 forbids new crates without discussion — hence this is a
   **recommendation only**; the parent/user decides. The precedent exists:
   `libcamera-ipa/` is already a top-level workspace member doing libcamera
   C-ABI work, so a sibling `libcamera-shim/` is consistent with repo
   structure.
3. The MNN pattern (`cam-isp/build.rs` compiling `mnn_sys/*.cpp`) shows the
   repo already builds C++ into crates via build.rs — the shim crate can do
   the same without new build-system machinery.
4. Dependency direction stays clean: shim crate depends on cam-types
   (`IspIoBuffer`) + a new raw-V4L2 module (which could itself live in
   `cam-hal-linux` as a new feature-gated module *if* the user prefers that
   split — the capture module is the one piece with a plausible
   `cam-hal-linux` home; the ABI shim definitively does not belong there).

### 5.2 Milestone 1 scope (smallest useful drop-in)

Target: **libcamerasrc runs against softisp** (the empirical 82-symbol set,
§3.3) — subject to the parent/user's open question #1 (which consumer
shapes this).

In scope:
- Both SONAMEs; the 82-symbol libcamerasrc set + `CameraConfiguration`
  vtable + `Object`/`BoundMethod*` vtables from libcamera-base.
- `CameraManager` (enumerate `/dev/video*` via the existing
  `list_v4l2_devices`, `cam-hal-linux/src/lib.rs:60-70`), `Camera`
  (acquire/release/start/stop/configure/createRequest/queueRequest),
  `CameraConfiguration` (library-generated configs from a fixed format/size
  table; `validate()` implemented), `Stream`/`StreamConfiguration`,
  `Request` (cookie + buffer map + metadata sequence), `FrameBuffer`
  (planes over dma-buf/memfd fds via `IspIoBuffer`, cookie, timestamp
  metadata), `FrameBufferAllocator`.
- Capture: raw-ioctl V4L2 MMAP (or DMABUF mem) path producing per-buffer
  fds; frames optionally routed through the softisp ISP when a profile is
  configured (milestone 1 may pass through raw buffers — decide with user).
- Controls: the 31 referenced control IDs as data objects; `ControlList`
  get/set/merge; translation of the 3A subset to V4L2 `VIDIOC_S_CTRL` where
  the driver exposes them, else no-op + logged (honest gap, not silent).
- Signals: `bufferCompleted`/`requestCompleted`/`disconnected` emitted from
  the capture thread via the real `BoundMethod` mechanism (client-side
  templates instantiate against our exported base vtables).
- Explicitly deferred: IPA modules, `EventDispatcher` fidelity beyond
  signal emission, `properties` beyond `ColorFilterArrangement`, vendor
  control namespaces, camera hotplug (`cameraAdded/Removed` signals can fire
  once at start), multi-camera contention.

### 5.3 Skeleton drafts (UNVERIFIED — code sketches, not compiled)

Per the brief, kept as sketches in this doc (no draft source tree committed —
the crate-vs-extend decision in §5.1 is pending, and a stray draft
`Cargo.toml` would only confuse the workspace). Everything below is
**unverified**; line-level correctness (especially vtable slot order and
`std::` layouts) must be checked by compiling against the real headers in
`.tmp/extract/usr/include/` during verification.

**`libcamera-shim/Cargo.toml` (sketch):**

```toml
[package]
name = "softisp-libcamera-shim"
version = "0.1.0"
edition = "2021"
license = "GPL-3.0-or-later"
links = "softisp_camabi"

[lib]
name = "softisp_libcamera_shim"
crate-type = ["cdylib"]   # produces libsoftisp_libcamera_shim.so

[dependencies]
cam-types = { path = "../cam-rust/cam-types" }
libc = "0.2"
thiserror = { workspace = true }
log = { workspace = true }
```

**`libcamera-shim/build.rs` (sketch — mirrors `cam-isp/build.rs` MNN wiring):**

```rust
fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src/shim/");
    let mut cc = cc::Build::new();
    cc.cpp(true).std("c++17").warnings_into_errors(true);
    // ABI-fact headers live OUTSIDE the repo (downloaded to .tmp/ during
    // dev; CI/verification provides them via LIBCAMERA_INC env or vendored
    // minimal decls — decision for parent). For the draft we assume the
    // shim carries its own minimal libcamera-ABI-compatible declarations
    // (no libcamera headers copied into the repo — clean-room §4.3).
    for src in &["src/shim/camera_shim.cpp", "src/shim/base_shim.cpp"] {
        cc.file(src);
    }
    cc.compile("libcamera_shim");
    println!("cargo:rustc-link-lib=static=libcamera_shim");
    println!("cargo:rustc-link-arg=-Wl,-soname,libcamera.so.0.8");
    // second output for the base SONAME: see §5 — two link targets.
}
```

**`libcamera-shim/src/shim/camera_shim.hpp` (sketch — ABI-compatible
declarations; clang emits the Itanium vtables):**

```cpp
// UNVERIFIED DRAFT. Declares libcamera-ABI-compatible classes so the
// compiler emits the exact _ZTV*/_ZTI* symbols and mangled method names
// observed in the 0.8.0 dump. Virtual order MUST match the observed
// vtable slot counts (§3.2): Object = {D1, D0, message}, 0x28 bytes;
// CameraConfiguration = {D1, D0, validate}, 0x28 bytes.
#pragma once
#include <memory>
#include <string>
#include <vector>
#include <span>

namespace libcamera {

class Object {
public:
    virtual ~Object();
    virtual void message(void *msg);   // real sig: Message* — draft placeholder
protected:
    Object();
    Object(Object *other);
};

class Extensible {
public:
    class Private { public: Private(); virtual ~Private(); };
    explicit Extensible(std::unique_ptr<Private> d);
};

class CameraConfiguration {
public:
    virtual ~CameraConfiguration();
    enum class Status { Invalid, Complete };
    virtual Status validate() = 0;     // pure virtual — slot 2 after dtors
};

class Camera final : public Object, public std::enable_shared_from_this<Camera>,
                     public Extensible {
public:
    // ... acquire/release/configure/createRequest/queueRequest/start/stop,
    //     id(), controls(), properties(), streams(), generateConfiguration()
    //     — signatures per camera.h; implementations delegate to the C ABI.
};

} // namespace libcamera
```

**Representative symbol exports (sketch — the C++ shim method delegating to
the Rust flat C ABI):**

```cpp
// UNVERIFIED DRAFT. The mangled name is produced by the compiler from the
// declaration above; the body crosses into Rust via extern "C".
extern "C" {
int  softisp_camabi_camera_start(void *cam, const void *controls);
void softisp_camabi_camera_stop(void *cam);
}

// libstdc++ clients want _ZNK9libcamera6Camera2idB5cxx11Ev; libc++ clients
// want the untagged _ZNK9libcamera6Camera2idEv — export BOTH (§4.2).
const std::string &Camera::id() const
{
    return d_->id_string;   // shim-owned storage; layout matches the
                            // client's stdlib iff built with same stdlib
}
const std::string &Camera::id_cxx11_alias() const { return id(); } // + export_name trick or alias

int Camera::start(const ControlList *controls)
{
    return softisp_camabi_camera_start(impl_.get(), controls);
}
```

**Rust side (sketch — `cam-rust/cam-libcamera/src/lib.rs`):**

```rust
// UNVERIFIED DRAFT. Flat C ABI consumed by the C++ shim. No std:: types
// cross this boundary (§4.1/§4.2).
#[no_mangle]
pub extern "C" fn softisp_camabi_camera_start(cam: *mut c_void,
                                              controls: *const c_void) -> i32 {
    // SAFETY: shim guarantees cam is a valid CameraImpl pointer.
    let cam = unsafe { &mut *(cam as *mut CameraImpl) };
    match cam.start() { Ok(()) => 0, Err(_) => -1 }
}
```

## 6. Risks / open questions (for parent/user)

1. **Consumer target** (brief §6): libcamerasrc-first (82-symbol set, fully
   enumerated here) vs raw-app-first (adds `CameraConfiguration` subclassing,
   `Camera::id()` std::string lifetime, logging) — shapes milestone 1.
2. **Version pin**: 0.8.0 grabbed; if the device runs a different libcamera
   (e.g. Android's vendor libcamera, or an older Debian), the ABI delta must
   be re-dumped. Symbol sets are stable-ish across 0.x but **unverified**
   here.
3. **V4L2 capture depth**: rscam cannot do controls/dmabuf-export; the raw
   ioctl path is real work (the largest engineering item in milestone 1
   besides the shim itself).
4. **`ControlId` layout coupling**: clients use control-ID objects as map
   keys and deref them; if the shim's `ControlId` layout differs from the
   client-compiled expectations (it's header-defined, opaque to clients),
   `ControlList::get/set` still works (ids are compared by address/`ControlId*`
   in libcamera's own map impl — but the *map* lives in our shim, so as long
   as shim-internal consistency holds, clients only pass pointers around).
   **Verify during implementation** — this is the subtlest ABI coupling.
5. **Stdlib coupling** (§4.2): dual-variant exports required; Termux-first
   (libc++) is the recommended primary target.
6. **Thread-safety of signal emission**: emitting from the capture thread is
   what real libcamera does *via its dispatcher*; direct emission is a
   simplification clients may or may not tolerate (libcamerasrc: probably
   yes, mutex-protected). Verify per client.
7. **Licensing review** (§4.3) before landing.
8. **IPA support** deferred — confirm with user (brief §6 open question #4).
9. **`libcamera-base.so.0.8` on-device availability**: if the target system
   already has a real libcamera-base, our two-file drop-in must win the
   SONAME resolution (LD_LIBRARY_PATH/RPATH ordering) — deployment detail
   for the device phase.

## 7. What was measured vs assumed

Measured (from dumps, reproducible in `.tmp/dumps/`): all symbol counts,
SONAMEs, NEEDED lists, absence of libcamera symbol versioning, vtable
presence/sizes for Object/Camera/CameraManager/CameraConfiguration, control-ID
BSS symbol sizes, the 82-symbol libcamerasrc requirement set, `B5cxx11` tag
count (77), version 0.8.0.

Assumed/unverified: everything in §9.

## 8. Deliverables checklist

- [x] `.tmp/` artifacts: 3 `.deb`s, extracted libs+headers, raw dumps
      (gitignored; never committed).
- [x] This doc: catalog + gap analysis + design + milestone plan.
- [x] Skeleton drafts: code sketches in §5.3 (uncompiled, marked UNVERIFIED).
- [x] Final report with assumption list (delivered with the commit).
- [ ] Parent: verify drafts, decide crate-vs-extend + consumer target,
      update the brief with findings, decide landing.

## 9. ASSUMPTION LIST (mandatory — nothing here was compiled or tested)

1. **No compilation anywhere.** All C++/Rust sketches in §5.3 are unverified;
   vtable slot orders were inferred from observed vtable *sizes* (0x28 =
   offset-to-top + typeinfo + 3 fn ptrs) + header virtual declarations, not
   from disassembled slot contents.
2. **Version/URL inference:** pool URLs were listed live from
   `deb.debian.org/debian/pool/main/libc/libcamera/` (directory listing
   fetched 2026-12-20); the suite each `.deb` belongs to (stable/testing) was
   **not** verified — 0.8.0-4 was chosen as the newest non-`~bpo` version in
   the pool. The git.linuxtv.org upstream URL in §1 is from prior knowledge,
   **not verified** by this agent.
3. **Arch-independence assumption:** symbol tables/vtable sizes are treated
   as arch-independent for catalog purposes (true for Itanium ABI names and
   the counts used here); actual pointer sizes/slot bytes assume aarch64
   LP64 (the dumped lib is aarch64).
4. **libcamerasrc = representative client:** the 82-symbol set is one
   client's needs; other clients (raw apps, other GStreamer elements) will
   reference more of the public surface. The catalog (§3.2) covers the public
   API, but per-client gaps beyond libcamerasrc are unmeasured.
5. **`ControlId`/`ControlInfoMap` internals** (how ids are hashed/compared,
   exact `ControlId` field layout beyond the 0xb8 BSS size) were not decoded
   from the binary — only their existence, sizes, and linkage.
6. **Itanium-ABI equivalence of clang/libc++ output:** assumed that clang
   (Termux) emits the same mangling/vtable layout as GCC for the declared
   classes (standard Itanium ABI behavior); **not verified by building**.
7. **rscam limitations** (no controls, no EXPBUF): from rscam's public API
   surface as used in `cam-hal-linux`; the crate version in `Cargo.lock` was
   not audited for newer capabilities.
8. **softisp file:line references** in §4 are from base `2bf50fe5` and will
   drift on rebase.
9. **Licensing conclusion** (§4.3) is an engineering posture, not legal
   advice.
10. **The `libcamera-ipa` crate** (existing, workspace member) was read but
    not built/tested; its claimed C-ABI structs (e.g. `IPAModuleInfo` layout)
    were not cross-checked against real libcamera IPA headers — if milestone
    work ever touches IPA, re-verify.
11. **`IoBacking::Device` ≡ dma-buf fd** equivalence with libcamera
    `FrameBuffer::Plane` fds assumed at the semantic level; actual
    interop (exporting V4L2 buffers as dma-buf to the GPU path) untested.