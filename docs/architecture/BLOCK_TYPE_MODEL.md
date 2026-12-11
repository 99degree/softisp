# Block type model: research idea

## What exists today

- `IspBlock` is an open, object-safe trait (`cam-rust/cam-isp/src/pipeline/types.rs`)
  with ~70 implementations in `blocks/`.
- `custom_op_types()` returns one custom ONNX op name per emitted node
  (metadata only in primitive mode).
- `IspFusionPatterns` (`pipeline/fusion_patterns.rs`) encodes the current
  "compatible blocks" knowledge as string sequences of block ids mapped to a
  fused op name:

  ```rust
  ["normalize", "blc", "cfa"]          => Some("isp.unpack_packed")
  ["cfa", "demosaic_ccm"]              => Some("isp.demosaic_ccm")
  ["sharpen", "bilateral"]             => Some("isp.ee")
  ["ee", "tone"]                      => Some("isp.tone")
  ["warp", "gamma"]                   => Some("isp.gamma")
  ```

- `frame_tensor()` / `input_source()` wire blocks by explicit string names.
- `BlockOpsetMode` (`Primitive` / `Custom` / `MnnIspMin`) says how a block emits.

## Problem

1. A block never declares the **interface** it provides. That knowledge lives
   in `IspFusionPatterns` as id strings, duplicated from the blocks themselves.
2. A fused block does not state which primitive stages it replaces, so
   equivalence (fused vs primitive chain) cannot be checked mechanically.
3. Different algorithms with the same interface are indistinguishable:
   `DemosaicBlock`, `DemosaicInterpBlock`, `BayerDemosaicBlock` and
   `FastDemosaicBlock` are all "demosaic" to a consumer.
4. A multi-function block is invisible: `DemosaicCcmBlock` is demosaic *and*
   CCM, `ToneBlock` is tone *and* gamma, the RAW head is unpack *and* normalize
   *and* CFA *and* BLC.
5. Tensor names are ad hoc, so substituting one block for another is unsafe.

## Proposed model

A **stage tag** describing the interface, not the implementation:

```rust
/// Primitive ISP stage interface. A fused block returns every stage it
/// replaces. Metadata only: behaviour stays on `IspBlock`.
#[non_exhaustive]
pub enum BlockKind {
    RawInput, Unpack, Cast, Normalize, Cfa, Blc, BayerWb,
    Demosaic, Ccm, Tone, Gamma, Saturation, Ee, Fcs, Ldci,
    Sharpen, Vignetting, Bilateral, Colorspace, AutoContrast,
    Rotate, Display, StatsDownscale, ZoneStats, ChannelMeans,
    ToneStats, Histogram, Calibration, NoiseEstimate, Warp,
    Identity, Pipeline,
}

impl BlockKind {
    /// Stable lowercase name for logs and metadata.
    pub fn name(self) -> &'static str;
    /// Canonical frame tensor for this interface. A fused block's output is
    /// valid for a consumer wired against any alias of its kinds.
    pub fn tensor_alias(self) -> &'static str;
}

pub trait IspBlock {
    /// Stage interfaces this block provides. Empty = outside the taxonomy.
    fn kinds(&self) -> &'static [BlockKind] { &[] }
}
```

Examples:

| block | `kinds()` |
|---|---|
| `DemosaicBlock`, `DemosaicInterpBlock`, `BayerDemosaicBlock`, `FastDemosaicBlock` | `[Demosaic]` |
| `DemosaicCcmBlock` | `[Demosaic, Ccm]` |
| `ToneBlock` | `[Tone, Gamma]` |
| `EeBlock` | `[Ee]` |
| `NormalizeBlcUnpack32Cfa` | `[Unpack, Normalize, Cfa, Blc]` |
| `PipelineAllBlock` | every stage its mask enables |

Rules:

1. **Interface, not implementation.** Every demosaic algorithm is `Demosaic`.
2. **Fused blocks list every stage.** Order is the order of application.
3. **Tensor aliases are metadata.** `DemosaicCcmBlock` keeps its own
   `frame_tensor()`; the aliases let a consumer or a test refer to
   `demosaic`/`ccm` interfaces without knowing the concrete block.
4. **Behaviour stays on the trait.** `kinds()` must never replace `nodes()`
   dispatch; a central behavioural enum is explicitly out of scope.

## Subtypes: interface plus specialisation

A block can be a *general* stage and a *specialised* one at the same time. That
is how a consumer sees "a demosaic block chain" while the algorithm-specific
work stays in a subfunction block:

```
[ Demosaic ] -> [ DemosaicMalvar ]   // shared params/metadata + algo specifics
```

Model it in the same tag enum with a parent relation:

```rust
impl BlockKind {
    /// The general stage this tag specialises, if any.
    pub fn parent(self) -> Option<BlockKind>;
    /// True when `self` is `other` or a (transitive) subtype of it.
    pub fn is_a(self, other: BlockKind) -> bool;
}
```

Examples:

| block | `kinds()` |
|---|---|
| `DemosaicBlock` (Malvar) | `[Demosaic, DemosaicMalvar]` |
| `DemosaicInterpBlock` | `[Demosaic, DemosaicInterp]` |
| `BayerDemosaicBlock` | `[Demosaic, DemosaicEdge]` |
| `FastDemosaickBlock` | `[Demosaic, DemosaicFast]` |
| `DemosaicCcmBlock` | `[Demosaic, DemosaicEdge, Ccm]` |

Rules:

1. **Report the whole path.** A block lists its general interface and every
   subtype down to its concrete algorithm (`is_a` then works transitively).
2. **Shared handling goes on the interface.** Bayer phase, CFA layout, tensor
   aliases and common parameter validation belong to `Demosaic`; kernel
   choice, edge thresholds and algorithm-specific metadata belong to the
   subtype.
3. **Patterns match the interface.** `IspFusionPatterns` keeps matching
   `demosaic`; any subtype satisfies it.
4. **Subtypes are still metadata.** Dispatch stays on `IspBlock`; the tag set
   never becomes a match that decides behaviour.

## Better way: separate metadata from behaviour

The subtype hierarchy is good for *describing* a block, but it is the wrong
mechanism for *implementing* algorithm variation. Considered options:

| option | use for | assessment |
|---|---|---|
| Tag hierarchy (`BlockKind` + `parent`) | interface metadata | best fit: cheap, serialisable, no behaviour, matches the C-enum intuition |
| Trait hierarchy (`DemosaicMalvar: Demosaic`) | behaviour | compiler-checked shared code, but 70 traits and `dyn` upcasting make the engine side awkward |
| Strategy object (`DemosaicBlock { algo: Box<dyn DemosaicAlgo> }`) | behaviour | good when algorithms differ in graph structure; one vtable hop |
| Algorithm enum parameter (`DemosaicBlock { algo: DemosaicAlgo }`) | behaviour | simplest when algorithms differ only in kernels/params; no vtable |
| Generic block (`DemosaicBlock<A: DemosaicAlgo>`) | behaviour | zero-cost but a new monomorphised type per algorithm; awkward behind `dyn IspBlock` |

Recommendation:

1. **Keep the tag hierarchy for metadata only** - `kinds()`, tensor aliases,
   fusion-pattern validation, diagnostics. A block reports the interface and
   optional specialisation; nothing dispatches on it.
2. **Use a strategy (trait object or enum) for the algorithm**, owned by the
   general block. Shared Bayer/CFA/parameter/metadata handling stays in the
   `Demosaic` block; the strategy supplies the kernel and algorithm-specific
   nodes.
3. **Represent the hierarchy as a bitmask** when the tag list grows:
   `BlockKind` carries a `u64` mask including its ancestors, so
   `is_a(other)` is `self.mask & other.bit != 0` with no parent-table walk.

That gives the user's model its descriptive power (a demosaic chain "looks
like" a general demosaic block plus a subfunction) without turning the enum
into a behavioural god type or multiplying block types per algorithm.

## How it connects the existing pieces

```
custom_op_types()  : per graph node   (ONNX level)
kinds()            : per block         (ISP stage level)
IspFusionPatterns  : sequence of ids  (should become a set/subsequence match over kinds)
frame_tensor()     : concrete tensor  (wiring)
tensor_alias()     : interface tensor (substitution, metadata)
```

`IspFusionPatterns::match_fused` can be validated against the tag model: a
pattern is only valid if every fused block's `kinds()` is a superset of the
primitive pattern's kinds. That turns an ad-hoc table into a checked invariant.

## Invariants to test

1. Every fused block's kinds ⊇ the kinds of each primitive sequence it
   replaces (`IspFusionPatterns`).
2. For each profile, the multiset of kinds in the fused chain equals the
   multiset in the primitive chain (modulo stages deliberately elided).
3. Alias uniqueness: no two different `BlockKind`s share a `tensor_alias()`.
4. A consumer wired to an alias resolves against any producer whose kinds
   contain that alias.

## Open questions

- Is `Cast` its own kind or part of `Unpack`? (The fused 32-bit head casts
  while unpacking.)
- Should `kinds()` return a bitset (`BlockKindSet`) for cheap set operations
  instead of a slice?
- Do `IdentityBlock` bridges count as `Identity` or as nothing?
- Should tensor aliases be the primitive blocks' real namespaces
  (`DemosaicBlock/frame`) or neutral interface names (`demosaic/frame`)?

## Plan

| ID | Item | Status | Acceptance |
|---|---|---|---|
| B1 | Add `BlockKind` + `kinds()` default + `name()` | done | compiles; default empty; no behaviour change |
| B2 | Tag the demosaic family with subtypes (`Demosaic` + `Conv`/`Bilinear`/`Binning`/`Mhc`/`Fast`) | done | every demosaic `is_a(Demosaic)`; `DemosaicCcm` also `Ccm` |
| B3 | Tag tone/gamma, EE, saturation, display | done | `ToneBlock` = `[Tone, Gamma]`; EE, saturation, display tagged |
| B4 | Tag the RAW head family and primitives (unpack/normalize/cfa/blc) | done | fused head ⊇ primitives (tested) |
| B5 | Tag stats blocks and calibration | done | stats + calibration tagged |
| B6 | Add `tensor_alias()` and the alias-uniqueness test | done | invariant 3; `GraphComposer::resolve_aliases` rewrites alias inputs to the concrete producer (see B12 for making it survive wiring) |
| B7 | Validate `IspFusionPatterns` against `kinds()` | todo | invariant 1; invalid pattern fails a test |
| B8 | Tag remaining blocks; make the list exhaustive via a test | done | every block in the LITE/MED/HEAVY/FUSED profile chains is classified (tested) |
| B9 | Optional `BlockKindSet` bitset if set operations become hot | todo | profile first |
| B12 | Resolve aliases inside `wire_blocks` (not before it) | todo | a consumer wired to `ccm/frame` follows the earlier fused producer, not its immediate predecessor |
| B10 | Extract shared demosaic param/metadata handling into the general block; algorithm specifics into a strategy | todo | no duplicated bayer/CFA handling across demosaic blocks |
| B11 | Evaluate the algorithm strategy as a trait object vs an enum for each family (demosaic, tone, ee) | todo | one documented choice per family |

All of B1-B8 are metadata additions: the ONNX graph and runtime behaviour must
not change. Verify with `./build.sh test` plus the graph-composition tests.
