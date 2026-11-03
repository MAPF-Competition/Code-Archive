# OPOCH Kernel

A deterministic kernel that **decodes** answers to code-ready problems by
exposing each packet's own goal-closed transition algebra and reading the
canonical optimum out of it. First target domain: warehouse MAPF/LoRR
(the LoRR 2024 benchmark, 10,000 robots over 5,000 ticks).

The kernel does not search. It compiles a packet
`Π = (S, A, F, Legal, G, Score, B)` into its closure substrate
`Σ_Π = μT_G`, then either walks prefixes with the local forcing operator
(replay-and-isolation mode) or solves the constructive form
`lexmin argmax cᵀx` over its time-expanded resource ILP
(optimization-substrate mode). Every output carries a deterministic
receipt with a `ReplayPASS` half (re-run the witness in the original
semantics) and a `DualPASS` half (cut/dual upper-bound certificate).

For the design spec, see `docs/anchors/` (math + engineering anchors).
For the LoRR-specific formulation, see `docs/lorr/`. For the
implementation plan, see `CLAUDE.md` §6 and `docs/implementation/`.

## Status

| Phase | Status   | What                                                                  |
|------:|----------|-----------------------------------------------------------------------|
| 0     | complete | canonical bytes, hashes, packet/receipt envelopes, witnesses, Walsh   |
| 1     | next     | generic `Packet` trait + toy finite transition system                 |
| 2     |          | closure algebra skeleton (`μT_G`)                                     |
| 3     |          | local forcing operator `K`                                            |
| 4     |          | MAPF/LoRR substrate adapter (lift simulator port; time-expanded ILP)  |
| 5     |          | ReplayPASS + DualPASS verification                                    |
| 6     |          | full Walsh compliance (Hadamard residual = 0 in receipts)             |

Phase 0 landed in 6 commits; **122 tests passing** across 8 integration suites.

## Quick start

### Prerequisites
- Rust toolchain (stable, edition 2021)

### Build, test, lint

```bash
# Build the workspace (kernel-core lib + kernel-cli binary).
cargo build

# Run all 122 tests across canonical / hash / packet / receipt /
# witness / walsh / acceptance / cli suites.
cargo test

# Treat clippy warnings as errors (matches CI gate).
cargo clippy --all-targets -- -D warnings

# Verify formatting.
cargo fmt -- --check
```

Run a specific suite:

```bash
cargo test --test acceptance      # the §0P gates
cargo test --test walsh           # Walsh verifier + XOR4 fixture
cargo test -p kernel-cli          # end-to-end CLI tests
```

### CLI

The `kernel` binary operates on **canonical bytes files** (`.okp`)
produced by `CanonicalEncode::canonical_bytes()` on any envelope,
witness, or receipt:

```bash
# Print the domain-separated SHA-256 of a packet/receipt/etc.
cargo run -p kernel-cli -- hash --kind packet path/to/packet.okp
cargo run -p kernel-cli -- hash --kind receipt path/to/receipt.okp

# Decode and pretty-print canonical bytes (display-only projection;
# NOT canonical bytes).
cargo run -p kernel-cli -- inspect path/to/packet.okp

# Assert canonical-form integrity (decode + re-encode + byte compare).
cargo run -p kernel-cli -- verify path/to/packet.okp
```

Phase 0 deliberately omits a `canon` subcommand that converts JSON to
canonical bytes — the canonical wire form is the input format itself.
Test fixtures are produced from Rust helpers (see `crates/kernel-cli/tests/cli.rs`).

## Repository layout

```
docs/
  anchors/                math + engineering anchors (the design spec)
    00_math_anchor.md           universe-source-code framing
    01_math_anchor_addendum.md  completeness theorem
    02_engg_anchor.md           Packet trait, μT_G, receipts (the contract)
  lorr/                   warehouse MAPF/LoRR formulation
    00_problem_setup.md         warehouse_large benchmark facts
    01_problem_formulation.md   packet formulation under the anchor
    02_mapf_notes_anchor_faithful.md   μT_G + lifelong correction
    03_porting_handover_from_arc_agi3.md   what to lift from prior work
  implementation/         per-phase implementation briefs
crates/
  kernel-core/            the library
    src/
      canonical/                deterministic self-delimiting bytes (§0A)
      hash/                     SHA-256 + domain-separated typed IDs (§0B)
      packet/                   PacketEnvelope + sub-manifests + validation (§0C/D/F)
      receipt/                  ReceiptEnvelope + per-kind builders (§0E/F/G/I/J/K/L)
      witness/                  ActionStream / Assignment / Schedule / ModeCoefficients (§0H)
      walsh/                    finite Walsh-Hadamard verifier (§0K)
    tests/
      canonical.rs              §0A round-trip, rejection cases (29)
      hash.rs                   §0B determinism, domain separation, hex (21)
      packet.rs                 §0F validation rules (16)
      receipt.rs                §0E + per-kind receipts (14)
      witness.rs                §0H witness round-trips (7)
      walsh.rs                  §0K residual = 0 + XOR4 (16)
      acceptance.rs             §0P acceptance gate (11)
  kernel-cli/             the binary
    src/main.rs                 hash / inspect / verify subcommands
    tests/cli.rs                end-to-end CLI tests (8)
CLAUDE.md                 onboarding doc for AI instances working in this repo
```

## Architecture

Concentric layers; each layer has a single responsibility and depends
only on layers below.

```
┌─ kernel-cli (binary)
│
├─ receipt + walsh    deterministic claims about packets/witnesses
├─ packet + witness   typed envelopes for every problem shape
├─ hash               domain-separated content-addressable IDs
├─ canonical          deterministic byte format (the SD step)
└─ std                no float, no time, no host, no path
```

**Chain of custody.** Every kernel output traces back through the
same path:

```
raw code-ready packet
    → canonical bytes        (deterministic, byte-stable)
    → typed PacketId         (domain-separated SHA-256)
    → ReceiptEnvelope        (claims, checks, status, witness/substrate refs)
    → ReceiptId              (the verifiable token)
```

Witnesses, replay receipts, optimality receipts, and Walsh receipts all
flow through the same custody. Whether a future commit's code is talking
about *the same* packet, semantics, or witness is decidable by comparing
typed IDs.

**Universal compiler chain** (per `docs/anchors/02_engg_anchor.md` §5):

```
𝖴(q) = SD ∘ ActRestrict ∘ DepClose ∘ WalshCoeff ∘ GaugeFix ∘ SupportExtract(q)
```

Phase 0 implements `SD` (canonical bytes) and reserves the structural
slots for the other five ops. Phase 4 (MAPF/LoRR adapter) fills in the
domain-specialized substrate. Phase 6 wires up the Walsh decoder.

## Architectural decisions

Calls made during Phase 0 worth recording, with rationale.

### Canonical bytes (§0A)

- **No floats in `CValue`.** Float arithmetic is non-associative under
  different rounding modes; canonical hashes would drift across
  machines. Rationals (when needed) are encoded as exact integer
  numerators with explicit denominators.
- **Document prefix `OPOCH-KERNEL-CANONICAL-V0\0`.** Prevents accidental
  hash collisions across incompatible canonical formats.
- **Encoder validates Map / Struct invariants** (sorted by canonical key
  bytes / sorted by field name; unique). Errors on violation rather than
  auto-sorting — auto-sorting masks caller bugs.
- **`assert_canonical` catches form, not value drift.** A mid-envelope
  value-byte flip often produces different but still-canonical bytes.
  Content-addressable IDs (PacketId, ReceiptId, …) are the right
  discriminator for byte-level integrity. The acceptance §0P.7 test is
  framed accordingly.

### Hashes (§0B)

- **SHA-256 via `sha2` crate.** Standard, fast, widely audited.
- **Five-domain separation** (packet / semantics / substrate / witness /
  receipt). `VerifierId` reuses the semantics domain by design — a
  verifier *is* code-ready semantics (per §0L).
- **Typed-ID newtypes.** `PacketId(Hash256)`, `SemanticsId(Hash256)`, …
  are compile-time-distinct. No untyped `String` hashes in internal
  APIs.

### Packet envelope (§0C, §0D, §0F)

- **Goal and score must reference declared primitives.** `validate_packet`
  rejects opaque external callbacks. Per engg anchor §2 central rule:
  goal and score must live in the same primitive language as state and
  transition.
- **`window_start` alone does not bound a packet.** Only `horizon`,
  `max_steps`, `window_len`, `disclosure_limit` actually constrain size.
- **Validation collects all errors.** `validate_packet` returns
  `Result<(), Vec<PacketError>>` so callers see the full picture in one
  pass rather than fixing one error at a time.
- **Source manifest excludes machine state.** No absolute paths, no
  modification times, no user home directories. Files identified by
  content hash + byte length only.

### Receipts (§0E, §0F–§0L)

- **No wall-clock / hostname / absolute path in canonical bytes.**
  Enforced structurally: `CValue` has no such variants. Optional display
  metadata may exist on receipt envelopes but is excluded from
  `canonical_value()`.
- **Receipts reference packets, don't embed them.** `ReceiptEnvelope`
  carries `packet_id: PacketId`; the packet bytes are stored separately
  (e.g. as a sibling file). This avoids circular hashing and keeps
  receipts compact.
- **`canonical_bytes()` returns `Result`.** Deviates from `phase0.md`'s
  draft signature (`Vec<u8>`). Encoding can fail if a `canonical_value()`
  implementation produces an invalid CValue (e.g. an unsorted Map);
  returning `Result` surfaces that as an error at the call site rather
  than panicking inside a trait default impl.
- **Receipt status is enum, not bool.** `Pass / Fail / Error / Incomplete`
  distinguishes "we ran the check and it failed" from "we couldn't run
  the check" from "this is a partial result".

### Witnesses (§0H)

- **Four shapes correspond to engg anchor solver modes.**
  `ActionStream` (replay-and-isolation), `Assignment` (general
  optimization-substrate), `Schedule` (MAPF/LoRR-specific), `ModeCoefficients`
  (Walsh verification).
- **`AssignmentWitness` uses canonical Map.** Variable assignments are
  stored as `Vec<(String, CValue)>` and encoded as a `CValue::Map`. The
  encoder enforces sort + unique invariants — a `lex_min` tie-break
  policy at the data-structure level.

### Walsh verification (§0K)

- **`MAX_PHASE0_DEPTH = 8`** (vectors up to 256 entries). Larger depths
  need overflow analysis we defer until Phase 6 alongside the MAPF/LoRR
  Walsh integration.
- **`DyadicRational { numerator: i64, denom_log2: u32 }`, not general
  rational.** Finite Walsh coefficients of finite Boolean observables
  live in `2^{-n} ℤ`; this representation is exact, hashable, and
  forbid-floats-clean.
- **Iterative butterfly (fast Walsh-Hadamard transform).** `O(N log N)`,
  cross-checked at depths 0..=4 against a slow direct matrix
  implementation `H_n[r,c] = (-1)^popcount(r AND c)`.

### CLI (§0N)

- **clap 4 with derive macros.** Standard idiom; small dep footprint.
- **No JSON-input `canon` subcommand.** Raw JSON has no canonicalization
  story; the canonical wire form is the input format. Test fixtures are
  generated from Rust via `CanonicalEncode::canonical_bytes()`.
- **Three subcommands.** `hash` (domain-separated hex), `inspect`
  (display-only projection), `verify` (assert_canonical round-trip).

### What's deliberately deferred

- **Walsh for arbitrary depth.** Phase 6.
- **arc-agi3 simulator port.** Lifted only in Phase 4. Per
  `docs/lorr/03_porting_handover_from_arc_agi3.md` §6: the simulator
  port (`types.rs`, `parse.rs`, `engine.rs`, parity test, fixtures) is
  the only anchor-neutral asset; everything else from arc-agi3 is
  off-limits because it carries the superseded kernel architecture.
- **MAPF/LoRR adapter logic.** Phase 4. Phase 0 only declares the
  `Witness::Schedule` shape that the adapter will populate.
- **General `Rational`** beyond dyadic. Add if any phase needs it.

## What you cannot do

Hard prohibitions inherited from `CLAUDE.md` §4 (the Forbidden List).
Reading these before writing code prevents drift:

1. No derived quantity that is not a function of `Σ_Π` or `Q_{Π,G}`.
2. No hand-designed quotient — `Q_{Π,G}` emerges from the algebra.
3. No per-domain code inside `kernel-core`.
4. No opaque or heuristic receipts — every receipt carries replay +
   upper-bound certificates.
5. No "search heuristic" framing in doc comments. The kernel decodes;
   it does not compute.
6. No silent field-ordering or endianness dependencies.
7. No optimization claim without an upper-bound certificate.
8. Doc comments never say "compute the answer". They say "decode",
   "expose", "evaluate", "read out".

If a feature can't be expressed as a function of the closure substrate,
the substrate is incomplete — strengthen it. Sidecar heuristics are
forbidden.

## License

`MIT OR Apache-2.0` (workspace).
