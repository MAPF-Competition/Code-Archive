//! OPOCH kernel CLI.
//!
//! Per `docs/implementation/phase0.md` §0M, §0N. Phase 0 commit 6 ships
//! three subcommands operating on canonical-bytes files:
//!
//! - `kernel hash <file> [--kind <packet|semantics|substrate|witness|receipt>]`
//!   prints the domain-separated hash in lowercase hex.
//! - `kernel inspect <file>` decodes the canonical bytes and prints a
//!   debug projection (NOT canonical — display only).
//! - `kernel verify <file>` runs `assert_canonical` (decode + re-encode +
//!   byte compare) and exits 0 on success.
//!
//! Inputs are *already-canonical* bytes (e.g. the output of
//! `PacketEnvelope::canonical_bytes` or any other `CanonicalEncode`
//! implementor). Phase 0 deliberately omits a JSON-input "canon" command
//! because raw JSON has no canonicalization story; the input format is
//! the canonical wire form itself, byte-stable across machines and
//! revisions.

use std::path::PathBuf;
use std::process::ExitCode;

use clap::{Parser, Subcommand, ValueEnum};
use kernel_core::canonical::{
    assert_canonical, decode_cvalue, encode_cvalue, CValue, CanonicalEncode,
};
use kernel_core::hash::{
    hash_packet, hash_receipt, hash_semantics, hash_substrate, hash_witness, ActionId,
};
use kernel_core::packet::PacketEnvelope;
use kernel_core::receipt::{ReceiptEnvelope, VerifierManifest};
use kernel_core::replay::{build_replay_receipt, ActionStreamWitness, ReplayEngine};
use kernel_core::toy::{CounterStep, CounterWorld, CounterWorldConfig, COUNTER_WORLD_DOMAIN};

#[derive(Parser)]
#[command(name = "kernel", version, about = "OPOCH kernel CLI")]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Print the domain-separated hash of a canonical-bytes file.
    Hash {
        /// Hash domain (selects the prefix per phase0.md §0B).
        #[arg(long, value_enum, default_value_t = HashKind::Packet)]
        kind: HashKind,
        /// Path to the canonical bytes file.
        input: PathBuf,
    },
    /// Decode and pretty-print canonical bytes (display only — NOT canonical).
    Inspect {
        /// Path to the canonical bytes file.
        input: PathBuf,
    },
    /// Verify that a file contains canonical bytes (decode + re-encode +
    /// byte compare).
    Verify {
        /// Path to the canonical bytes file.
        input: PathBuf,
    },
    /// Replay a witness against a packet and emit a receipt.
    /// Currently supports `domain == "counter_world"` only; Phase 4 adds
    /// the MAPF/LoRR adapter.
    Replay {
        /// Path to the canonical packet bytes.
        #[arg(long)]
        packet: PathBuf,
        /// Path to the canonical witness bytes.
        #[arg(long)]
        witness: PathBuf,
        /// Output path for the canonical receipt bytes.
        #[arg(long)]
        output: PathBuf,
    },
    /// Generate canonical packet / witness bytes for the toy CounterWorld
    /// (phase1.md §1I + §1K).
    Toy {
        #[command(subcommand)]
        op: ToyCmd,
    },
    /// Build, inspect, or receipt a CounterWorld closure substrate
    /// (phase2.md §16).
    Closure {
        #[command(subcommand)]
        op: ClosureCmd,
    },
    /// Compute and emit a tiny information-matrix fixture
    /// (phase2.md §13 / §16).
    InfoMatrix {
        #[command(subcommand)]
        op: InfoMatrixCmd,
    },
}

#[derive(Subcommand)]
enum ToyCmd {
    /// CounterWorld toy: generate packet or witness canonical bytes.
    Counter {
        #[command(subcommand)]
        op: ToyCounterCmd,
    },
}

#[derive(Subcommand)]
enum ToyCounterCmd {
    /// Generate canonical bytes for a CounterWorld packet envelope.
    Packet {
        #[arg(long, default_value_t = 5)]
        n: u64,
        #[arg(long, default_value_t = 3)]
        target: i64,
        #[arg(long, default_value_t = 5)]
        bound: u64,
        #[arg(long)]
        output: PathBuf,
    },
    /// Generate canonical bytes for a CounterWorld witness from a comma-
    /// separated step list (e.g. `Inc,Inc,Stay`).
    Witness {
        #[arg(long)]
        actions: String,
        #[arg(long)]
        output: PathBuf,
    },
}

#[derive(Subcommand)]
enum ClosureCmd {
    /// Build a CounterWorld closure substrate to canonical bytes.
    /// (Real `closure build` accepts a packet file; pending packet-
    /// decoder support, this 2F variant takes the same args as `toy
    /// counter packet` plus `--max-depth` and emits the substrate
    /// canonical bytes directly.)
    Build {
        #[arg(long, default_value_t = 5)]
        n: u64,
        #[arg(long, default_value_t = 3)]
        target: i64,
        #[arg(long, default_value_t = 5)]
        bound: u64,
        #[arg(long, default_value_t = 5)]
        max_depth: u64,
        #[arg(long)]
        output: PathBuf,
    },
    /// Compute and emit the SubstrateBuildReceipt for a CounterWorld
    /// closure (built fresh from the same args). Useful for verifying
    /// receipt determinism and inspecting check outcomes.
    Receipt {
        #[arg(long, default_value_t = 5)]
        n: u64,
        #[arg(long, default_value_t = 3)]
        target: i64,
        #[arg(long, default_value_t = 5)]
        bound: u64,
        #[arg(long, default_value_t = 5)]
        max_depth: u64,
        #[arg(long)]
        output: PathBuf,
    },
}

#[derive(Subcommand)]
enum InfoMatrixCmd {
    /// Build a tiny information-matrix fixture (single_bit / xor2 /
    /// xor4 / projector) and emit its canonical bytes (or projector
    /// idempotence dimension for `projector`).
    Fixture {
        #[arg(long, value_enum)]
        name: FixtureName,
        #[arg(long)]
        output: Option<PathBuf>,
    },
}

#[derive(Copy, Clone, Debug, ValueEnum)]
enum FixtureName {
    SingleBit,
    Xor2,
    Xor4,
    Projector,
}

#[derive(Copy, Clone, Debug, ValueEnum)]
enum HashKind {
    Packet,
    Semantics,
    Substrate,
    Witness,
    Receipt,
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    match run(cli) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("kernel: error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn run(cli: Cli) -> Result<(), Box<dyn std::error::Error>> {
    match cli.cmd {
        Cmd::Hash { kind, input } => {
            let bytes = std::fs::read(&input)?;
            let h = match kind {
                HashKind::Packet => hash_packet(&bytes),
                HashKind::Semantics => hash_semantics(&bytes),
                HashKind::Substrate => hash_substrate(&bytes),
                HashKind::Witness => hash_witness(&bytes),
                HashKind::Receipt => hash_receipt(&bytes),
            };
            println!("{}", h);
            Ok(())
        }
        Cmd::Inspect { input } => {
            let bytes = std::fs::read(&input)?;
            let v = decode_cvalue(&bytes)?;
            println!("{}", debug_print(&v, 0));
            Ok(())
        }
        Cmd::Verify { input } => {
            let bytes = std::fs::read(&input)?;
            assert_canonical(&bytes)?;
            println!("canonical: OK ({} bytes)", bytes.len());
            Ok(())
        }
        Cmd::Replay {
            packet,
            witness,
            output,
        } => run_replay(&packet, &witness, &output),
        Cmd::Toy { op } => match op {
            ToyCmd::Counter { op } => match op {
                ToyCounterCmd::Packet {
                    n,
                    target,
                    bound,
                    output,
                } => run_toy_counter_packet(n, target, bound, &output),
                ToyCounterCmd::Witness { actions, output } => {
                    run_toy_counter_witness(&actions, &output)
                }
            },
        },
        Cmd::Closure { op } => match op {
            ClosureCmd::Build {
                n,
                target,
                bound,
                max_depth,
                output,
            } => run_closure_build(n, target, bound, max_depth, &output),
            ClosureCmd::Receipt {
                n,
                target,
                bound,
                max_depth,
                output,
            } => run_closure_receipt(n, target, bound, max_depth, &output),
        },
        Cmd::InfoMatrix { op } => match op {
            InfoMatrixCmd::Fixture { name, output } => {
                run_info_matrix_fixture(name, output.as_deref())
            }
        },
    }
}

// ---------------------------------------------------------------------------
// Toy CounterWorld subcommand handlers
// ---------------------------------------------------------------------------

fn run_toy_counter_packet(
    n: u64,
    target: i64,
    bound: u64,
    output: &std::path::Path,
) -> Result<(), Box<dyn std::error::Error>> {
    let cfg = CounterWorldConfig { n, target, bound };
    let pkt = CounterWorld::new(cfg);
    let envelope = pkt.to_envelope();
    let bytes = envelope.canonical_bytes()?;
    std::fs::write(output, &bytes)?;
    println!(
        "wrote {} bytes; packet_id = {}",
        bytes.len(),
        pkt.packet_id()
    );
    Ok(())
}

fn run_toy_counter_witness(
    actions: &str,
    output: &std::path::Path,
) -> Result<(), Box<dyn std::error::Error>> {
    let mut steps = Vec::new();
    for token in actions.split(',') {
        let s = token.trim();
        if s.is_empty() {
            continue;
        }
        let step = CounterStep::parse(s).ok_or_else(|| {
            format!(
                "unknown CounterStep `{}`; valid: Inc, Dec, Stay (case-insensitive)",
                s
            )
        })?;
        steps.push(step);
    }
    // Build a CounterWorld solely to obtain its action_schema_id.
    let pkt = CounterWorld::new(CounterWorldConfig {
        n: 1,
        target: 0,
        bound: 0,
    });
    let witness = pkt.witness_from_steps(steps);
    let bytes = witness.canonical_bytes()?;
    std::fs::write(output, &bytes)?;
    println!(
        "wrote {} bytes; witness_id = {}",
        bytes.len(),
        witness.witness_id()?
    );
    Ok(())
}

// ---------------------------------------------------------------------------
// Replay subcommand handler
// ---------------------------------------------------------------------------

fn run_replay(
    packet_path: &std::path::Path,
    witness_path: &std::path::Path,
    output_path: &std::path::Path,
) -> Result<(), Box<dyn std::error::Error>> {
    let packet_bytes = std::fs::read(packet_path)?;
    let envelope_value = decode_cvalue(&packet_bytes)?;
    let envelope = decode_packet_envelope(&envelope_value)?;

    if envelope.domain != COUNTER_WORLD_DOMAIN {
        return Err(format!(
            "kernel replay: domain `{}` not supported in Phase 1 (only `counter_world`); MAPF/LoRR adapter lands in Phase 4",
            envelope.domain
        )
        .into());
    }

    let pkt = CounterWorld::from_envelope(&envelope)
        .ok_or("kernel replay: failed to reconstruct CounterWorld from envelope domain_payload")?;

    let witness_bytes = std::fs::read(witness_path)?;
    let witness_value = decode_cvalue(&witness_bytes)?;
    let steps = decode_counter_witness_steps(&witness_value)?;
    let witness: ActionStreamWitness<CounterStep> = pkt.witness_from_steps(steps);

    let payload = ReplayEngine::new().replay(&pkt, &witness)?;

    let verifier_id = VerifierManifest {
        verifier_name: "kernel-cli".into(),
        verifier_version: env!("CARGO_PKG_VERSION").into(),
        git_commit: None,
        build_profile: "cli".into(),
        source_hash: kernel_core::hash::Hash256::new([0xEE; 32]),
        supported_receipt_versions: vec!["0.1.0".into()],
    }
    .id()?;

    let receipt: ReceiptEnvelope = build_replay_receipt(
        pkt.packet_id(),
        pkt.semantics_id(),
        witness.witness_id()?,
        verifier_id,
        &payload,
    )?;
    let receipt_bytes = receipt.canonical_bytes()?;
    std::fs::write(output_path, &receipt_bytes)?;

    println!(
        "replay: status={} step_count={} goal={} score={:?}",
        receipt.status.as_str(),
        payload.step_count,
        payload.goal_value,
        payload.score_value
    );
    println!("wrote {} bytes", receipt_bytes.len());
    Ok(())
}

// ---------------------------------------------------------------------------
// Decoding helpers (CValue -> typed envelope / witness step list)
// ---------------------------------------------------------------------------

fn decode_packet_envelope(v: &CValue) -> Result<PacketEnvelope, Box<dyn std::error::Error>> {
    // Walking a CValue back into a typed PacketEnvelope is tedious. Phase 1
    // commit 5 only needs the parts the toy replay path consumes: domain,
    // domain_payload (so CounterWorld::from_envelope can run). Re-encode
    // and re-decode the CValue to assert canonical form, then pull just
    // the fields we need.
    let _ = encode_cvalue(v)?; // canonical re-check
    let CValue::Struct { type_name, fields } = v else {
        return Err("not a Struct".into());
    };
    if type_name != "PacketEnvelope" {
        return Err(format!("expected PacketEnvelope, got {type_name}").into());
    }
    let mut domain = String::new();
    let mut domain_payload = CValue::Null;
    for (k, val) in fields {
        match k.as_str() {
            "domain" => {
                if let CValue::Text(s) = val {
                    domain = s.clone();
                }
            }
            "domain_payload" => {
                domain_payload = val.clone();
            }
            _ => {}
        }
    }
    // Build a minimal PacketEnvelope shell — only `domain` and
    // `domain_payload` are read by `CounterWorld::from_envelope`. The rest
    // we leave as defaults; they're not consulted by the toy replay path.
    Ok(PacketEnvelope {
        schema_version: String::new(),
        domain,
        instance_id: String::new(),
        source_manifest: kernel_core::packet::SourceManifest::default(),
        semantics_manifest: kernel_core::packet::SemanticsManifest {
            state_schema_hash: kernel_core::hash::Hash256::new([0; 32]),
            action_schema_hash: kernel_core::hash::Hash256::new([0; 32]),
            transition_semantics_hash: kernel_core::hash::Hash256::new([0; 32]),
            legality_semantics_hash: kernel_core::hash::Hash256::new([0; 32]),
            goal_semantics_hash: kernel_core::hash::Hash256::new([0; 32]),
            score_semantics_hash: kernel_core::hash::Hash256::new([0; 32]),
            replay_semantics_hash: kernel_core::hash::Hash256::new([0; 32]),
        },
        primitive_manifest: kernel_core::semantics::PrimitiveRegistry::default(),
        goal_manifest: kernel_core::packet::GoalManifest {
            goal_id: String::new(),
            primitive_refs: vec![],
            expression_hash: kernel_core::hash::Hash256::new([0; 32]),
        },
        score_manifest: kernel_core::packet::ScoreManifest {
            score_id: String::new(),
            primitive_refs: vec![],
            objective_sense: kernel_core::packet::ObjectiveSense::Maximize,
            expression_hash: kernel_core::hash::Hash256::new([0; 32]),
            tie_break_policy: kernel_core::packet::TieBreakPolicy::lex_min(),
        },
        bound_manifest: kernel_core::packet::BoundManifest::default(),
        domain_payload,
        canonicalization_policy: kernel_core::packet::CanonicalizationPolicy::defaults(),
    })
}

fn decode_counter_witness_steps(
    v: &CValue,
) -> Result<Vec<CounterStep>, Box<dyn std::error::Error>> {
    let CValue::Struct { type_name, fields } = v else {
        return Err("witness not a Struct".into());
    };
    if type_name != "ActionStreamWitness" {
        return Err(format!("expected ActionStreamWitness, got {type_name}").into());
    }
    let mut steps_value = None;
    for (k, val) in fields {
        if k == "steps" {
            steps_value = Some(val);
        }
    }
    let steps_list = steps_value.ok_or("witness missing steps field")?;
    let CValue::List(items) = steps_list else {
        return Err("witness.steps is not a List".into());
    };
    let mut out = Vec::with_capacity(items.len());
    for it in items {
        let CValue::Struct { type_name, fields } = it else {
            return Err("step is not a Struct".into());
        };
        if type_name != "CounterStep" {
            return Err(format!("expected CounterStep, got {type_name}").into());
        }
        for (k, val) in fields {
            if k == "kind" {
                if let CValue::Text(s) = val {
                    let step = match s.as_str() {
                        "inc" => CounterStep::Inc,
                        "dec" => CounterStep::Dec,
                        "stay" => CounterStep::Stay,
                        other => return Err(format!("unknown step kind `{other}`").into()),
                    };
                    out.push(step);
                }
            }
        }
    }
    Ok(out)
}

#[allow(dead_code)]
fn _unused_action_id() -> ActionId {
    ActionId::from_canonical_bytes(b"")
}

fn debug_print(v: &CValue, indent: usize) -> String {
    let pad = "  ".repeat(indent);
    match v {
        CValue::Null => format!("{pad}null"),
        CValue::Bool(b) => format!("{pad}{b}"),
        CValue::U64(n) => format!("{pad}u64({n})"),
        CValue::I64(n) => format!("{pad}i64({n})"),
        CValue::Bytes(b) => format!("{pad}bytes(len={}, head={:02x?})", b.len(), head(b, 8)),
        CValue::Text(s) => format!("{pad}\"{s}\""),
        CValue::List(items) => {
            let mut out = format!("{pad}list[\n");
            for it in items {
                out.push_str(&debug_print(it, indent + 1));
                out.push('\n');
            }
            out.push_str(&format!("{pad}]"));
            out
        }
        CValue::Map(entries) => {
            let mut out = format!("{pad}map{{\n");
            for (k, v) in entries {
                out.push_str(&format!(
                    "{}{} =>\n",
                    "  ".repeat(indent + 1),
                    debug_print_inline(k)
                ));
                out.push_str(&debug_print(v, indent + 2));
                out.push('\n');
            }
            out.push_str(&format!("{pad}}}"));
            out
        }
        CValue::Struct { type_name, fields } => {
            let mut out = format!("{pad}{type_name}{{\n");
            for (name, val) in fields {
                out.push_str(&format!("{}{}:\n", "  ".repeat(indent + 1), name));
                out.push_str(&debug_print(val, indent + 2));
                out.push('\n');
            }
            out.push_str(&format!("{pad}}}"));
            out
        }
    }
}

fn debug_print_inline(v: &CValue) -> String {
    match v {
        CValue::Null => "null".into(),
        CValue::Bool(b) => format!("{b}"),
        CValue::U64(n) => format!("u64({n})"),
        CValue::I64(n) => format!("i64({n})"),
        CValue::Text(s) => format!("\"{s}\""),
        CValue::Bytes(b) => format!("bytes(len={})", b.len()),
        CValue::List(_) | CValue::Map(_) | CValue::Struct { .. } => "<nested>".into(),
    }
}

fn head(b: &[u8], n: usize) -> &[u8] {
    &b[..b.len().min(n)]
}

// ---------------------------------------------------------------------------
// Phase 2F: closure + info-matrix subcommands (phase2.md §16)
// ---------------------------------------------------------------------------

fn run_closure_build(
    n: u64,
    target: i64,
    bound: u64,
    max_depth: u64,
    output: &std::path::Path,
) -> Result<(), Box<dyn std::error::Error>> {
    use kernel_core::closure::ClosureCompiler;
    use kernel_core::toy::{CounterClosureAdapter, CounterWorldConfig};

    let cfg = CounterWorldConfig { n, target, bound };
    let world = CounterWorld::new(cfg);
    let adapter = CounterClosureAdapter::from_world(&world);
    let input = adapter.build_input(world.packet_id(), world.semantics_id(), max_depth);
    let substrate = ClosureCompiler::compile(input, &adapter)?;
    let bytes = substrate.canonical_bytes()?;
    std::fs::write(output, &bytes)?;
    println!(
        "wrote {} bytes; substrate_id = {}; status = {}; predicates = {}",
        bytes.len(),
        substrate.substrate_hash,
        substrate.status.as_str(),
        substrate.predicates.len()
    );
    Ok(())
}

fn run_closure_receipt(
    n: u64,
    target: i64,
    bound: u64,
    max_depth: u64,
    output: &std::path::Path,
) -> Result<(), Box<dyn std::error::Error>> {
    use kernel_core::closure::{ClosureCompiler, SubstrateBuildReceipt};
    use kernel_core::toy::{CounterClosureAdapter, CounterWorldConfig};

    let cfg = CounterWorldConfig { n, target, bound };
    let world = CounterWorld::new(cfg);
    let adapter = CounterClosureAdapter::from_world(&world);
    let input = adapter.build_input(world.packet_id(), world.semantics_id(), max_depth);
    let substrate = ClosureCompiler::compile(input, &adapter)?;
    let receipt = SubstrateBuildReceipt::build(&substrate);
    receipt.verify(&substrate)?;
    let bytes = receipt.canonical_bytes()?;
    std::fs::write(output, &bytes)?;
    let passed = receipt.checks.iter().filter(|c| c.passed).count();
    println!(
        "wrote {} bytes; substrate_id = {}; checks {} / {} passed",
        bytes.len(),
        receipt.substrate_id,
        passed,
        receipt.checks.len()
    );
    Ok(())
}

fn run_info_matrix_fixture(
    name: FixtureName,
    output: Option<&std::path::Path>,
) -> Result<(), Box<dyn std::error::Error>> {
    use kernel_core::info_matrix::{
        single_bit_view, verify_projector_idempotence, xor2_view, xor4_view,
    };
    match name {
        FixtureName::SingleBit => {
            let view = single_bit_view()?;
            view.verify_relation_consistency()?;
            emit_view(&view, output, "single_bit")
        }
        FixtureName::Xor2 => {
            let view = xor2_view()?;
            view.verify_relation_consistency()?;
            emit_view(&view, output, "xor2")
        }
        FixtureName::Xor4 => {
            let view = xor4_view()?;
            view.verify_relation_consistency()?;
            emit_view(&view, output, "xor4")
        }
        FixtureName::Projector => {
            // Verify M² = N · M for a few sign rows; print the
            // verified dimensions.
            for row in [
                vec![1i8, -1],
                vec![1, -1, 1, -1],
                vec![1, 1, -1, -1, 1, -1, -1, 1],
                vec![1; 16],
            ] {
                let n = verify_projector_idempotence(&row)?;
                println!("projector idempotence: N = {n} (verified)");
            }
            Ok(())
        }
    }
}

fn emit_view(
    view: &kernel_core::info_matrix::FiniteInfoMatrixView,
    output: Option<&std::path::Path>,
    label: &str,
) -> Result<(), Box<dyn std::error::Error>> {
    let bytes = view.canonical_bytes()?;
    println!(
        "fixture `{label}`: {} closed_support entries, {} coefficients, {} relation pairs",
        view.closed_support.len(),
        view.coefficients.len(),
        view.relation_pairs_to_check.len()
    );
    if let Some(path) = output {
        std::fs::write(path, &bytes)?;
        println!("wrote {} bytes to {}", bytes.len(), path.display());
    }
    Ok(())
}
