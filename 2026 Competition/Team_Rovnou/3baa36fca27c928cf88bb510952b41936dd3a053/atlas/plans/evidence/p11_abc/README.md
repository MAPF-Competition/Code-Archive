# P11 — the sanctioned A/B/C, re-derivable from these files

**Run `bash verify.sh`.** It re-derives every number below from the archived artifacts:
it checks the manifest, reads each arm's identity back out of its own `[ATLAS:CONFIG]`
banner, regenerates the verdicts with the harness's own `scripts/ab_stats.py`, and audits
every arm log's supply ledger. Nothing here is transcribed.

The first version of this directory was a README **and nothing else** — I typed the numbers
in by hand and called it evidence. It was not evidence, it was a claim, and it was exactly
the failure I had spent the whole campaign catching elsewhere.

## What is here

| file | what it is |
|---|---|
| `<comparison>/ARMS.txt` | the exact env strings and `--expect` contracts of both arms |
| `<comparison>/ab.csv` | the harness's raw `seed,label,tasks` — the CSV does NOT record the arms, which is why ARMS.txt and the logs are archived beside it |
| `<comparison>/*.log` | every arm log (96), each carrying the `[ATLAS:CONFIG]` banner that proves which arm it is |
| `<comparison>/VERDICT.txt` | `ab_stats.py` output, regenerated from the CSV |
| `MANIFEST.sha256` | 130 artifacts |
| `COMMIT`, `HOST.txt` | the commit and the toolchain measured |

Host: the evaluation toolchain (Ubuntu 22.04, GCC 11.4.0). Harness: `scripts/ab_bench.sh`
(one binary, 6 registered delay seeds, BOTH arms `--expect`-verified). This is the only
admissible form of an effect claim (AGENTS.md).

## The three arms

    A   LORR_ATLAS_ORDER=off  LORR_ATLAS_HORIZON=2      the old shipped pair
    B   LORR_ATLAS_ORDER=on   LORR_ATLAS_HORIZON=2      the TPG, ALONE
    C   LORR_ATLAS_ORDER=on   (horizon derived = 4)     the TPG + the framework's own depth

## The decomposition — and it is not the claim I was about to register

| comparison | effect | verdict |
|---|---|---|
| A → B  (the TPG **alone**, both arms at depth 2) | mean +0.17, sd 8.38 | **NULL** — CI includes 0 |
| B → C  (depth 2 → 4, TPG on in **both**) | **+27.8%** | significant at 95% |
| A → C  (the pair) | **+27.5%** | significant at 95% |
| depth **without** the TPG | fulfill 1212 → 27 tasks | **destructive** |

**The TPG buys nothing by itself.** Every task of the effect comes from the DEPTH; the TPG
exists only to make that depth survivable. Ship both or ship neither. Without these three
arms I would have written "the TPG is worth +38%" into the ledger, and it would have been
false.

## C vs A, every map (6 seeds, both arms banner-verified)

| problem | mean(A−B) | effect | verdict |
|---|---|---|---|
| warehouse (fulfill) | −227.17 | **+80.2%** | A < B, significant at 95% |
| iron_mini | −23.33 | **+67.0%** | A < B, significant at 95% |
| room | −56.33 | **+51.3%** | A < B, significant at 95% |
| maze | −42.33 | **+43.5%** | A < B, significant at 95% |
| game (orz) | −122.17 | **+35.9%** | A < B, significant at 95% |
| random | −168.33 | **+27.5%** | A < B, significant at 95% |

Every CI excludes zero, on small maps and big alike. All 96 arm logs close their supply
ledger (eq1 = eq2 = 1) with zero schedule and planner errors and a clean deadline.

## What the verifier caught, that I did not

The first archive of this directory silently included **two month-old, root-owned log files
from an unrelated June experiment**, because the copy loop globbed `results/latest_slot*/`
and the remote had stale slots lying in it. Their banner is `[Knobs] reassign=on …` — not
even the atlas controller. `verify.sh` failed them on the banner check, and they were
replaced with the real ones.

This is the 2026-06-11 stale-artifact bug in a new costume: *take whatever is lying around
rather than what this run produced.* An archive step must filter by what the run made, not
by what matches the glob.

## Where 2x actually stands

fulfill, eval host: atlas C **694**, the incumbent **1981**, the 2x bar **> 3962**.
D2 = **−3268** — a further **5.7x**. `atlas/tools/d2_gate.py` is the gate; it is measured at
T2 and nowhere earlier.
