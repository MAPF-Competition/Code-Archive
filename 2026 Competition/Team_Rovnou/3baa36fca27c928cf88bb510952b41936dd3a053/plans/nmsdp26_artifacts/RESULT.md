# A0 target-boundary deterministic-twin receipt

## Verdict

- Immutable task-chain snapshot determinism: **PASS**
- Candidate 239 throughput: **FAIL**
- Candidate 239 disposition: stop repetition and retain as a negative control
- A0/SA candidate generation: not rejected by this single-candidate result
- Next diagnostic: separate candidate-pool headroom from selector headroom

## Source and host

- Commit: `0670e10` (`fix: snapshot rollout errand chains`)
- Build stamp: `0670e10-20260719T221318Z`
- Instance: `i-0c620621283cf3ea8`
- Instance type: `c7i.8xlarge` spot, us-east-1a
- CPU: 32 vCPU, 16 cores x 2 threads, Intel Xeon Platinum 8488C
- Compiler: GCC 11.4.0
- CUDA was compiled but `LORR_GPU_DIST` remained default-OFF.

## Contract

- Map/input: room, delay seed 3, 505 simulation ticks
- A0 boundary: timestep 300
- Evaluation: 19 windows
- Candidate: 239
- Candidate workers: 4
- Formal repetition: 48 sequential A/A pairs, 96 runs
- All 96 injected runs use the same future stream. They are reproducibility
  repeats, not 96 independent performance samples.
- Required equality: target A0 decision, ranked/raw candidate pools,
  `numTaskFinished`, and canonical actual/planner paths.

## Formal result

- `campaign_exact=1`
- Target decision variants: 1
- Canonical output variants: 1
- Task-count variants: 1
- Full pretarget+target decision-log variants: 1
- Tasks: 108 in every injected run
- Target pool: `41237ed47ac9e012`
- Target raw pool: `85b46c8b1064b869`
- Target decision SHA-256:
  `a470c1cafae3f833fd513c2ce5b9d362936b6c1cf254c908d0fd787c9893dcbe`
- Canonical output SHA-256:
  `0f872303b246dd3db319283386ad30b1a20ecb6e7e77d4e9ffcae5700517236e`
- Full A0 decision-log SHA-256:
  `f40991a933f9f593b3ad3b956cc06fab85cc803816cede358fcf9a16db5ce6e1`

The previous one-in-91 target-pool non-determinism did not recur in 96 formal
runs. This validates the immutable task-chain snapshot at the A0 target
boundary on this deterministic twin.

This is not a throughput ship receipt. The non-injected record completed 110
tasks while fixed candidate 239 completed 108 on this stream, so candidate 239
was two tasks worse.

The loss was already present after the boundary and was not only a terminal
tick accident:

| Metric | Production | Candidate 239 | Delta |
|---|---:|---:|---:|
| Final tasks | 110 | 108 | -2 |
| Completions from t=300 | 56 | 54 | -2 |
| Inclusive post-boundary completion-curve area | 5,943 | 5,828 | -115 task-ticks |

- Production-only completed tasks: `205, 222, 280`
- Candidate-only completed tasks: `253`
- Common tasks with changed completion time: 17
- Total affected task identities: 21

Candidate-side schedule errors varied from 12 to 17 while every run still
finished 108 tasks. Production finished 110 tasks with 19 schedule errors.
Schedule-error reduction therefore does not identify the better candidate on
this receipt.

The immutable snapshot fix remains valid, but candidate 239 must not be used as
a positive winner or admission target. A final deadline-system throughput ABBA
is still required before any ship claim.

## Interpretation and next gate

At one exact boundary, all candidate features observable at selection time are
fixed across future streams. The next offline racing campaign must report three
different quantities rather than calling all of them an oracle:

1. per-stream hindsight winner, an unimplementable luck ceiling;
2. best fixed candidate across future streams, the actionable ceiling for this
   boundary;
3. an observable-feature frozen ranker, evaluated only across held-out exact
   boundaries.

Production is cohort-local candidate 0 and candidate 239 is the mandatory
negative control. The current source uses production source candidate ID 256;
the racing artifact must preserve both IDs and must not collide with raw
generator candidate 0.
If no per-stream hindsight ceiling exists, candidate generation is weak. If
hindsight exists but no fixed candidate wins, the fixed-boundary selector is
not the missing mechanism. Only fixed-candidate headroom justifies a
multi-boundary ranker experiment.

## Pilot observation

The stricter pilot compared every pretarget A0 window and stopped after 26
exact runs when one pair differed at window 220. At that window the asynchronous
scheduler supplied different physical/planner/priority/assignment boundaries,
while states, tasks, actions, executor digest, the timestep-300 target pool,
and final canonical paths remained identical. The formal target-boundary
contract therefore treats this as a different-input pretarget observation and
retains it as separate telemetry. The formal 96-run campaign happened to have
one full decision-log variant as well.

## Evidence

- Record: `tmp/a0_record_t300_20260719_221458/`
- Formal campaign summary:
  `tmp/a0_target_campaign_20260719_223059_31884/`
- Formal run logs: `tmp/a0_target_aa_t300_*/`
- Pilot all-window campaign:
  `tmp/a0_sequential_campaign_20260719_221549_6774/`
- Pilot mismatching pair:
  `tmp/a0_aa_t300_20260719_222629_28157/`
- Build provenance:
  `home/ubuntu/LORR26_ekusiadadus/.bench_provenance`
- Cloud-init log: `var/log/cloud-init-output.log`
- Archive: `lorr_a0_0670e10_c7i_20260720.tar.gz`
- Archive SHA-256:
  `441be79bb46a91c2e54d303d1de0f7241bb611d9d60e49add9c9c43a4f8bdf99`

## Resource cleanup

- Persistent spot request `sir-d4pzjeyj`: cancelled before instance deletion
- CloudFormation stack `LorrGpuBench`: destroyed
- Independent post-destroy checks:
  - Billable project instances: 0
  - Project-tagged EBS volumes: 0
  - Open/active spot requests: 0
  - `LorrGpuBench` stack: not found
- Status: PASS, nothing left billing in us-east-1
