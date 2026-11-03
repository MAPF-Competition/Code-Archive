Output ONLY the final prompt text. This is a synthesis task; all data is provided verbatim and no tools are needed.

# LoRR 2026 Scheduler Track — Third-Round Consultation

## 0. Read this first: what we need, and a bias we are asking you to attack

After this round of experiments, our team's internal mood has swung toward a **CEILING** conclusion — "the scheduler is planner-limited; there is no reachable lever left." We are disclosing this as a **bias to guard against**, not as a finding. It is a plausible morale artifact of a long string of failed experiments, and we do not trust our own framing.

So we are asking you to do something specific: **treat the ceiling read as a hypothesis to be attacked, and give the opposite read — that we implemented your plan sub-optimally and real levers remain untested — a fully independent, equal hearing.** Please do not ratify the ceiling just because we present it. If the evidence permits rejecting it, reject it, and tell us exactly where we mis-built the plan.

Two facts we want you to hold in front of you the entire time, because they make the ceiling hypothesis *a priori weak*:

1. **Same-planner scheduler-track leaders demonstrably reach ~2x our score on orz (0.715 vs our 0.385) and ~2.35x on fulfill-C (0.47 vs our 0.20), using the byte-identical fixed planner.** Someone reached those numbers through the scheduler alone. A ceiling hypothesis has to explain that away.
2. **Scheduler changes have moved our own official score three times** (orz WIP cap +0.098, room WIP cap +0.150, room WIP-fraction decouple +~0.04). The scheduler is not inert.

Every number below is reported verbatim. Where a result is "neutral," we give the exact percentages and z-scores so you can judge whether it is a real null or an underpowered one — and, critically, so you can judge **what class of effect** each null actually rules out.

## 1. Setting (unchanged from prior rounds)

- LoRR 2026 **Scheduler track**: we modify **only the task scheduler**. The path planner (windowed PIBT + a Frank-Wolfe traffic-flow guide-path layer) and the executor are the organizers' **fixed default**, byte-identical for all scheduler-track teams.
- 11 hidden scored instances. Per-instance score = our_tasks / best_known_tasks. Total = sum over instances (observed field ~4.2–5.9). Leaderboard keeps each team's **MAX** total.
- Our locked best total = **4.972**.
- Stakeholder requirement: scheduler-track **3rd place ≈ 5.5**.
- Same-planner scheduler-track leaders: **orz 0.715 vs our 0.385 (~2x)**; **fulfill-C 0.47 vs our 0.20 (~2.35x — the LARGER gap is on fulfill, not orz)**. #1 total ~5.7–5.9; #3 ~5.4–5.6.
- Two measurement walls:
  1. **~5–10% intrinsic async noise floor.** The planner does timing-dependent work; the harness cuts the planner thread on a real wall-clock deadline (async: agents execute the previous plan while the next is computed). Our determinization attempt failed (see §3.7). **Consequence, stated up front: our A/B rig resolves LARGE single-lever effects but is blind to anything under ~5–10%.**
  2. **We cannot reproduce the congested OFFICIAL regime locally.** Example agent files cap at the example team size. Only the **orz** and **room** examples are congested at their given size; fulfill / rand / city examples are uncongested. This is a **tooling limitation**, not evidence about headroom on those maps.
- A **global** WIP cap HURTS warehouse (−38%) and random (−34%) locally (parking plugs aisles) — so the officially-translating WIP levers are map-local, not global.

## 2. Your second-round plan (what we then built and tested)

Your verdict was: **NOT a ceiling** — the leaders feed the fixed planner a **lower-contention workload** (locality-preserving admission), complementary to the planner (planner routes given goals; scheduler chooses/defers which goals exist). Plan "**TARA**" (Topology-Aware Regional Admission), cheapest-falsifiable-first:

- **Step 1** — orz EXACT / portal distance (the ALT 16-landmark lower bound may UNDERPRICE cross-gate assignments). Falsifier: build exact if P90(exact/ALT) > 1.25 or > 15% of greedy picks change.
- **Step 2** — topology-correct regional admission: **true region-graph pocket/cut decomposition**; hard deferral of young tasks into saturated cuts/pockets; an out-of-overload / bad-cell-drain exception; pocket-inventory balancing; intra-pocket **LOCALITY** preference (keep work local, avoid cross-gate).
- **Step 3** — fulfill station/aisle admission (destination-keyed queue caps) + bad-cell drain.
- **Step 4** — candidate diversity + **dynamic marginal-cost** greedy.
- **Step 5** — slow spatial/global WIP controller (move-rate / delay closed loop, seeded at current constants).
- **Plus** — powered testing via common-random-numbers (CRN); guarded synthetic-density instances.
- Estimate: **+0.35–0.65 total** across orz/fulfill/rand if the levers land.

## 3. What we BUILT and MEASURED (verbatim)

**Methodological note (read before the results):** a −9.6% and a −42% effect were both crystal-clear at 5–6 reps with tight variance (z = −25.9, z < −10). **Large effects ARE measurable through the noise.** So the neutral results below are genuine "no LARGE effect." They are **NOT** rulings on small effects: our rig cannot see a +3–8% lever, and the leaders' 2x gap does not have to be one large lever — it could be a **stack of several sub-floor gains, each individually invisible to us.** We flag this because it is the single biggest threat to reading our nulls as a ceiling.

1. **EXACT-distance diagnostic (Step 1).** Measured **P90(exact/ALT) = 1.43**, **18.5% of greedy picks change** under exact, **max underprice 31x** → **BOTH your falsifier thresholds cleared** (you predicted "build exact distance"). BUT the A/B (bucketed candidates, ALT vs exact cost, 6 reps): exact = **−9.6% (z = −25.9)**. Exact distance **HURT**. Mechanism we observed: exact-nearest **CLUSTERS** agents into task-dense pockets → congestion; ALT's looseness accidentally **SPREADS** them. We flag this as a **positive directional clue, not just a negative result**: the live axis appears to be *spreading / contention*, not distance accuracy — which points straight at your locality/anti-clustering thesis. It says the right knob exists; we turned the wrong one.

2. **MANHATTAN (loosest, wall-blind) vs ALT:** **−4.7% (z = −12.2).** So ALT is a **sweet spot** — both tighter (exact) and looser (Manhattan) are worse. Distance-metric *accuracy* is not the lever.

3. **POCKET decomposition (Step 2) — WE DID NOT BUILD WHAT YOU SPECIFIED.** What we built: openness = free cells in a 5×5 window; flood-fill high-openness cells; attach gate cells to nearest pocket; threshold **T = 22 → ~20 pockets** (top sizes 36k / 16k / 10k / 8k / 5k / …); **T ≤ 17 gave ONE giant pocket (96k, no decomposition).** What you specified but we did **NOT** build: a **true biconnected-component / min-cut / cut-vertex region-graph.** These are different objects — a 5×5 openness window cannot see a 1-cell bottleneck separating two large regions, nor a wide-but-critical cut. **Therefore every downstream Step-2 result below (balancing, locality) was run on a partition we already know is not yours. Those may be nulls of the wrong partition, not nulls of your idea.**

4. **POCKET-BALANCING (Step 2)** — penalize sending an agent to a DESTINATION pocket already over its proportional-size share (convex penalty): **UNCAPPED −42% to −44%** (catastrophic); **CAPPED at 0.3×base: NEUTRAL** (+0.1 / −0.6 / +0.1% for λ = 10 / 40 / 120). We read the catastrophe narrowly: it refutes **one penalty shape** — proportional-size-share normalization explodes for small high-demand pockets and diverts agents *away* from demand, starving those tasks. It is a diagnosis of a bad penalty function, **not** of regional admission as a concept. The capped version then landed inside the noise floor, so "neutral" here means only "our static, endpoint-keyed balancing on the *wrong partition* produced no LARGE effect."

5. **INTRA-POCKET LOCALITY discount (Step 2, your explicit orz recommendation)** — prefer a task whose pickup is in the agent's CURRENT pocket (no cross-gate deadhead): **NEUTRAL** (+0.1 / −0.1 / +0.3% for discount 20 / 50 / 100). Same three caveats apply: large-effect-only, orz-only, and computed on the openness-proxy partition rather than your cut-graph.

6. **ADMISSION FORMULATION — WE DID NOT BUILD WHAT YOU SPECIFIED.** Our deferral/penalty was **static and keyed on task ENDPOINTS** (pickup/destination pocket membership, evaluated once at assignment time). You specified **DYNAMIC marginal-cost admission over the ROUTE graph** (the cells/edges the path actually traverses, cost updated as workload evolves). Different objects: a task whose endpoints sit in uncongested pockets can still route *through* a saturated cut, and endpoint-keyed admission is blind to exactly that cross-gate contention. So items 4–5 are **not** tests of route-graph marginal admission.

7. **ADAPTIVE WIP controller (Step 5).** move-rate closed loop, seeded at current 0.67, rate-limited: **+1.2% / +1.7% (inside noise)**; it did **not** converge to the per-team-size optimum. The **premise, however, holds**: orz optimal WIP fraction shifts with team size (**0.55 at n=900 → 0.67 at n=1800**; being off-optimum costs up to **−66%**). Caveat: orz is a **SINGLE scored instance (not A/B/C)**, so its official team size is likely ≈ the example's 1800, where 0.67 is already optimal → little to gain *on orz*. Open question we cannot answer locally: the **other maps ARE A/B/C multi-size** — does this team-size/WIP lever expose headroom there even though orz hides it?

8. **DETERMINISM / CRN (Plus) — FAILED.** Replaced the planner's `steady_clock::now()` with a virtual counter (env-gated); runs STILL differed because the harness cuts the planner thread on a real wall-clock deadline. Making the harness block removes the cutoff but changes the regime. So we could NOT get clean CRN; the noise appears intrinsic to the async real-time design. **This is why the whole "the nulls are real" claim covers large effects only.**

9. **NOT BUILT / NOT TESTED — this is untested, NOT tested-negative.**
   - **Step 3 (fulfill station/aisle destination-keyed admission + bad-cell drain): NEVER BUILT.** The fulfill example is uncongested; we can't raise density without distribution-mismatch risk, which mispredicted **catastrophically once before** (that misprediction is the reason we have avoided synthetic-density testing — we surface it so you can judge whether guarded synthetic instances are worth the risk). Note the stakes: **the biggest untested lever sits on the map with the biggest ratio gap (fulfill-C 2.35x)**, skipped purely because of the local-congestion tooling wall.
   - **Step 4 dynamic marginal-cost greedy: NOT built as specified.** (Candidate diversity alone is moot on orz — it already full-scans all tasks.)
   - **Step 5's controller = item 7.**

10. **Prior falsified (earlier rounds).** RCSP straight-line route penalty (−2.5 / −7.8 / −12.7% on orz); geometric CIATAG; region-grid contraflow; uncapped stall-cost; min-cost-flow / Hungarian (latency).

## 4. Two interpretations — we ask you to weigh them at EQUAL strength

We currently lean toward (I). We are asking you to correct us if (II) is the better-supported read. Count the concrete falsifiable claims under each before you decide which carries more weight.

**(I) CEILING / planner-limited.** Every scheduler lever we could test on the big-gap map (orz) produced no large effect; ALT is a sweet spot; large effects were measurable (so those specific nulls are real). One reading is a practical scheduler ceiling near **5.0–5.1**, reachable via variance-farming. **We flag two things we do NOT want to smuggle in as fact:** (a) the claim that "the orz-2x / fulfill-C-2.35x gaps may be inflated by the per-map normalizer picking up COMBINED-track guidance-graph entries, making them not scheduler-reachable" is an **UNVERIFIED HYPOTHESIS**, not an established exculpation — we ask you below to help confirm or refute it; (b) "variance-farming" is not a strategy we are advocating, it is a fallback we distrust.

**(II) NOT-YET-FOUND / implemented-wrong.** Four concrete pieces of your plan were never built as specified: (1) the true biconnected/min-cut **cut-graph** decomposition (we used an openness proxy, §3.3); (2) **dynamic route-graph marginal-cost** admission (we used static endpoint-keyed, §3.6); (3) **Step 3 fulfill station admission** (never built, §3.9 — on the largest-gap map); (4) full **dynamic-greedy Step 4** (§3.9). On top of that, we never achieved CRN, so no null resolves a sub-floor lever, and the leaders' 2x could be a stack of such levers. Same-planner leaders **demonstrably** reach 2x on orz and 2.35x on fulfill-C — a lever provably exists. Additionally, the exact-distance result (§3.1) hands us a **confirmed lever direction** (spreading beats accuracy) that we have not yet turned correctly.

## 5. Sharpened questions

**(a) The exact-distance surprise — does it revise the model?** Exact distance HURT (−9.6%) even though your Step-1 diagnostic predicted it would help (both falsifier thresholds cleared). Is the objective — throughput under a **congestion-RESOLVING** fixed planner — fundamentally **not distance-minimization**, such that a "more accurate" nearest-task metric clusters agents into dense pockets and *lowers* throughput? If so: what IS the right assignment objective under this planner (spatial dispersion? marginal congestion? contention on shared corridors?), and how would we estimate it cheaply enough for a greedy pick? The observed mechanism (spreading beats accuracy) looks like a live clue pointing at your own locality thesis — is it, and how do we exploit it correctly?

**(b) Is orz assignment genuinely near-optimal — or did we mis-build Step 2?** Two readings: (i) orz assignment is genuinely near-optimal given this planner; (ii) our **openness-proxy** decomposition and **static, endpoint-keyed** formulation missed what a **true cut-based region-graph with dynamic route-graph marginal admission** would find. Every Step-2 null we have is conditional on the wrong partition, is large-effect-only, and is orz-only — so it is narrower than "orz is optimal." **What is the SINGLE measurement — runnable locally on the congested orz example — that would decide between (i) and (ii)?** Please do not default to "near-optimal" if a cut-based / dynamic formulation would plausibly behave differently; name the specific structural feature (a critical cut? a route-through-saturated-gate pattern?) our proxy could not see.

**(c) Is the 2x / 2.35x gap definitionally scheduler-reachable?** Is the gap **definitionally** reachable by a scheduler-only change, or could the per-map normalizer be **combined-track / planner-inflated** (the best_known denominator or a leading entry came from a team that also changed the guidance graph)? This is the most ceiling-convenient claim in our whole document and it is **unverified** — we are asking you to help settle it, not to endorse it. **Concretely, how could we tell from data we CAN access** (leaderboard fields, per-track vs combined-track listings, example replays, our own official runs)? If it IS scheduler-reachable, that alone falsifies interpretation (I) — please say so directly.

**(d) fulfill station-admission — same trap, or structurally different?** The only untested lever is Step 3 (unvalidatable locally). Pocket-balancing — arguably the same destination-crowding family — failed on orz, but that failure was on the wrong partition, from a bad penalty shape, and inside the noise floor once capped. Is a **warehouse** structurally different enough (real physical stations/queues, aisle chokepoints, directional flow) from orz's **open pockets** that destination-keyed queue caps could still work — or is it the same trap in new clothing? Given the leaderboard keeps each team's **MAX** (a bad run cannot lower our locked 4.972), is a **blind official bet** worth it? If yes: the **minimal, safest form** of station-admission to bet on, and the **single official-run signal** that tells us it landed vs regressed.

**(e) Honest verdict.** Given this full record — four unbuilt plan pieces, no CRN, nulls that are large-effect-only / orz-only / wrong-partition, and same-planner leaders provably at 2x — **is scheduler-only ≈ 5.5 achievable for THIS team?**
- **If YES:** name the **single highest-probability concrete lever that survives our evidence**, and the **first falsifying measurement** for it (ideally locally runnable on orz or room; if not, the safest official probe). Commit to one lever; do not hedge.
- **If NO:** say so plainly, and explain **why the leaders' scores do NOT contradict it** (normalizer/combined-track artifact, different official team sizes, variance-farming, or a planner-config lever outside the scheduler API). Give us the realistic scheduler-only total to plan around, and how to defend it to the stakeholder.

**Meta-request 1 — the discriminating test.** For the plan overall, name the **single experiment that would distinguish "true ceiling" from "wrong implementation"** — ideally one designed to produce a **large-effect signature** (above our 5–10% floor) if the lever is real, since a ceiling we cannot distinguish from an implementation gap by any test is not a finding, it's a surrender.

**Meta-request 2 — anti-rounding guard.** For each of (a)–(e), state explicitly whether your answer **supports or undercuts the ceiling read (I)**, so we cannot unconsciously round your reasoning toward the conclusion we already fear is true.