# Improved MAPF Framework for LoRR 2026

## Baseline System

The baseline start-kit implements a two-rate control loop for lifelong multi-agent pathfinding:

- **Slow loop (~1s)**: A planner (PIBT + TrajLNS) computes multi-step action plans for all agents. A greedy scheduler assigns tasks to free agents.
- **Fast loop (~100ms/tick)**: An executor issues GO/STOP commands each tick using a Temporal Precedence Graph (TPG) to enforce collision-free movement ordering.

The planner and executor communicate through **predicted states** — the planner assumes actions execute perfectly, while the executor deals with real-world delays. A **staged action queue** bridges the two: the planner appends actions, the executor consumes them.

### Delay Model

Agents experience stochastic delays during execution. With the default configuration:
- **Bernoulli event model**: each agent has a 2% chance per tick of being delayed
- **Gaussian duration**: delays last 1–20 ticks (mean ~10.5, std ~6.65)
- With 100 agents over 5000 ticks, roughly 10,000 delay events occur

Neither the planner nor the executor can directly observe which agents are delayed or for how long. The planner uses `curr_states` (= predicted states, optimistic) and is completely delay-blind. The executor can see actual positions via `system_states` and the `delay.inDelay` flag, but the baseline doesn't use this information.

### Baseline Limitations

1. **Delay-blind scheduling**: The default scheduler uses `curr_states` (predicted positions) to compute agent-to-task distances. When agents are delayed and fall behind their predicted positions, the scheduler assigns tasks based on where agents *should* be, not where they *actually* are. This leads to suboptimal assignments.

2. **Greedy per-agent assignment**: The scheduler iterates over free agents in arbitrary order, each greedily picking their nearest unfinished task. This ignores global assignment quality — two nearby agents may compete for the same region while distant tasks go unserved.

3. **Rigid hand-crafted executor**: The MCP (Multi-agent Collision Prevention) in the executor uses a fixed rule-based policy: check TPG ordering, GO if clear, STOP if blocked. It cannot learn from delay patterns, adapt to map topology, or coordinate agents beyond simple queue ordering. Hand-crafted modifications (W-action staging, recursive pushing) were tested and caused regressions, suggesting the decision space is too nuanced for manual rules.

### Baseline Results

- **243 tasks finished** in 5000 timesteps on `random_32_32_20_100.json`

---

## Our Approach

### 1. Delay-Aware Global Auction Scheduler (TaskScheduler.cpp/h)

Two key changes to the task assignment:

**Real-position distance computation**: We use `system_states` (actual physical positions) instead of `curr_states` (optimistic predicted positions) when computing agent-to-task distances. This ensures the scheduler sees where agents truly are, not where the planner hoped they would be. The divergence between predicted and actual positions grows over time due to accumulated delays, making this correction increasingly important in longer runs.

**Delay penalty**: Agents currently experiencing a delay (`system_states[i].delay.inDelay == true`) receive a +10 cost penalty. This discourages assigning new tasks to stalled agents, preferring agents that can immediately begin moving toward their task. The penalty value of 10 approximates the average delay duration under the Gaussian duration model.

**Global auction matching**: Instead of per-agent greedy assignment, we compute costs for all (free agent, free task) pairs, sort globally by cost, and greedily assign the lowest-cost pair first. This produces better global matchings — an agent far from all tasks won't "steal" a nearby task from a closer agent simply because it was iterated first.

### 2. RL-Based Executor Policy (Executor.cpp/h + rl_executor/)

We replace the hand-crafted MCP with a learned GO/STOP policy trained via **offline reinforcement learning**. The approach follows three phases:

#### Phase 1 — Data Collection

We instrument the executor to log per-tick, per-agent observations during baseline runs:

| Feature | Description |
|---------|-------------|
| `actual_pos` (x, y) | Agent's true position from `system_states` |
| `predicted_pos` (x, y) | Planner's expected position from `predicted_states` |
| `orientation` | Agent's current facing direction (0–3) |
| `in_delay` | Whether the agent is currently delayed |
| `staged_count` | Number of remaining staged actions |
| `staged_front` | Type of next staged action (FW/CR/CCR/W/empty) |
| `tpg_current` | TPG queue length at agent's current cell |
| `tpg_target` | TPG queue length at agent's forward target cell |
| `dist_to_goal` | Heuristic distance to assigned task location |
| `has_goal` | Whether the agent has an assigned task |
| `baseline_action` | The GO/STOP decision made by the hand-crafted MCP |
| `reward` | +1 if any task was completed this tick, -0.01 per idle tick |

Data is generated by running the baseline 50–100 times with different delay seeds, producing millions of (observation, action, reward) tuples across varied stochastic scenarios.

#### Phase 2 — Training

**Step 1: Behavioral Cloning (BC)** — Train a shared MLP to mimic the baseline MCP's GO/STOP decisions. This produces a policy that serves as initialization for online RL.

**Step 2: PPO (Online RL)** — Fine-tune the BC-initialized policy using Proximal Policy Optimization with the C++ simulator in the loop. Each iteration: export TorchScript model → run simulator → collect trajectories with rewards → PPO update. Rewards are shaped as progress toward goal, stuck penalty, and delay penalty.

**Network Architecture:**
```
Input: 21 features per agent (after one-hot encoding)
  → Linear(21, 128) + ReLU
  → Linear(128, 64) + ReLU
  → Linear(64, 2)  → GO/STOP logits (policy head)
  → Linear(64, 1)  → value estimate (critic head)
```

Parameter sharing: one network for all agents. Inference for 100 agents = one batched forward pass.

#### Phase 3 — Deployment

1. Export trained model to TorchScript (`.pt` file)
2. Upload to competition's Large File Storage
3. In `Executor::initialize()`: load model via LibTorch (C++ PyTorch API)
4. In `Executor::next_command()`: extract features → batched inference → GO/STOP per agent
5. TPG is still maintained for safety — the RL policy's GO decisions are filtered through TPG ordering as a hard constraint

**Key design choice**: The RL policy proposes GO/STOP, but TPG acts as a safety filter. If the policy says GO but TPG would cause a collision, we override to STOP. This guarantees collision-free execution while allowing the learned policy to improve throughput.

---

## Experimental Findings

### Hand-Crafted Executor Modifications

We tested several hand-crafted executor modifications before moving to learned approaches:

| Version | Tasks Finished | vs Baseline |
|---------|---------------|-------------|
| Baseline (single run) | 243 | — |
| Scheduler: auction only (using curr_states) | 241 | -2 |
| Executor: W-action staging fix | 235 | -8 |
| All changes + recursive MCP | 171 | -72 |

Key takeaways:
- The W-action "bug" is actually load-bearing — the system was designed around not staging W actions, and changing this disrupts planner-executor synchronization
- The recursive MCP caused severe regressions because executor push decisions conflicted with the ActionModel's swept-box collision resolution
- **Hand-crafted executor changes consistently caused regressions**, motivating the shift to a learned policy

### Delay-Aware Scheduler (Multi-Run Variance Analysis)

Due to stochastic delays, single-run results are unreliable. We ran 5 trials per configuration on `random_32_32_20_100.json`:

| Configuration | Run 1 | Run 2 | Run 3 | Run 4 | Run 5 | Mean | Std |
|---------------|-------|-------|-------|-------|-------|------|-----|
| Original baseline | 266 | 231 | 233 | — | — | ~243 | ~19 |
| Delay-aware auction scheduler | 254 | 230 | 257 | 242 | 252 | ~247 | ~11 |

The scheduler improvement is **~2% on average** (within noise given the ~20-task standard deviation). The initial single-run result of 284 was an outlier from a favorable delay seed. The `system_states`-based distance computation is the correct approach conceptually, but the stochastic delay model means single-run results are unreliable — improvements must be validated across many seeds.

### RL-Based Executor (BC + PPO)

We built a complete RL pipeline for learning an executor GO/STOP policy:

**Behavioral Cloning (BC):**
- 7.5M training samples from 10 runs (5 seeds × 2 maps)
- 88.5% validation accuracy on held-out data
- **Deployment: 7–12 tasks** (catastrophic failure due to compounding distribution shift)
- Root cause: 11.5% error rate compounds over 5000 ticks — incorrect STOPs cause agents to fall behind predictions, increasing divergence features, triggering more STOPs (feedback loop)

**PPO (initialized from BC):**
- Online training with C++ simulator in the loop
- Peaked at 12 tasks — could not recover from the broken BC starting point
- Sparse rewards (only task completions) insufficient for policy gradient signal when starting from near-zero task completions

**Key insight**: The baseline MCP is already optimal for the GO/STOP decision given TPG information. When TPG says the next cell is clear, GO is always correct. When TPG says it's blocked, STOP is always correct. The only case where RL could add value is deciding to voluntarily STOP when TPG allows GO (e.g., to let a higher-priority agent pass), but this requires multi-agent coordination that a per-agent policy with local features cannot capture.

### Analysis: Why the Executor is Hard to Improve

1. **TPG already encodes the optimal policy**: The MCP's decision rule (GO if TPG-clear, STOP if TPG-blocked) is deterministic and correct. There is no "better" GO/STOP for the same information.
2. **Predicted state resync is unsafe**: We attempted to resync `predicted_states` with `system_states` when divergence exceeded a threshold, but this breaks TPG consistency (the TPG was built from the predicted path, not the actual path). Results: crashes and deadlocks.
3. **The planner-executor interface is rigid**: The executor cannot request replanning, modify task assignments, or change the staged action queue. It can only issue GO/STOP on the planner's pre-computed path.
4. **Delay compensation belongs in the scheduler**: Since delays affect *which* tasks agents can reach efficiently, not *how* they execute individual moves, the scheduler is the correct place for delay-awareness.

---

## Files Modified

All changes respect the competition's modifiable file policy (combined track):

| File | Change |
|------|--------|
| `src/TaskScheduler.cpp` | Delay-aware global auction task assignment using system_states |
| `inc/TaskScheduler.h` | Add private members for free agent/task tracking and cost computation |
| `src/Executor.cpp` | Data logging for RL training; RL policy inference at deployment |
| `inc/Executor.h` | Add members for RL model and feature extraction |
| `rl_executor/` | Training pipeline: data processing, BC, offline RL, model export |

No frozen files (`default_planner/*`, `CompetitionSystem`, `Simulator`, `ActionModel`, `TaskManager`) were modified.
`MAPFPlanner` and `Entry` are left at baseline.

---

## Project Structure

```
rl_executor/
├── dataset.py            # PyTorch Dataset for executor observations (auto-detects map dims)
├── model.py              # MLP policy network (shared across agents, 21-dim input)
├── train_bc.py           # Behavioral cloning training script
├── train_ppo.py          # PPO training with C++ simulator in the loop
├── export_model.py       # Export to TorchScript for C++ deployment
├── checkpoints/          # Model weights and TorchScript exports
│   ├── bc_policy.pt      # BC model weights + metadata
│   ├── bc_policy_scripted.pt  # TorchScript export for C++ inference
│   └── model_config.json # Normalization constants for C++ inference
└── data/                 # Training data (7.5M samples, 10 CSV files)
    └── executor_log_*.csv
```
