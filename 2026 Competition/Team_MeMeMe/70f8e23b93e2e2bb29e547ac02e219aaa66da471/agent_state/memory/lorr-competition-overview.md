---
name: lorr-competition-overview
description: "What the League of Robot Runners 2026 competition is, how it differs from classic MAPF, timeline, tracks, scoring"
metadata: 
  node_type: memory
  type: project
  originSessionId: 8517732b-251d-41c7-bd3b-5825a7b31d38
---

The user is preparing an entry for the **League of Robot Runners (LoRR) 2026** (https://www.leagueofrobotrunners.org), a lifelong multi-robot coordination competition sponsored by Amazon Robotics, co-hosted with AAMAS 2026. The `robotRunnner` project directory is for this work.

**2026 timeline:** main round 14 Apr → **22 Jul 2026** (AOE), results 7 Aug 2026. Max 5 evaluation submissions/day.

**Problem (vs classic MAPF):** lifelong/online — tasks (ordered sequences of 2–5 "errands") stream in forever; objective is **throughput** (tasks finished), not makespan. Robots have orientation; actions FW/CR/CCR/W (`MAPF_T` model), each taking 3–10 execution ticks (max-counter). Real wall-clock compute budget (slow code = waiting robots). New in 2026: **stochastic delays** (per-tick Bernoulli/Poisson, durations 1–200 ticks) and **geometric collisions** (overlapping safety bubbles, not vertex/edge conflicts); an executor issues per-tick GO/STOP commands (temporal rescheduling only, no rerouting). Scale: 50–10,000 agents, maps up to 1800×1912, up to 60,000 ticks.

**Tracks & prizes:** Combined (scheduler+planner+executor, $5,000/$1,000/$500), Execution ($2,500/$500), Scheduling ($2,500/$500), Line Honours ($1,000). Single-track entries also rank in Combined.

**Scoring:** per hidden instance, your-tasks-finished ÷ virtual-best (best of any submission), summed over 12 instances on 7 maps (maze/room/random small; Boston 256×256 + Fulfilment 140×500 industrial; orz900d + Iron Harvest extra-large). Scores can drop when rivals improve the virtual best.

**Submission:** GitHub login on the site auto-creates a private repo with the Start-Kit; push, pick branch, "Start Evaluation". Eval: Docker (no internet), AWS 32-vCPU EPYC 7R13, 128 GiB RAM, NVIDIA A10G. One account per team; winning code is open-sourced after.

See [[lorr-startkit-interface]] for what to code and [[lorr-resources]] for links.
