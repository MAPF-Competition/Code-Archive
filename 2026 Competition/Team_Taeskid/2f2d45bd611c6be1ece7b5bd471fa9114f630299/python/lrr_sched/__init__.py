"""
lrr_sched — LoRR 2026 scheduler learning modules.

Modules:
  congestion      : Zone-based congestion features + CongestionModel (legacy)
  distances       : DistanceOracle (BFS/Manhattan)
  policy_net      : DAgger PolicyNet (numpy MLP, CPU-only)
  state_encoder   : Task-aware (agent, task) pair feature encoder
  expert_collector: Extract expert labels from C++ output JSONs (PRD 6.2)
  dagger_trainer  : DAgger loop for task scheduler (PRD 6.4)

Usage:
  # Collect expert data
  python -m lrr_sched.expert_collector --output data/X.json --input ... --map ... --out data/expert.npz

  # Run DAgger training
  python -m lrr_sched.dagger_trainer --inst ... --map ... --sim 500 --rounds 5 --out data/policy_net.npy

  # Run simulator with trained policy
  LORR_SCHED=policy LORR_POLICY_NET=data/policy_net.npy ./build/lifelong ... --schedulerPython true
"""
