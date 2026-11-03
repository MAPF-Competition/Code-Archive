# 10-executor screen on fulfill-A/B — dev-frame MSEPIBTX(3)+GG, 2026-06-30

Frame: planner=MSEPIBTX depth=3 mode=DEFAULT, scheduler=TOPK_HUNGARIAN_GREEDY, GG=ENABLE, LORR_TEST_OVERRIDES=0, 10k ticks, real pDelay, p3xt16.
baseline=DEFAULT starter executor.

Winner: PRIORITY_TPG +10.4% fulfill-A, +45.6% fulfill-B. SMART_ADAPT 2nd (+3.9/+1.5%).
ROLLING/CHAIN_PUSH -78/-30% (chain-push x multi-step). LOOKAHEAD/MICRO crash (exit 85).
Dev-frame: relative order reliable, absolute deltas differ on E-track/TFOG. See solution/readme/executor/results.md.
