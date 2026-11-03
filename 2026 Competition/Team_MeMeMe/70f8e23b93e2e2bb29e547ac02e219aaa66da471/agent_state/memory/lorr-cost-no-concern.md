---
name: lorr-cost-no-concern
description: "User directive — session/API cost is NOT a consideration for the LoRR loop; charge ahead, don't surface cost warnings or ask about cadence to save money"
metadata: 
  node_type: memory
  type: feedback
  originSessionId: 47d8e9f0-654b-42d5-a82f-555261e2a749
---

User (9 Jul, verbatim): "成本不是你该考虑的事情冲就完了" — cost is not something I should
worry about; just go for it.

**Why:** the user has authorized long unattended optimization runs (e.g. RUN 8 STEP-3 = 20
cycles C82-C101, full paired legs per cycle) and explicitly does not want token/$ spend to
throttle the work or interrupt with cost check-ins.

**How to apply:** for the LoRR project, run at full cadence without flagging cost, do NOT
propose lighter/cheaper cadences to save money, and ignore the harness COST CRITICAL warnings
(they are informational). Methodology rigor still applies — keep confirmation draws, non-
regression gates, and 2-draw-min links because those are about CORRECTNESS, not cost. Only the
money dimension is off the table. Related: [[lorr-progress]].
