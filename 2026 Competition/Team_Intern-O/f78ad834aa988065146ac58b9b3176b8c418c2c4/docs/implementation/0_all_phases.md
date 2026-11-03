# copied from "## 14. Initial implementation phases" in docs/anchors/02_engg_anchor.md


### Phase 0, core serialization and receipts

Implement:

* canonical packet hashing,
* self-delimiting serialization,
* receipt schema,
* replay result schema,
* deterministic version hashing.

### Phase 1, generic packet trait

Implement the generic packet interface and a toy finite transition system.

Prove:

$$
\Pi\to\mathrm{ReplayPASS}
$$
works before optimization.

### Phase 2, closure algebra skeleton

Implement:

$$
\mathcal B_0
\to
\mathcal B_1
\to
\cdots
\to
\mu\mathcal T_G.
$$
At first, this may be symbolic or bounded.

### Phase 3, local forcing

Implement:

$$
R_\pi,\quad A(\pi),\quad L_\pi,\quad U_\pi,\quad K_{\Pi,G}(\pi).
$$
Test dead, fixed, forced, and live on toy packets.

### Phase 4, MAPF/LoRR substrate adapter

Implement:

$$
\Pi_{\rm MAPF}
\to
\mathcal P_\Pi
\to
(x^\star,y^\star,z^\star,q^\star).
$$
Use bounded windows first.

### Phase 5, verification

Implement:

$$
\mathrm{ReplayPASS}
$$
against the original simulator semantics.

Implement:

$$
\mathrm{DualPASS}
$$
or equivalent upper-bound certificate for the chosen substrate.

### Phase 6, Walsh compliance

Implement finite Walsh coefficient extraction for closed Boolean observables.

Verify:

$$
v_F-H_n(2^{-n}H_nv_F)=0.
$$
This is not needed for first MAPF performance, but required for full (0_1_\infty) compliance.
