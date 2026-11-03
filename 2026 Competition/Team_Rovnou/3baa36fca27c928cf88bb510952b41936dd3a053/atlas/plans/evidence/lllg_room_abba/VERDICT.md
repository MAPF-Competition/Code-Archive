# S3b LLLG room pin — WIN

Node: extend the LLLG (small-map space-time guidance) default-ON pin from maze to room,
per the registered S3b K1 gate (`ATLAS_THROUGHPUT_MEASUREMENT_REGISTRY.md`): "room stays
OFF — pin only after its own isolated ABBA returns B/A >= 1.0 with 95% paired CI above zero".

Binary: commit 019721d, GCC 11.4.0, Ubuntu 22.04, worktree-isolated remote build in a private
dir (LORR26_meas_lllg). One binary both arms; both named in their own banner; A=LLLG off,
B=LLLG on; profile h5_phi8_m2_mg.

## Remote ABBA (room, 3000t, 8 paired delay seeds, A=off B=on, delta=B-A)

    A (LLLG off)  [213, 220, 207, 199, 202, 212, 229, 222]   mean 213.0
    B (LLLG on)   [312, 272, 289, 304, 315, 275, 285, 306]   mean 294.8
    delta (B-A)   [99, 52, 82, 105, 113, 63, 56, 84]
    mean delta = +81.75 tasks  (+38.38%)   sd = 23.05
    95% CI [+61.81, +101.69]   B wins 8/8   sign p = 0.0078
    VERDICT: WIN. The whole 95% CI is above zero. B/A = 1.38.

Truth gates on all 16 runs: one commit, one bin_sha, busy_after_deadline=0 everywhere,
engagement 8/8 both arms (atlas_small_lllg=off/on), LLLG active 8/8 on B (small_lllg_active=1).

## Consequence

room was atlas's worst map (0.53x of dp_fork). With the pin: 294.8 vs dp_fork 338 = 0.87x.
The pin extends `lllg_pinned_on` to the room signature (maze [0] OR room [1]); the env knob
still overrides both ways. The A2 assignment-rematch toolkit stays BANKED: LLLG owns the
congestion class on both pinned small maps now.

## Provenance

The 16 run JSONs are NOT committed (large). Each is pinned by json_sha in its committed
.log.gz PROV line. Re-fetch: scp from ekusiadadus@ssh.almightty.org:~/LORR26_meas_lllg
