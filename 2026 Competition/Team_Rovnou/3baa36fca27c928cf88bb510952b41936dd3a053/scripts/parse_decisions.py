#!/usr/bin/env python3
"""Phase ζ-2/ζ-4: Parse the decision dump file produced by hindrancePIBT.

Supports two on-disk formats:

  v1 (LSDUMP01): 416-byte records, no outcome fields.
  v2 (LSDUMP02): 424-byte records, includes outcome_action, task_completed,
                 agent_h_t1 (populated next cycle by finalize_pending).

Header (16 bytes, both versions):
    8 bytes: ASCII magic "LSDUMP01" or "LSDUMP02"
    4 bytes: int32 N_FEATURES (=20)
    4 bytes: int32 MAX_SUCCESSORS (=5)

Per record:
  v1 (416 bytes):
    int32 agent_id
    int32 cycle_id
    int32 chosen_idx
    int32 num_succs
    float32[100] features
  v2 (424 bytes): v1 fields + 8 bytes:
    int8  outcome_action (0=FW, 1=CR, 2=CCR, 3=W, 255=unknown)
    int8  task_completed_at_t1 (0/1)
    int16 agent_h_at_t1
    int32 reserved padding

Usage:
    python3 scripts/parse_decisions.py results/lscorer_dump.bin
"""

import sys
import numpy as np


def parse(path):
    raw = np.fromfile(path, dtype=np.uint8)
    if len(raw) < 16:
        raise ValueError(f"file too small: {len(raw)} bytes")

    magic = raw[:8].tobytes()
    if magic == b"LSDUMP01":
        version = 1
    elif magic == b"LSDUMP02":
        version = 2
    else:
        raise ValueError(f"bad magic: {magic!r}")

    n_features = int(np.frombuffer(raw[8:12], dtype=np.int32)[0])
    max_succ = int(np.frombuffer(raw[12:16], dtype=np.int32)[0])
    base_record_size = 16 + max_succ * n_features * 4  # 416
    extra_bytes = 8 if version == 2 else 0
    record_size = base_record_size + extra_bytes
    body = raw[16:]
    n_records = len(body) // record_size
    if n_records == 0:
        raise ValueError("no records in file")

    body = body[: n_records * record_size]
    records = body.reshape(n_records, record_size)

    metas = records[:, :16].view(np.int32).reshape(n_records, 4)
    feats = (
        records[:, 16:base_record_size]
        .copy()
        .view(np.float32)
        .reshape(n_records, max_succ, n_features)
    )

    agent_ids = metas[:, 0]
    cycle_ids = metas[:, 1]
    chosen_idx = metas[:, 2]
    num_succs = metas[:, 3]

    result = {
        "version": version,
        "n_features": n_features,
        "max_succ": max_succ,
        "n_records": n_records,
        "agent_ids": agent_ids,
        "cycle_ids": cycle_ids,
        "chosen_idx": chosen_idx,
        "num_succs": num_succs,
        "features": feats,
    }

    if version == 2:
        # outcome fields at offset 416..423
        outcome_block = records[:, base_record_size:base_record_size + 8]
        result["outcome_action"] = outcome_block[:, 0].astype(np.int8)
        result["task_completed"] = outcome_block[:, 1].astype(np.int8)
        result["agent_h_t1"] = (
            outcome_block[:, 2:4].copy().view(np.int16).reshape(n_records)
        )
        # last 4 bytes are reserved padding; ignore.
    else:
        result["outcome_action"] = None
        result["task_completed"] = None
        result["agent_h_t1"] = None

    return result


def summarize(d):
    n = d["n_records"]
    print(f"records: {n:,} (format v{d['version']})")
    print(f"n_features: {d['n_features']}, max_succ: {d['max_succ']}")
    print(
        f"agent_ids: min={int(d['agent_ids'].min())} "
        f"max={int(d['agent_ids'].max())}"
    )
    print(
        f"cycle_ids: min={int(d['cycle_ids'].min())} "
        f"max={int(d['cycle_ids'].max())}"
    )
    print(f"num_succs distribution:")
    unique, counts = np.unique(d["num_succs"], return_counts=True)
    for u, c in zip(unique, counts):
        print(f"  {u}: {c:,}  ({100*c/n:.1f}%)")
    print(f"chosen_idx distribution:")
    unique, counts = np.unique(d["chosen_idx"], return_counts=True)
    for u, c in zip(unique, counts):
        print(f"  {u}: {c:,}  ({100*c/n:.1f}%)")

    # Per-feature stats over the FIRST successor (most relevant slice).
    feats0 = d["features"][:, 0, :]  # (n_records, n_features)
    print(f"\nfeature stats (across all records, successor[0]):")
    for i in range(d["n_features"]):
        col = feats0[:, i]
        print(
            f"  f[{i:2d}]: mean={col.mean():.4f} "
            f"std={col.std():.4f} "
            f"min={col.min():.4f} "
            f"max={col.max():.4f}"
        )

    if d["version"] == 2 and d["outcome_action"] is not None:
        oa = d["outcome_action"]
        tc = d["task_completed"]
        ht = d["agent_h_t1"]
        print(f"\noutcome fields (v2):")
        print(f"  outcome_action distribution:")
        for code, name in [(0, "FW"), (1, "CR"), (2, "CCR"), (3, "W")]:
            cnt = int((oa == code).sum())
            print(f"    {name} ({code}): {cnt:,}  ({100*cnt/n:.1f}%)")
        unknown = int((oa == -1).sum())  # 255 → -1 in int8
        if unknown:
            print(f"    UNKNOWN: {unknown:,}")
        print(
            f"  task_completed: {int(tc.sum()):,} of {n:,}  "
            f"({100*tc.sum()/n:.2f}%)"
        )
        print(
            f"  agent_h_t1: mean={ht.mean():.2f} std={ht.std():.2f} "
            f"min={int(ht.min())} max={int(ht.max())}"
        )


def main():
    if len(sys.argv) < 2:
        print("usage: parse_decisions.py <path-to-lscorer_dump.bin>")
        sys.exit(1)
    path = sys.argv[1]
    d = parse(path)
    summarize(d)


if __name__ == "__main__":
    main()
