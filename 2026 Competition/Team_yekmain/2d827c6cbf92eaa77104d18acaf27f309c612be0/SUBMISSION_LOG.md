# Submission Log

Use this file to map every submission result back to an exact commit.

## Best Known Official
- Tag:
- Commit:
- Submission ID:
- Submission time:
- Total tasks:
- Total score:
- Notes:

## Entries

| Date | Branch | Commit | Tag | Submission ID | Local signal | Official tasks | Official score | Result | Notes |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 2026-04-09 14:04 | main | 37391d1 | - | 69d787a22234752579405fc1 | - | - | - | FAILED | Build failure: SharedEnv.h members not in official framework; fixed in 28937da |
| 2026-04-10 | main | 28937da | - | pending | smoke test pass | pending | pending | pending | Fix: RuntimeConfig/Stats as static globals, restored RuntimeProfile, fixed pibt.cpp |

## Rules
- Every submission candidate must have a commit and a tag before it is pushed to `contest/main`.
- Keep `main` as the last best known official solution.
- Do risky work on `exp/*` branches.
- If an official result is worse, do not merge that branch into `main`.
- Tag every official improvement as `official-best-<score>-<date>`.
