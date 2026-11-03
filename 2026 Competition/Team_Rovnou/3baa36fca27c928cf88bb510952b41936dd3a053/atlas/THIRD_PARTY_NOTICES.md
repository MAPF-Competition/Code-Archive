# Atlas Third-Party Notices

This file is an **attribution notice only**. The Atlas binary has **no build-time or
run-time dependency** on the `./lllg` reference repository: it does not include a header
from `lllg/**`, does not link `lllg/build/lacam/liblacam.a` or any other `lllg` target,
does not add `lllg` as a submodule / CMake subdirectory / search path, and does not load
any model, table, configuration, or generated artifact from `lllg/**`. Atlas builds,
tests, benchmarks, and runs with `./lllg` absent. The dependency guard
(`atlas/tools/dependency_scan.sh`) enforces this; documentation mentions such as the one
below are attribution, never a code or build reference.

## Lifelong LaCAM with Local Guidance (LLLG)

The Atlas windowed-LaCAM + Local Guidance port under `atlas/joint/lllg/**` is a
**clean-room re-expression** whose design and control flow were informed by the reference
implementation cited here. Where a file substantially translates reference control flow it
is listed below.

- **Project:** Lifelong LaCAM with Local Guidance (LLLG)
- **Copyright:** © 2026 National Institute of Advanced Industrial Science and Technology (AIST)
- **License:** MIT License
- **Pinned reference commit:** `ae7d1bb6f79fd4dfae6a2b7c20e332c395fe8d26`
- **Paper:** arXiv:2605.16855 — "Lifelong LaCAM with Local Guidance for Lifelong MAPF"

### Reference files that informed the Atlas translation

| Reference file (at the pinned commit) | Atlas destination(s) |
|---|---|
| `lllg/lacam/src/lacam.cpp` | `atlas/joint/lllg/lacam_search.{h,cpp}`, `atlas/joint/lllg/constraint_tree.{h,cpp}` |
| `lllg/lacam/src/local_guide.cpp` | `atlas/joint/lllg/local_guidance.{h,cpp}`, `atlas/joint/lllg/guidance_search.{h,cpp}`, `atlas/joint/lllg/soft_reservations.{h,cpp}` |
| `lllg/lacam/src/lifelong_runner.cpp` | `atlas/joint/lllg/warm_start.{h,cpp}`, controller warm-start adapter |

The reference `lllg/lacam/src/pibt.cpp` is behavioral reference only and is **not** ported:
Atlas retains its own `atlas::pibt_step` as the sole successor generator and
`atlas::certify` as the sole safety authority.

### MIT License

```
MIT License

Copyright (c) 2026 National Institute of Advanced Industrial Science and Technology (AIST)

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
