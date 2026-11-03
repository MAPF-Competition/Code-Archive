# Where these numbers came from

The remote is an rsync target, not a git checkout, so `git rev-parse` there returns
nothing -- which is why the first COMMIT file was EMPTY. Asking the remote what commit it
is on was the wrong question anyway. The authoritative provenance is stamped INSIDE the
measured artifact: every run's log opens with

    [BUILD] stamp=<commit>-<UTC build time>

and that line is emitted by the binary that produced the numbers. It cannot drift from
them.

## What the artifacts say about themselves

* **96 / 96 arm logs carry a build stamp.**
* **Every one of them is commit `68aaae6`** -- the commit that retracted the global
  default and fixed the dead override and the double formula.
* **Within every comparison there is exactly ONE binary**: arm A and arm B share a build
  stamp, so the paired difference is a difference of ARMS, not of builds. (Across
  comparisons the timestamps differ, because each `remote-ab` invocation pushes and
  rebuilds; the COMMIT is identical throughout.)

| comparison | binaries | build stamp |
|---|---|---|
| game_AvC | 1 | `68aaae6-20260712T154935Z` |
| iron_mini_AvC | 1 | `68aaae6-20260712T155314Z` |
| maze_AvC | 1 | `68aaae6-20260712T154724Z` |
| random_AvB | 1 | `68aaae6-20260712T154448Z` |
| random_AvC | 1 | `68aaae6-20260712T154632Z` |
| random_BvC | 1 | `68aaae6-20260712T154541Z` |
| room_AvC | 1 | `68aaae6-20260712T154813Z` |
| warehouse_AvC | 1 | `68aaae6-20260712T160011Z` |

## And the evidence still describes HEAD

Since `68aaae6`, the only non-plan file to change is `atlas/tools/d2_gate.py` -- a
new analysis tool that is not linked into the binary. **No code that runs in the planner,
the executor or the bridge has changed.** So these numbers are not a historical curiosity;
they are the current stack's numbers, and `verify.sh` re-checks that claim every time it
runs.
