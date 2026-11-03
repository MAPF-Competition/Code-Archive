#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
scheduler="$root/src/TaskScheduler.cpp"
batch="$root/src/dp_fork/preopen_batch.h"
rematch="$root/src/dp_fork/preopen_rematch.h"
eligibility="$root/src/dp_fork/preopen_eligibility.h"

plan_line="$(rg -n '^void TaskScheduler::plan\(' "$scheduler" | cut -d: -f1)"
early_line="$(rg -n 'try_preopen_batch_plan\(env, proposed_schedule, endtime\)' \
  "$scheduler" | cut -d: -f1)"
legacy_line="$(rg -n 'if \(free_agents\.empty\(\) \|\| free_tasks\.empty\(\)\)' \
  "$scheduler" | cut -d: -f1)"

test -n "$plan_line"
test -n "$early_line"
test -n "$legacy_line"
test "$early_line" -gt "$plan_line"
test "$early_line" -lt "$legacy_line"
test "$(rg -c 'g_preopen_batch\.rematch\(' "$scheduler")" -eq 1
rg -Fq 'parallel_threads = resolved_thread_count()' "$batch"
rg -Fq 'compute_rematch(proposed, endtime, std::max(1, batch_n),' "$batch"
rg -Fq 'assignment_sa=1' "$batch"
rg -Fq 'last_chain_depth()' "$batch"
rg -Fq 'cursor_value() const' "$batch"
rg -Fq 'select_task_batch(tasks, agents, old_assignment, batch_limit)' "$rematch"
rg -Fq 'reset_chain_stats()' "$batch"
rg -Fq 'if (PreopenBatchGate::enabled(env))' "$scheduler"
rg -Fq 'onoff("preopen_batch", PreopenBatchGate::enabled(env))' "$scheduler"
rg -Fq 'merge_framework_completions(' "$batch"
rg -Fq 'merge_framework_completions(original, sched, work)' "$rematch"
rg -Fq 'PreopenBatchGate::batch_threads()' "$rematch"
rg -Fq 'preopen_explicit_parallel_target(env)' "$eligibility"

echo "preopen_batch_wiring_test: ok"
