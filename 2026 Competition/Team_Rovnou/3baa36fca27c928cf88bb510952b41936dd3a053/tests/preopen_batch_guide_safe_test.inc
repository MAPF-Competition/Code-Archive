// Guide-safe batch-rematch regression fixtures. Included by
// preopen_batch_test.cpp so the existing repo-native target discovers them
// without changing protected build files.

static void test_postsolve_churn_budget_prefers_highest_gain() {
    const int cols = 100;
    SharedEnvironment env = make_open_env(4, cols, 2);
    put_agent(env, L(cols, 10, 1));
    put_agent(env, L(cols, 80, 1));

    add_unopened(env, 100, L(cols, 30, 1));  // a0 keep d20
    add_unopened(env, 101, L(cols, 50, 1));  // a1 keep d30
    add_unopened(env, 200, L(cols, 20, 1));  // a0 switch d10: gain 10
    add_unopened(env, 201, L(cols, 81, 1));  // a1 switch d1: gain 29

    std::vector<int> sched = {100, 101};
    BatchPreopenRematch rematch;
    rematch.pickup_lock_dist = 0;
    rematch.switch_margin = 0.0;
    rematch.batch_n = 1;
    rematch.threads = 1;
    rematch.churn_budget = 1;
    rematch.ensure_init(&env);
    rematch.rematch(&env, sched, far_future());

    assert(sched[0] == 100 && sched[1] == 201 &&
           "guide-safe budget is applied after solving: the highest-gain "
           "working-goal change wins, not the first rotated agent");
    assert(has_no_duplicate(sched));
}

static void test_churn_budget_never_splits_a_task_swap() {
    const int cols = 80;
    SharedEnvironment env = make_open_env(4, cols, 2);
    put_agent(env, L(cols, 10, 1));
    put_agent(env, L(cols, 60, 1));
    add_unopened(env, 100, L(cols, 61, 1));  // a0 owns, a1 wants
    add_unopened(env, 101, L(cols, 11, 1));  // a1 owns, a0 wants

    const std::vector<int> input = {100, 101};
    std::vector<int> sched = input;
    BatchPreopenRematch rematch;
    rematch.pickup_lock_dist = 0;
    rematch.switch_margin = 0.0;
    rematch.batch_n = 2;
    rematch.threads = 1;
    rematch.churn_budget = 1;
    rematch.ensure_init(&env);
    rematch.rematch(&env, sched, far_future());

    assert(sched == input &&
           "a two-agent task-swap component is rejected whole when only one "
           "guide invalidation credit remains");
    assert(has_no_duplicate(sched));
}

static void test_churn_budget_maximizes_total_atomic_gain() {
    const std::vector<int> original = {100, 101, 102, 103};
    const std::vector<int> tentative = {101, 100, 202, 203};
    const std::vector<double> original_cost = {50.0, 50.0, 60.0, 59.0};
    const std::vector<double> tentative_cost = {15.0, 15.0, 0.0, 0.0};

    const auto result = dp_fork::preopen::commit_with_churn_budget(
        original, tentative, original_cost, tentative_cost, 2);
    assert((result.schedule == std::vector<int>{100, 101, 202, 203}) &&
           "budget two must choose two independent gains 60+59, not the "
           "first two-agent atomic swap whose total gain is only 70");
    assert(result.invalidated_guides == 2);
}

static void test_delayed_holder_is_donor_only() {
    const int cols = 100;
    SharedEnvironment env = make_open_env(4, cols, 2);
    put_agent(env, L(cols, 5, 1));
    put_agent(env, L(cols, 90, 1));
    env.curr_states[0].delay.inDelay = true;

    add_unopened(env, 100, L(cols, 91, 1));  // delayed a0 owns; mobile a1 d1
    add_unopened(env, 101, L(cols, 6, 1));   // tempting task beside delayed a0

    std::vector<int> sched = {100, -1};
    BatchPreopenRematch rematch;
    rematch.pickup_lock_dist = 0;
    rematch.switch_margin = 0.0;
    rematch.batch_n = 2;
    rematch.threads = 1;
    rematch.churn_budget = 1;
    rematch.ensure_init(&env);
    rematch.rematch(&env, sched, far_future());

    assert(sched[0] == -1 && sched[1] == 100 &&
           "a delayed unopened-task holder donates its task to a mobile "
           "receiver and must never receive another task in the same solve");
    assert(has_no_duplicate(sched));
}

static void test_free_assignments_do_not_consume_churn_budget() {
    const int cols = 40;
    SharedEnvironment env = make_open_env(4, cols, 3);
    put_agent(env, L(cols, 5, 1));
    put_agent(env, L(cols, 15, 1));
    put_agent(env, L(cols, 25, 1));
    add_unopened(env, 100, L(cols, 6, 1));
    add_unopened(env, 101, L(cols, 16, 1));
    add_unopened(env, 102, L(cols, 26, 1));

    std::vector<int> sched = {-1, -1, -1};
    BatchPreopenRematch rematch;
    rematch.batch_n = 3;
    rematch.threads = 1;
    rematch.churn_budget = 1;
    rematch.ensure_init(&env);
    rematch.rematch(&env, sched, far_future());

    assert((sched == std::vector<int>{100, 101, 102}) &&
           "new assignments have no working guide to invalidate and therefore "
           "must not consume the churn budget");
}

static void test_delayed_opened_task_stays_locked() {
    const int cols = 30;
    SharedEnvironment env = make_open_env(4, cols, 2);
    put_agent(env, L(cols, 5, 1));
    put_agent(env, L(cols, 20, 1));
    env.curr_states[0].delay.inDelay = true;
    add_opened(env, 100, L(cols, 5, 1), L(cols, 7, 1));
    add_unopened(env, 101, L(cols, 21, 1));

    std::vector<int> sched = {100, -1};
    BatchPreopenRematch rematch;
    rematch.batch_n = 2;
    rematch.threads = 1;
    rematch.churn_budget = 1;
    rematch.ensure_init(&env);
    rematch.rematch(&env, sched, far_future());

    assert((sched == std::vector<int>{100, 101}) &&
           "delay rescue never moves a task after its first errand opened");
}

static void test_guide_safe_churn_default_and_override() {
    assert(PreopenBatchGate::parse_churn_budget(nullptr) == 32);
    assert(PreopenBatchGate::parse_churn_budget("") == 32);
    assert(PreopenBatchGate::parse_churn_budget("7") == 7);
    assert(PreopenBatchGate::parse_churn_budget("0") == 0 &&
           "an explicit zero preserves the unlimited legacy research arm");
    assert(PreopenBatchGate::parse_churn_budget("-9") == 0);
}

static void test_framework_completion_during_window_wins_commit() {
    const std::vector<int> entry = {490, -1, 700};
    const std::vector<int> framework_now = {-1, -1, 700};

    const std::vector<int> moved_completed_task = {101, 490, 700};
    const auto moved = dp_fork::preopen::merge_framework_completions(
        entry, framework_now, moved_completed_task);
    assert((moved == std::vector<int>{101, -1, 700}) &&
           "a task completed while the scheduler was running must be removed "
           "from every tentative owner, while a fresh replacement assignment "
           "to the newly free agent remains valid");

    const std::vector<int> stale_keep = {490, -1, 700};
    const auto kept = dp_fork::preopen::merge_framework_completions(
        entry, framework_now, stale_keep);
    assert((kept == std::vector<int>{-1, -1, 700}) &&
           "copy-to-swap commit must not resurrect the completed incumbent "
           "that the framework cleared during the planning window");
}
