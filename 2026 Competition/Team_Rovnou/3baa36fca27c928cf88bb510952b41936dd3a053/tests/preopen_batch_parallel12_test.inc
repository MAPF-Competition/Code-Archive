// Twelve-core cross-map batch-rematch regression fixtures. Included by
// preopen_batch_test.cpp so the protected build files remain untouched.

static void test_parallel12_crossmap_eligibility() {
    SharedEnvironment random =
        make_dims_env(64, 64, "random-64-64-10", 400);
    SharedEnvironment fulfill =
        make_dims_env(140, 500, "fulfill", 2500);

    assert(preopen_batch_eligible(&random) &&
           "the explicit default-OFF batch arm reaches random-400");
    assert(preopen_batch_eligible(&fulfill) &&
           "the explicit default-OFF batch arm reaches fulfill-2500");
}

struct Parallel12Result {
    std::vector<int> schedule;
    int workers = 0;
    int chains = 0;
    int transitions = 0;
    int unique_assignments = 0;
};

static Parallel12Result solve_parallel12_fixture(int threads) {
    constexpr int kAgents = 24;
    constexpr int kCols = 32;
    SharedEnvironment env = make_open_env(4, kCols, kAgents);
    for (int agent = 0; agent < kAgents; ++agent) {
        put_agent(env, L(kCols, agent + 1, 1));
        add_unopened(env, 100 + agent, L(kCols, agent + 1, 2));
    }

    std::vector<int> schedule(kAgents, -1);
    BatchPreopenRematch rematch;
    rematch.batch_n = 1;
    rematch.threads = threads;
    rematch.max_batches = 16;
    rematch.churn_budget = 0;
    rematch.ensure_init(&env);
    rematch.rematch(&env, schedule, far_future());
    return {
        schedule,
        rematch.last_worker_count(),
        rematch.last_chain_count(),
        rematch.last_chain_transitions(),
        rematch.last_unique_assignments(),
    };
}

static void test_twelve_worker_assignment_chains() {
    const auto serial = solve_parallel12_fixture(1);
    const auto parallel = solve_parallel12_fixture(12);

    assert(serial.workers == 1 &&
           "the serial control records exactly one reached worker");
    assert(serial.chains == 0 &&
           "the one-worker arm is the exact Hungarian reference");
    assert(parallel.workers == 12 &&
           "the twelve-core arm records twelve reached workers");
    assert(parallel.chains == 12 && parallel.transitions == 12 * 40 &&
           "the twelve-core arm runs twelve forty-transition chains");
    assert(parallel.unique_assignments > 12 &&
           "worker-local chains explore distinct assignments");
    assert(std::count_if(parallel.schedule.begin(), parallel.schedule.end(),
                         [](int task) { return task >= 0; }) == kAgents &&
           "the exact rematch assigns the full eligible fixture");
}
