# LORR26 Makefile
# Usage:
#   make build          - Build locally (macOS/Linux)
#   make docker-build   - Build inside Docker
#   make smoke          - Smoke benchmark (500 ticks, 1 problem)
#   make quick          - Quick benchmark (1000 ticks, 2 problems)
#   make medium         - Medium benchmark (2000 ticks, 4 problems)
#   make full           - Full benchmark (5000 ticks, 6 problems)
#   make baseline       - Record current as baseline (smoke)
#   make baseline-quick - Record current as baseline (quick)
#   make test           - Run unit tests
#   make clean          - Clean build artifacts
#   make docker-setup   - Setup Docker base image
#   make checkpoints    - List saved checkpoints
#   make history        - Show benchmark history
#
# Remote (ssh.almightty.org):
#   make remote-push        - Push code to remote
#   make remote-build       - Build on remote (Docker)
#   make remote-smoke       - Run smoke benchmark on remote
#   make remote-quick       - Run quick benchmark on remote
#   make remote-medium      - Run medium benchmark on remote
#   make remote-full        - Run full benchmark on remote
#   make remote-fetch       - Fetch results from remote to local
#   make remote-planviz-*   - Fetch results + run planviz locally

.PHONY: build docker-build smoke quick medium full baseline baseline-quick \
        smoke-local quick-local medium-local full-local \
        quick-parallel medium-parallel full-parallel \
        test clean docker-setup checkpoints history compile-check \
        bench-random bench-warehouse bench-paris bench-brc202d \
        bench-sortation bench-warehouse-large \
        planviz-random planviz-warehouse planviz-paris planviz-brc202d \
        planviz-sortation planviz-warehouse-large \
        remote-push remote-build remote-smoke remote-quick remote-medium \
        remote-full remote-fetch remote-results \
        remote-planviz-random remote-planviz-warehouse remote-planviz-paris \
        remote-planviz-brc202d remote-planviz-sortation remote-planviz-warehouse-large

# --------------- Remote Config ---------------

REMOTE_HOST ?= ekusiadadus@ssh.almightty.org
REMOTE_DIR  ?= ~/LORR26_ekusiadadus
RSYNC       ?= $(shell which /opt/homebrew/bin/rsync 2>/dev/null || which rsync)
RSYNC_OPTS  ?= -avz --delete \
               --exclude='build/' --exclude='docker-build/' \
               --exclude='.git/' --exclude='PlanViz/venv/' --exclude='results/' \
               --exclude='__pycache__/'

# --------------- Build ---------------

build:
	./compile.sh

docker-build:
	docker run --rm -v "$(shell pwd):/MAPF/codes" -w /MAPF/codes lorr26_base rm -f docker-build/CMakeCache.txt 2>/dev/null || true
	./scripts/bench.sh --compile-only

# --------------- Benchmarks ---------------

smoke:
	./scripts/bench.sh --suite smoke

quick:
	./scripts/bench.sh --suite quick

medium:
	./scripts/bench.sh --suite medium

full:
	./scripts/bench.sh --suite full

# Parallel variants (run problems concurrently)
quick-parallel:
	./scripts/bench.sh --suite quick --parallel

medium-parallel:
	./scripts/bench.sh --suite medium --parallel

full-parallel:
	./scripts/bench.sh --suite full --parallel

# Local variants (no Docker)
smoke-local:
	./scripts/bench.sh --suite smoke --local

quick-local:
	./scripts/bench.sh --suite quick --local

medium-local:
	./scripts/bench.sh --suite medium --local

full-local:
	./scripts/bench.sh --suite full --local

# Benchmark with checkpoint save
smoke-save:
	./scripts/bench.sh --suite smoke --save "$(or $(NAME),smoke_$(shell date +%H%M%S))"

quick-save:
	./scripts/bench.sh --suite quick --save "$(or $(NAME),quick_$(shell date +%H%M%S))"

medium-save:
	./scripts/bench.sh --suite medium --save "$(or $(NAME),medium_$(shell date +%H%M%S))"

full-save:
	./scripts/bench.sh --suite full --save "$(or $(NAME),full_$(shell date +%H%M%S))"

# --------------- Baselines ---------------

baseline:
	./scripts/bench.sh --suite smoke --baseline

baseline-quick:
	./scripts/bench.sh --suite quick --baseline

baseline-full:
	./scripts/bench.sh --suite full --baseline

# --------------- Single Problem ---------------

bench-random:
	./scripts/bench.sh --problem random_32_32_20_100 $(if $(TICKS),--ticks $(TICKS))

bench-warehouse:
	./scripts/bench.sh --problem warehouse_small_200 $(if $(TICKS),--ticks $(TICKS))

bench-paris:
	./scripts/bench.sh --problem paris_1_256_250 $(if $(TICKS),--ticks $(TICKS))

bench-brc202d:
	./scripts/bench.sh --problem brc202d_500 $(if $(TICKS),--ticks $(TICKS))

bench-sortation:
	./scripts/bench.sh --problem sortation_large_2000 $(if $(TICKS),--ticks $(TICKS))

bench-warehouse-large:
	./scripts/bench.sh --problem warehouse_large_5000 $(if $(TICKS),--ticks $(TICKS))

# --------------- PlanViz ---------------

PLANVIZ_CMD = cd PlanViz && venv/bin/python3 script/run.py
PLANVIZ_BINARY = build/lifelong
PLANVIZ_TICKS ?= 500
PLANVIZ_RESULTS = results/planviz

# Launch PlanViz from existing result files (no build needed)
planviz-random:
	$(PLANVIZ_CMD) --map ../example_problems/random.domain/maps/random-32-32-20.map --plan ../results/planviz_random.json

planviz-warehouse:
	$(PLANVIZ_CMD) --map ../example_problems/warehouse.domain/maps/warehouse_small.map --plan ../results/planviz_warehouse_small.json

planviz-paris:
	$(PLANVIZ_CMD) --map ../example_problems/city.domain/maps/Paris_1_256.map --plan ../results/planviz_paris.json

planviz-brc202d:
	$(PLANVIZ_CMD) --map ../example_problems/game.domain/maps/brc202d.map --plan ../results/planviz_brc202d.json

planviz-sortation:
	$(PLANVIZ_CMD) --map ../example_problems/warehouse.domain/maps/sortation_large.map --plan ../results/planviz_sortation.json

planviz-warehouse-large:
	$(PLANVIZ_CMD) --map ../example_problems/warehouse.domain/maps/warehouse_large.map --plan ../results/planviz_warehouse_large.json

# --------------- Remote (ssh.almightty.org) ---------------

remote-push:
	@echo "==> Pushing code to $(REMOTE_HOST):$(REMOTE_DIR)"
	$(RSYNC) $(RSYNC_OPTS) ./ $(REMOTE_HOST):$(REMOTE_DIR)/

remote-build: remote-push
	@echo "==> Building on remote (Docker)"
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && ./scripts/bench.sh --compile-only"

remote-smoke: remote-push
	@echo "==> Running smoke benchmark on remote"
	ssh -t $(REMOTE_HOST) "cd $(REMOTE_DIR) && ./scripts/bench.sh --suite smoke"

remote-quick: remote-push
	@echo "==> Running quick benchmark on remote"
	ssh -t $(REMOTE_HOST) "cd $(REMOTE_DIR) && ./scripts/bench.sh --suite quick"

remote-medium: remote-push
	@echo "==> Running medium benchmark on remote"
	ssh -t $(REMOTE_HOST) "cd $(REMOTE_DIR) && ./scripts/bench.sh --suite medium"

remote-full: remote-push
	@echo "==> Running full benchmark on remote"
	ssh -t $(REMOTE_HOST) "cd $(REMOTE_DIR) && ./scripts/bench.sh --suite full"

remote-quick-parallel: remote-push
	@echo "==> Running quick-parallel benchmark on remote"
	ssh -t $(REMOTE_HOST) "cd $(REMOTE_DIR) && ./scripts/bench.sh --suite quick --parallel"

remote-medium-parallel: remote-push
	@echo "==> Running medium-parallel benchmark on remote"
	ssh -t $(REMOTE_HOST) "cd $(REMOTE_DIR) && ./scripts/bench.sh --suite medium --parallel"

remote-full-parallel: remote-push
	@echo "==> Running full-parallel benchmark on remote"
	ssh -t $(REMOTE_HOST) "cd $(REMOTE_DIR) && ./scripts/bench.sh --suite full --parallel"

remote-bench:
	@echo "==> Running single problem on remote: $(PROBLEM)"
	ssh -t $(REMOTE_HOST) "cd $(REMOTE_DIR) && ./scripts/bench.sh --problem $(PROBLEM) $(if $(TICKS),--ticks $(TICKS))"

remote-fetch:
	@echo "==> Fetching results from $(REMOTE_HOST)"
	$(RSYNC) -avz $(REMOTE_HOST):$(REMOTE_DIR)/results/ ./results/

remote-results: remote-fetch results-latest

# Remote planviz: fetch results then visualize locally
remote-planviz-random: remote-fetch planviz-random
remote-planviz-warehouse: remote-fetch planviz-warehouse
remote-planviz-paris: remote-fetch planviz-paris
remote-planviz-brc202d: remote-fetch planviz-brc202d
remote-planviz-sortation: remote-fetch planviz-sortation
remote-planviz-warehouse-large: remote-fetch planviz-warehouse-large

remote-ssh:
	@echo "==> Connecting to $(REMOTE_HOST)"
	ssh $(REMOTE_HOST)

remote-status:
	@echo "==> Remote disk and process status"
	ssh $(REMOTE_HOST) "df -h ~ && echo '---' && ps aux | grep -E 'bench|lifelong' | grep -v grep || echo 'No benchmarks running'"

# --------------- Tests ---------------

test: build
	cd build && ctest --output-on-failure

# Standalone tests: header-only modules, no cmake/boost dependency.
# Each test is a self-contained .cpp that compiles and runs independently.
test-standalone:
	@echo "=== Standalone Tests ==="
	@g++ -std=c++17 -O2 -I window_planner tests/corridor_admission_rollback_test.cpp -o /tmp/ca_test && /tmp/ca_test
	@g++ -std=c++17 -O2 -I window_planner tests/forked_pibt_rollback_test.cpp -o /tmp/fp_test && /tmp/fp_test
	@g++ -std=c++17 -O2 tests/mouth_queue_intent_test.cpp -o /tmp/mq_test && /tmp/mq_test
	@g++ -std=c++17 -O2 -I window_planner tests/capacity_estimator_test.cpp -o /tmp/ce_test && /tmp/ce_test
	@g++ -std=c++17 -O2 -I window_planner tests/serving_window_test.cpp -o /tmp/sw_test && /tmp/sw_test
	@g++ -std=c++17 -O2 -I window_planner tests/serving_window_v2_test.cpp -o /tmp/swv2_test && /tmp/swv2_test
	@g++ -std=c++17 -O2 -I window_planner tests/hotspot_repair_test.cpp -o /tmp/hr_test && /tmp/hr_test
	@g++ -std=c++17 -O2 -I window_planner tests/fw_serving_alignment_test.cpp -o /tmp/fa_test && /tmp/fa_test
	@g++ -std=c++17 -O2 -I window_planner tests/corridor_metrics_test.cpp -o /tmp/cm_test && /tmp/cm_test
	@g++ -std=c++17 -O2 -I window_planner tests/adaptive_guide_cost_test.cpp -o /tmp/ag_test && /tmp/ag_test
	@g++ -std=c++17 -O2 -I window_planner tests/hotspot_solver_test.cpp -o /tmp/hs_test && /tmp/hs_test
	@g++ -std=c++17 -O2 -I window_planner tests/neighborhood_solver_test.cpp -o /tmp/ns_test && /tmp/ns_test
	@g++ -std=c++17 -O2 -I window_planner tests/hotspot_seed_planner_test.cpp -o /tmp/sp_test && /tmp/sp_test
	@g++ -std=c++17 -O2 -I window_planner tests/pibt_preference_test.cpp -o /tmp/pp_test && /tmp/pp_test
	@g++ -std=c++17 -O2 -I window_planner tests/macro_scorer_test.cpp -o /tmp/ms_test && /tmp/ms_test
	@g++ -std=c++17 -O2 -I window_planner tests/execution_aware_test.cpp -o /tmp/ea_test && /tmp/ea_test
	@g++ -std=c++17 -O2 -I window_planner tests/hotspot_joint_solver_test.cpp -o /tmp/js_test && /tmp/js_test
	@g++ -std=c++17 -O2 tests/scheduler_surcharge_test.cpp -o /tmp/ss_test && /tmp/ss_test
	@g++ -std=c++17 -O2 -I inc tests/scheduler_eta_test.cpp -o /tmp/eta_test && /tmp/eta_test
	@echo "=== All Standalone Tests Passed ==="

test-docker: docker-build
	docker run --rm \
		-v "$(shell pwd):/MAPF/codes" \
		-w /MAPF/codes \
		lorr26_base \
		bash -c "cd docker-build && ctest --output-on-failure"

# --------------- Checkpoints ---------------

checkpoints:
	./scripts/checkpoint.sh list

history:
	./scripts/checkpoint.sh history

checkpoint-show:
	./scripts/checkpoint.sh show $(NAME)

checkpoint-compare:
	./scripts/checkpoint.sh compare $(A) $(B)

checkpoint-delete:
	./scripts/checkpoint.sh delete $(NAME)

# --------------- Setup & Clean ---------------

docker-setup:
	./scripts/setup_docker.sh

clean:
	rm -rf build/

docker-clean:
	rm -rf docker-build/

clean-all: clean docker-clean

# --------------- Results Parsing ---------------

results-latest:
	python3 scripts/parse_output.py --checkpoint results/latest

results-baseline:
	python3 scripts/parse_output.py --checkpoint results/baseline

results-compare:
	python3 scripts/parse_output.py --checkpoint results/latest --baseline results/baseline

# --------------- Help ---------------

help:
	@echo "LORR26 Makefile Commands:"
	@echo ""
	@echo "  Build:"
	@echo "    make build            Build locally (macOS/Linux)"
	@echo "    make docker-build     Build inside Docker"
	@echo ""
	@echo "  Benchmark Suites:"
	@echo "    make smoke            Smoke test (500 ticks, random only)"
	@echo "    make quick            Quick test (1000 ticks, random + warehouse)"
	@echo "    make medium           Medium test (2000 ticks, 4 problems)"
	@echo "    make full             Full test (5000 ticks, all 6 problems)"
	@echo "    make <suite>-save NAME=xxx  Save checkpoint with name"
	@echo "    make quick-parallel       Quick test (parallel execution)"
	@echo "    make medium-parallel      Medium test (parallel execution)"
	@echo "    make full-parallel        Full test (parallel execution)"
	@echo ""
	@echo "  Single Problem:         (optional: TICKS=N)"
	@echo "    make bench-random"
	@echo "    make bench-warehouse"
	@echo "    make bench-paris"
	@echo "    make bench-brc202d"
	@echo "    make bench-sortation"
	@echo "    make bench-warehouse-large"
	@echo ""
	@echo "  PlanViz (visualize latest results):"
	@echo "    make planviz-random"
	@echo "    make planviz-warehouse"
	@echo "    make planviz-paris"
	@echo "    make planviz-brc202d"
	@echo "    make planviz-sortation"
	@echo "    make planviz-warehouse-large"
	@echo ""
	@echo "  Baselines:"
	@echo "    make baseline         Record smoke as baseline"
	@echo "    make baseline-quick   Record quick as baseline"
	@echo "    make baseline-full    Record full as baseline"
	@echo ""
	@echo "  Tests:"
	@echo "    make test             Run unit tests (local build)"
	@echo "    make test-docker      Run unit tests (Docker)"
	@echo ""
	@echo "  Checkpoints:"
	@echo "    make checkpoints                List all"
	@echo "    make checkpoint-show NAME=xxx   Show details"
	@echo "    make checkpoint-compare A=x B=y Compare two"
	@echo "    make history                    Show CSV history"
	@echo ""
	@echo "  Setup:"
	@echo "    make docker-setup     Build Docker base image"
	@echo "    make clean            Clean local build"
	@echo "    make docker-clean     Clean Docker build"
	@echo ""
	@echo "  Remote (ssh.almightty.org):"
	@echo "    make remote-push              Push code to remote"
	@echo "    make remote-build             Build on remote (Docker)"
	@echo "    make remote-smoke             Smoke benchmark on remote"
	@echo "    make remote-quick             Quick benchmark on remote"
	@echo "    make remote-medium            Medium benchmark on remote"
	@echo "    make remote-full              Full benchmark on remote"
	@echo "    make remote-full-parallel     Full parallel on remote"
	@echo "    make remote-fetch             Fetch results to local"
	@echo "    make remote-results           Fetch + show latest results"
	@echo "    make remote-planviz-random    Fetch + planviz random"
	@echo "    make remote-planviz-warehouse Fetch + planviz warehouse"
	@echo "    make remote-status            Check remote status"
	@echo "    make remote-ssh               SSH into remote"
	@echo ""
	@echo "  Results:"
	@echo "    make results-latest   Show latest results"
	@echo "    make results-baseline Show baseline results"
	@echo "    make results-compare  Compare latest vs baseline"
