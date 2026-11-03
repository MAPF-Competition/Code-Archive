# LORR26 Makefile
# Usage:
#   make build          - Build locally via compile.sh (submission-identical)
#   make docker-build   - Build inside Docker (score binary via compile.sh)
#   make smoke          - Smoke benchmark (500 ticks, 1 problem)
#   make quick          - Quick benchmark (3000 ticks, 2 problems)
#   make medium         - Medium benchmark (2000 ticks, 4 problems)
#   make full           - Full benchmark (5000 ticks, 7 problems)
#   make <map>          - Single map by name: random warehouse city game maze
#                         room iron iron-mini fulfill(=warehouse) orz(=game)
#   make remote-<map>   - Same, on the remote (e.g. make remote-iron-mini)
#   make iron-cap-sweep - Sweep LORR_CAP on full iron (10k agents)
#   make baseline       - Record current as baseline (smoke)
#   make baseline-quick - Record current as baseline (quick)
#   make test           - Run unit tests
#   make clean          - Clean build artifacts
#   make docker-setup   - Setup Docker base image
#   make checkpoints    - List saved checkpoints
#   make history        - Show benchmark history
#
# Flags:
#   ALLOW_DIRTY=1       - Allow benchmarking a dirty work tree
#   TICKDUMP=0          - Disable the default benchmark KPI tickdump binary and
#                         run the score-style Release binary instead
#   TICKS=N             - Override benchmark ticks where supported
#   IRON_CAPS='...'     - Override caps for iron-cap-sweep
#
# Remote (ssh.almightty.org):
#   make remote-push        - Push code to remote (records local git provenance)
#   make remote-build       - Build on remote (native; REMOTE_BENCH_LOCAL=0 for Docker)
#   make remote-smoke       - Run smoke benchmark on remote
#   make remote-quick       - Run quick benchmark on remote
#   make remote-medium      - Run medium benchmark on remote
#   make remote-full        - Run full benchmark on remote
#   make remote-fetch       - Fetch results from remote to local
#   make remote-planviz-*   - Fetch results + run planviz locally

.PHONY: build docker-build smoke quick medium full baseline baseline-quick \
        baseline-full smoke-local quick-local medium-local full-local \
        smoke-save quick-save medium-save full-save \
        quick-parallel medium-parallel full-parallel \
        test test-standalone contract-test test-docker harness-guard clean docker-setup checkpoints \
        history checkpoint-show checkpoint-compare checkpoint-delete \
        bench-random bench-warehouse bench-city bench-game \
        bench-maze bench-room bench-iron iron-cap-sweep \
        bench-h bench-lanes bench-l4 bench-sched bench-exec \
        gg-solver layer-check layer-bench-smoke arena arena-race \
        planviz-random planviz-warehouse planviz-city planviz-game \
        planviz-maze planviz-room planviz-iron planviz-iron-mini \
        planviz-bos planviz-fulfill planviz-orz planviz-rand \
        atlas-viz-maze atlas-viz-room atlas-viz-random \
        atlas-viz-fulfill atlas-viz-orz atlas-viz-iron-mini \
        remote-push remote-build remote-smoke remote-quick remote-medium \
        remote-full remote-fetch remote-fetch-quiet remote-fetch-latest remote-results \
        remote-quick-parallel remote-medium-parallel remote-full-parallel \
        remote-bench remote-bench-random remote-bench-warehouse \
        remote-bench-problem-check \
        remote-bench-city remote-bench-game remote-bench-maze \
        remote-bench-room remote-bench-iron remote-bench-iron-mini \
        remote-bench-iron-proxy-3000 remote-bench-iron-proxy-4000 \
        remote-bench-iron-proxy-6000 remote-iron-cap-sweep \
        remote-ab remote-ssh remote-status \
        remote-planviz-random remote-planviz-warehouse remote-planviz-city \
        remote-planviz-game remote-planviz-maze remote-planviz-room \
        remote-planviz-iron remote-planviz-iron-mini \
        remote-planviz-bos remote-planviz-fulfill remote-planviz-orz remote-planviz-rand \
        debug-build asan-build profile-build tick-dump-build all-debug-build \
        debug-run asan-run tick-dump-run liveviz dashboard dashboard-import \
        results-latest results-baseline results-compare help \
        docker-clean clean-all \
        random warehouse city game maze room iron iron-mini \
        iron-proxy-3000 iron-proxy-4000 iron-proxy-6000 \
        fulfill orz bos rand \
        remote-random remote-warehouse remote-city remote-game remote-maze \
        remote-room remote-iron remote-iron-mini \
        remote-iron-proxy-3000 remote-iron-proxy-4000 remote-iron-proxy-6000 \
        remote-fulfill remote-orz remote-bos remote-rand

# --------------- Flags ---------------

ALLOW_DIRTY ?= 0
ifeq ($(ALLOW_DIRTY),1)
DIRTY_FLAG := --allow-dirty
else
DIRTY_FLAG :=
endif

# Bench runs default to the instrumented tickdump binary so quick/smoke reports
# include native per-tick position, STOP-reason, and candidate-window KPIs.
# Score/evaluation builds do not use these targets and keep ENABLE_TICK_DUMP
# OFF through compile.sh/CMake defaults.
TICKDUMP ?= 1
ifeq ($(TICKDUMP),1)
TICKDUMP_FLAG := --tickdump
else
TICKDUMP_FLAG :=
endif

# Bench profiling is default-on inside scripts/bench.sh for KPI capture only.
# PROFILE=0 disables the wrapper child-env LORR_PROF; score/eval never uses it.
PROFILE_FLAG := $(if $(filter 0 off false no,$(PROFILE)),--no-profile,$(if $(PROFILE),--profile,))
BENCH_FLAGS := $(DIRTY_FLAG) $(TICKDUMP_FLAG) $(PROFILE_FLAG)
SMOKE_TICKS ?= $(or $(TICKS),500)
QUICK_TICKS ?= $(or $(TICKS),3000)
MEDIUM_TICKS ?= $(or $(TICKS),2000)
FULL_TICKS ?= $(or $(TICKS),5000)
IRON_SWEEP_TICKS ?= $(or $(TICKS),3000)
IRON_SWEEP_SEEDS ?= $(or $(SEEDS),1)
IRON_CAPS ?= $(or $(CAPS),600 800 1000 1200 1600 2000 2400 3200)
IRON_SWEEP_MEM ?= $(or $(MEM),12g)
IRON_SWEEP_RUN_NAME ?= $(or $(RUN_NAME),latest)
# Optional D1 overrides: target the iron_mini (2000-agent) proxy that fits the
# 19GB dev host and/or build the tickdump binary so the SolverStats ss_*
# STOP-reason split emits. Empty by default => the sweep stays the 10k iron
# score-build sweep. Usage: make remote-iron-cap-sweep IRON_SWEEP_PROBLEM=iron_mini IRON_SWEEP_TICKDUMP=1 ...
IRON_SWEEP_PROBLEM ?=
IRON_SWEEP_TICKDUMP ?=
IRON_SWEEP_PROBLEM_FLAG := $(if $(IRON_SWEEP_PROBLEM),--problem $(IRON_SWEEP_PROBLEM),)
IRON_SWEEP_TICKDUMP_FLAG := $(if $(IRON_SWEEP_TICKDUMP),--tickdump,)

# --------------- Remote Config ---------------

REMOTE_HOST ?= ekusiadadus@ssh.almightty.org
REMOTE_DIR  ?= ~/LORR26_ekusiadadus
REMOTE_BENCH_LOCAL ?= 1
REMOTE_LOCAL_FLAG := $(if $(filter 0 off false no,$(REMOTE_BENCH_LOCAL)),,--local)
RSYNC       ?= $(shell which /opt/homebrew/bin/rsync 2>/dev/null || which rsync)
# Exclude ALL build dirs (mirrors .gitignore: build*, *-build/, cmake-build-*/).
# Critical: Docker builds create root-owned build dirs (e.g. build_sa) on the
# remote. If --delete tries to remove them it hits "Permission denied" and rsync
# exits 23, aborting remote-push. Underscore variants (build_sa, build_check)
# must be excluded too -- 'build-*/' alone (hyphen) does NOT match them.
# Code-Archive (2.9G) and box_results (1.1G) are gitignored ARTIFACT dirs, not sources, and neither
# was excluded: a dry run of this rsync reports `total size 5,502,087,317` -- 5.5GB, of which the
# repository's actual source is a few megabytes. On a tunnel that already drops rsync mid-transfer
# that is the difference between a push and a hang. They are excluded by NAME rather than by
# `--filter=':- .gitignore'`, because atlas/tools/SOURCE_STAMP is ALSO gitignored and the remote
# cannot measure without it.
RSYNC_OPTS  ?= -avz --delete \
               --exclude='build*/' --exclude='*-build/' --exclude='cmake-build-*/' \
               --exclude='.git/' --exclude='PlanViz/venv/' --exclude='results/' \
               --exclude='__pycache__/' \
               --exclude='.claude/' \
               --exclude='PlanViz/' \
               --exclude='**.log' \
               --exclude='lacam3/' \
               --exclude='cdk/' \
               --exclude='.venv/' \
               --exclude='node_modules/' \
               --exclude='Code-Archive/' --exclude='box_results/'

# --------------- Build ---------------

build:
	./compile.sh

docker-build:
	bash ./scripts/bench.sh --compile-only $(DIRTY_FLAG)

# --------------- Benchmarks ---------------

smoke:
	bash ./scripts/bench.sh --suite smoke --ticks $(SMOKE_TICKS) $(BENCH_FLAGS)

quick:
	bash ./scripts/bench.sh --suite quick --ticks $(QUICK_TICKS) $(DIRTY_FLAG) $(TICKDUMP_FLAG) $(PROFILE_FLAG)

medium:
	bash ./scripts/bench.sh --suite medium --ticks $(MEDIUM_TICKS) $(BENCH_FLAGS)

full:
	bash ./scripts/bench.sh --suite full --ticks $(FULL_TICKS) $(BENCH_FLAGS)

# Parallel variants (run problems concurrently)
quick-parallel:
	bash ./scripts/bench.sh --suite quick --ticks $(QUICK_TICKS) --parallel $(BENCH_FLAGS)

medium-parallel:
	bash ./scripts/bench.sh --suite medium --ticks $(MEDIUM_TICKS) --parallel $(BENCH_FLAGS)

full-parallel:
	bash ./scripts/bench.sh --suite full --ticks $(FULL_TICKS) --parallel $(BENCH_FLAGS)

# Local variants (no Docker)
smoke-local:
	bash ./scripts/bench.sh --suite smoke --ticks $(SMOKE_TICKS) --local $(BENCH_FLAGS)

quick-local:
	bash ./scripts/bench.sh --suite quick --ticks $(QUICK_TICKS) --local $(BENCH_FLAGS)

medium-local:
	bash ./scripts/bench.sh --suite medium --ticks $(MEDIUM_TICKS) --local $(BENCH_FLAGS)

full-local:
	bash ./scripts/bench.sh --suite full --ticks $(FULL_TICKS) --local $(BENCH_FLAGS)

# Benchmark with checkpoint save
smoke-save:
	bash ./scripts/bench.sh --suite smoke --ticks $(SMOKE_TICKS) --save "$(or $(NAME),smoke_$(shell date +%H%M%S))" $(BENCH_FLAGS)

quick-save:
	bash ./scripts/bench.sh --suite quick --ticks $(QUICK_TICKS) --save "$(or $(NAME),quick_$(shell date +%H%M%S))" $(BENCH_FLAGS)

medium-save:
	bash ./scripts/bench.sh --suite medium --ticks $(MEDIUM_TICKS) --save "$(or $(NAME),medium_$(shell date +%H%M%S))" $(BENCH_FLAGS)

full-save:
	bash ./scripts/bench.sh --suite full --ticks $(FULL_TICKS) --save "$(or $(NAME),full_$(shell date +%H%M%S))" $(BENCH_FLAGS)

# --------------- Baselines ---------------

baseline:
	bash ./scripts/bench.sh --suite smoke --ticks $(SMOKE_TICKS) --baseline $(DIRTY_FLAG) $(PROFILE_FLAG)

baseline-quick:
	bash ./scripts/bench.sh --suite quick --ticks $(QUICK_TICKS) --baseline $(DIRTY_FLAG) $(PROFILE_FLAG)

baseline-full:
	bash ./scripts/bench.sh --suite full --ticks $(FULL_TICKS) --baseline $(DIRTY_FLAG) $(PROFILE_FLAG)

# --------------- Single Problem ---------------
# Names must match bench.sh get_input_file().

bench-random:
	bash ./scripts/bench.sh --problem random $(if $(TICKS),--ticks $(TICKS)) $(BENCH_FLAGS)

bench-warehouse:
	bash ./scripts/bench.sh --problem warehouse $(if $(TICKS),--ticks $(TICKS)) $(BENCH_FLAGS)

bench-city:
	bash ./scripts/bench.sh --problem city $(if $(TICKS),--ticks $(TICKS)) $(BENCH_FLAGS)

bench-game:
	bash ./scripts/bench.sh --problem game $(if $(TICKS),--ticks $(TICKS)) $(BENCH_FLAGS)

bench-maze:
	bash ./scripts/bench.sh --problem maze $(if $(TICKS),--ticks $(TICKS)) $(BENCH_FLAGS)

bench-room:
	bash ./scripts/bench.sh --problem room $(if $(TICKS),--ticks $(TICKS)) $(BENCH_FLAGS)

bench-iron:
	bash ./scripts/bench.sh --problem iron_harvest $(if $(TICKS),--ticks $(TICKS)) $(BENCH_FLAGS)

# --------------- PlanViz ---------------
# Visualize the latest bench output for a problem.

# --------------- ATLAS -> PlanViz ---------------
# One target per map, mirroring the planviz-* targets below. THE RUN HAPPENS ON THE REMOTE, at the
# registry horizon of 3000 ticks.
#
#   make atlas-viz-maze
#   make atlas-viz-room
#   make atlas-viz-random
#   make atlas-viz-fulfill
#   make atlas-viz-orz
#   make atlas-viz-iron-mini
#
# WHY THE REMOTE. Local is macOS + clang; the evaluation host is Ubuntu 22.04 + GCC 11.4.0, and this
# repository has already had a submission scored ZERO because GCC 11 rejected code clang accepted. A
# picture drawn from a local binary is a picture of a binary that will never be scored.
# atlas/tools/remote_sweep.sh refuses a dirty tree, stamps the commit, pushes, REBUILDS from exactly
# that tree, runs, and fetches what it measured.
#
# WHY NOT THE SHAPE OF planviz-* BELOW. Those glob `results/latest/<map>*.json` for "the newest json
# whose name starts with the map" and pair it with a HARDCODED map path. That is two guesses -- WHICH
# RUN wrote that json, and whether the map beside it is the one that run used -- and this repository
# has already reported a 59% "regression" that was really orz-example_1800 measured against a
# baseline on orz-boot_3600. Here the instance is resolved through atlas/tools/instances.tsv (an
# unregistered name is an ERROR, never a fallback), the map is read out of the instance file's own
# `mapFile`, and the run goes through run_instance.sh, which refuses a nonzero exit, an empty json, a
# planner or schedule error, a busy-after-deadline, a binary that changed under the run, or a
# provenance chain that does not close. A picture of an INVALID run is worse than no picture: it
# looks like evidence.
#
# PLANVIZ_EXTRA is honoured exactly as the planviz-* targets honour it (e.g. `--n 200` to cap the
# fleet it draws; orz has 3,600 robots and 3000 ticks of them).
ATLAS_VIZ_TICKS := 3000

# ONE canned recipe, six targets, on the EXISTING remote mechanism: `make remote-push` (the same
# rsync every other remote-* target uses), then ssh, then scp. It was built on
# atlas/tools/remote_sweep.sh, which re-execs into a git worktree and retries rsync three times with
# backoff while sending its output to /tmp -- so a slow push looked exactly like a hang, and there
# was nothing on screen to say otherwise. Every step here prints what it is doing.
#
# The cmake RE-CONFIGURE is not optional: the [BUILD] stamp is baked at configure time, so a build
# directory configured at an older commit keeps reporting that commit, and run_instance.sh's
# provenance gate then fires on a stale stamp rather than on a bad binary.
#
# $(1) = the key in atlas/tools/instances.tsv
define atlas-viz-run
	@set -e; \
	rel="$$(awk -v k='$(1)' '$$1 == k { print $$2; exit }' atlas/tools/instances.tsv)"; \
	if [ -z "$$rel" ]; then \
	  echo "atlas-viz: '$(1)' is not in atlas/tools/instances.tsv. Add it -- do not guess." >&2; \
	  exit 1; \
	fi; \
	mapf="$$(dirname "$$rel")/$$(python3 -c "import json,sys;print(json.load(open('$$rel'))['mapFile'])")"; \
	[ -s "$$mapf" ] || { echo "atlas-viz: the instance points at '$$mapf', which is missing or empty." >&2; exit 1; }; \
	printf 'src_commit=%s\nsrc_dirty=%s\nnoncode_dirty=0\n' \
	  "$$(git rev-parse --short HEAD)" \
	  "$$(git status --porcelain --untracked-files=no -- src inc atlas CMakeLists.txt compile.sh Makefile \
	      | grep -vE ' atlas/(plans|README|RULES|IMPLEMENTATION_PLAN)' | wc -l | tr -d ' ')" \
	  > atlas/tools/SOURCE_STAMP; \
	$(MAKE) --no-print-directory remote-push; \
	echo "==> Re-configuring cmake on the remote (the [BUILD] stamp is baked at CONFIGURE time)"; \
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && cmake -S . -B build > /dev/null"; \
	echo "==> Building on the remote"; \
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && cmake --build build -j 8 --target lifelong > /dev/null"; \
	echo "==> REMOTE: atlas on $(1) ($$rel), $(ATLAS_VIZ_TICKS) ticks"; \
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && bash atlas/tools/run_instance.sh $(1) $(ATLAS_VIZ_TICKS) results/atlas_viz/atlas_$(1).log LORR_CONTROLLER=atlas" \
	  | tr ' ' '\n' | grep -E '^(key|agents|horizon|tasks|timeouts|src_commit|bin_sha|json_sha)=' | sed 's/^/    /'; \
	mkdir -p results/atlas_viz; \
	echo "==> Fetching the run"; \
	scp -q $(REMOTE_HOST):$(REMOTE_DIR)/results/atlas_viz/atlas_$(1).json results/atlas_viz/; \
	scp -q $(REMOTE_HOST):$(REMOTE_DIR)/results/atlas_viz/atlas_$(1).log  results/atlas_viz/; \
	plan="results/atlas_viz/atlas_$(1).json"; \
	[ -s "$$plan" ] || { echo "atlas-viz: '$$plan' did not come back from the remote." >&2; exit 1; }; \
	echo "==> PlanViz $(1): $$plan"; \
	cd PlanViz && venv/bin/python3 script/run.py --map "../$$mapf" --plan "../$$plan" $(PLANVIZ_EXTRA)
endef

atlas-viz-maze:
	$(call atlas-viz-run,maze)

atlas-viz-room:
	$(call atlas-viz-run,room)

atlas-viz-random:
	$(call atlas-viz-run,random)

atlas-viz-fulfill:
	$(call atlas-viz-run,fulfill)

atlas-viz-orz:
	$(call atlas-viz-run,orz)

atlas-viz-iron-mini:
	$(call atlas-viz-run,ironmini)

planviz-random:
	@plan=$$(ls -t results/latest/random*.json 2>/dev/null | head -1); \
	if [ -z "$$plan" ]; then echo "no results/latest/random*.json — run a random bench first" >&2; exit 1; fi; \
	echo "==> PlanViz random: $$plan"; \
	cd PlanViz && venv/bin/python3 script/run.py --map ../example_problems/random.domain/maps/random-64-64-10.map --plan ../$$plan $(PLANVIZ_EXTRA)

planviz-warehouse:
	@plan=$$(ls -t results/latest/warehouse*.json 2>/dev/null | head -1); \
	if [ -z "$$plan" ]; then echo "no results/latest/warehouse*.json — run a warehouse bench first" >&2; exit 1; fi; \
	echo "==> PlanViz warehouse: $$plan"; \
	cd PlanViz && venv/bin/python3 script/run.py --map ../example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map --plan ../$$plan $(PLANVIZ_EXTRA)

planviz-city:
	@plan=$$(ls -t results/latest/city*.json 2>/dev/null | head -1); \
	if [ -z "$$plan" ]; then echo "no results/latest/city*.json — run a city bench first" >&2; exit 1; fi; \
	echo "==> PlanViz city: $$plan"; \
	cd PlanViz && venv/bin/python3 script/run.py --map ../example_problems/city.domain/maps/Boston_0_256.map --plan ../$$plan $(PLANVIZ_EXTRA)

planviz-game:
	@plan=$$(ls -t results/latest/game*.json 2>/dev/null | head -1); \
	if [ -z "$$plan" ]; then echo "no results/latest/game*.json — run a game bench first" >&2; exit 1; fi; \
	echo "==> PlanViz game: $$plan"; \
	cd PlanViz && venv/bin/python3 script/run.py --map ../example_problems/game.domain/maps/orz900d.map --plan ../$$plan $(PLANVIZ_EXTRA)

planviz-maze:
	@plan=$$(ls -t results/latest/maze*.json 2>/dev/null | head -1); \
	if [ -z "$$plan" ]; then echo "no results/latest/maze*.json — run a maze bench first" >&2; exit 1; fi; \
	echo "==> PlanViz maze: $$plan"; \
	cd PlanViz && venv/bin/python3 script/run.py --map ../example_problems/maze.domain/maps/maze-32-32-2.map --plan ../$$plan $(PLANVIZ_EXTRA)

planviz-room:
	@plan=$$(ls -t results/latest/room*.json 2>/dev/null | head -1); \
	if [ -z "$$plan" ]; then echo "no results/latest/room*.json — run a room bench first" >&2; exit 1; fi; \
	echo "==> PlanViz room: $$plan"; \
	cd PlanViz && venv/bin/python3 script/run.py --map ../example_problems/room.domain/maps/room-64-64-16.map --plan ../$$plan $(PLANVIZ_EXTRA)

planviz-iron:
	@plan=$$(ls -t results/latest/iron_harvest*.json results/latest/iron_mini*.json 2>/dev/null | head -1); \
	if [ -z "$$plan" ]; then echo "no results/latest/iron_harvest*.json or iron_mini*.json — run 'make remote-iron', 'make remote-iron-mini', or 'make remote-bench-iron-mini' first" >&2; exit 1; fi; \
	echo "==> PlanViz iron: $$plan"; \
	cd PlanViz && venv/bin/python3 script/run.py --map ../example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map --plan ../$$plan $(PLANVIZ_EXTRA)

# iron-mini shares the iron map (scene_mp_2p_01.map); only the team size differs,
# so it visualizes with the same map but its own results/latest/iron_mini*.json.
planviz-iron-mini:
	@plan=$$(ls -t results/latest/iron_mini*.json 2>/dev/null | head -1); \
	if [ -z "$$plan" ]; then echo "no results/latest/iron_mini*.json — run 'make remote-iron-mini' or 'make remote-bench-iron-mini' first" >&2; exit 1; fi; \
	echo "==> PlanViz iron-mini: $$plan"; \
	cd PlanViz && venv/bin/python3 script/run.py --map ../example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map --plan ../$$plan $(PLANVIZ_EXTRA)

# --------------- Remote (ssh.almightty.org) ---------------
# remote-push records the LOCAL git state into .bench_provenance before rsync,
# because the remote .git never advances (rsync excludes it). bench.sh prefers
# this file over git when present, so archives/meta.json carry the true source
# identity of the benchmarked code.

remote-push:
	@echo "==> Pushing code to $(REMOTE_HOST):$(REMOTE_DIR)"
	@printf 'PROV_GIT_HASH=%s\nPROV_GIT_HASH_FULL=%s\nPROV_GIT_BRANCH=%s\nPROV_GIT_DIRTY=%s\nPROV_PUSHED_AT=%s\n' \
		"$$(git rev-parse --short HEAD 2>/dev/null || echo unknown)" \
		"$$(git rev-parse HEAD 2>/dev/null || echo unknown)" \
		"$$(git rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown)" \
		"$$(git status --porcelain --untracked-files=normal 2>/dev/null | grep -v '^?? results/' | grep -v '^?? Dockerfile.base$$' | grep -v '^?? build/' | grep -q . && echo true || echo false)" \
		"$$(date +%Y%m%d_%H%M%S)" > .bench_provenance
	@$(RSYNC) $(RSYNC_OPTS) ./ $(REMOTE_HOST):$(REMOTE_DIR)/ ; \
		status=$$? ; rm -f .bench_provenance ; \
		if [ $$status -ne 0 ]; then \
			echo "==> ERROR: remote-push rsync failed (exit $$status); .bench_provenance cleaned up" >&2 ; \
		fi ; \
		exit $$status

remote-build: remote-push
	@echo "==> Building on remote ($(if $(REMOTE_LOCAL_FLAG),native,Docker))"
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && LORR_USE_PROVENANCE=1 bash ./scripts/bench.sh --compile-only $(REMOTE_LOCAL_FLAG)"

remote-smoke: remote-push
	@echo "==> Running smoke benchmark on remote"
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && LORR_USE_PROVENANCE=1 bash ./scripts/bench.sh --suite smoke --ticks $(SMOKE_TICKS) $(TICKDUMP_FLAG) $(PROFILE_FLAG) $(REMOTE_LOCAL_FLAG)"
	@$(MAKE) remote-fetch-quiet

remote-quick: remote-push
	@echo "==> Running quick benchmark on remote"
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && LORR_USE_PROVENANCE=1 bash ./scripts/bench.sh --suite quick --ticks $(QUICK_TICKS) $(DIRTY_FLAG) $(TICKDUMP_FLAG) $(PROFILE_FLAG) $(REMOTE_LOCAL_FLAG)"
	@$(MAKE) remote-fetch-quiet

remote-medium: remote-push
	@echo "==> Running medium benchmark on remote"
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && LORR_USE_PROVENANCE=1 bash ./scripts/bench.sh --suite medium --ticks $(MEDIUM_TICKS) $(TICKDUMP_FLAG) $(PROFILE_FLAG) $(REMOTE_LOCAL_FLAG)"
	@$(MAKE) remote-fetch-quiet

remote-full: remote-push
	@echo "==> Running full benchmark on remote"
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && LORR_USE_PROVENANCE=1 bash ./scripts/bench.sh --suite full --ticks $(FULL_TICKS) $(TICKDUMP_FLAG) $(PROFILE_FLAG) $(REMOTE_LOCAL_FLAG)"
	@$(MAKE) remote-fetch-quiet

remote-quick-parallel: remote-push
	@echo "==> Running quick-parallel benchmark on remote"
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && LORR_USE_PROVENANCE=1 bash ./scripts/bench.sh --suite quick --ticks $(QUICK_TICKS) --parallel $(TICKDUMP_FLAG) $(PROFILE_FLAG) $(REMOTE_LOCAL_FLAG)"
	@$(MAKE) remote-fetch-quiet

remote-medium-parallel: remote-push
	@echo "==> Running medium-parallel benchmark on remote"
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && LORR_USE_PROVENANCE=1 bash ./scripts/bench.sh --suite medium --ticks $(MEDIUM_TICKS) --parallel $(TICKDUMP_FLAG) $(PROFILE_FLAG) $(REMOTE_LOCAL_FLAG)"
	@$(MAKE) remote-fetch-quiet

remote-full-parallel: remote-push
	@echo "==> Running full-parallel benchmark on remote"
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && LORR_USE_PROVENANCE=1 bash ./scripts/bench.sh --suite full --ticks $(FULL_TICKS) --parallel $(TICKDUMP_FLAG) $(PROFILE_FLAG) $(REMOTE_LOCAL_FLAG)"
	@$(MAKE) remote-fetch-quiet

remote-bench-problem-check:
	@if [ -z "$(PROBLEM)" ]; then \
		echo "ERROR: remote-bench requires PROBLEM=<random|warehouse|city|game|maze|room|iron_harvest|iron_mini|iron_proxy_3000|iron_proxy_4000|iron_proxy_6000>." >&2; \
		echo "       Prefer map targets: make remote-bench-random, remote-bench-warehouse, remote-bench-city, remote-bench-game, remote-bench-maze, remote-bench-room, remote-bench-iron, remote-bench-iron-mini, remote-bench-iron-proxy-4000." >&2; \
		exit 2; \
	fi

remote-bench: remote-bench-problem-check remote-push
	@echo "==> Running single problem on remote: $(PROBLEM)"
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && LORR_USE_PROVENANCE=1 bash ./scripts/bench.sh --problem $(PROBLEM) $(if $(TICKS),--ticks $(TICKS)) $(TICKDUMP_FLAG) $(PROFILE_FLAG) $(REMOTE_LOCAL_FLAG)"
	@$(MAKE) remote-fetch-latest

remote-bench-random:
	@$(MAKE) remote-bench PROBLEM=random

remote-bench-warehouse:
	@$(MAKE) remote-bench PROBLEM=warehouse

remote-bench-city:
	@$(MAKE) remote-bench PROBLEM=city

remote-bench-game:
	@$(MAKE) remote-bench PROBLEM=game

remote-bench-maze:
	@$(MAKE) remote-bench PROBLEM=maze

remote-bench-room:
	@$(MAKE) remote-bench PROBLEM=room

remote-bench-iron:
	@$(MAKE) remote-bench PROBLEM=iron_harvest

remote-bench-iron-mini:
	@$(MAKE) remote-bench PROBLEM=iron_mini

remote-bench-iron-proxy-3000:
	@$(MAKE) remote-bench PROBLEM=iron_proxy_3000

remote-bench-iron-proxy-4000:
	@$(MAKE) remote-bench PROBLEM=iron_proxy_4000

remote-bench-iron-proxy-6000:
	@$(MAKE) remote-bench PROBLEM=iron_proxy_6000

# Full iron 10k-agent cap sweep. Default writes to results/latest so
# remote-fetch-latest brings back every cap arm plus summary.csv.
iron-cap-sweep:
	BENCH_FORCE_BIG=1 LORR_IRON_MEM=$(IRON_SWEEP_MEM) bash ./scripts/iron_cap_sweep.sh --ticks $(IRON_SWEEP_TICKS) --seeds $(IRON_SWEEP_SEEDS) --caps '$(IRON_CAPS)' --run-name '$(IRON_SWEEP_RUN_NAME)' $(IRON_SWEEP_PROBLEM_FLAG) $(IRON_SWEEP_TICKDUMP_FLAG) --overwrite

remote-iron-cap-sweep: remote-push
	@echo "==> Running iron cap sweep on remote"
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && LORR_USE_PROVENANCE=1 BENCH_FORCE_BIG=1 LORR_IRON_MEM=$(IRON_SWEEP_MEM) bash ./scripts/iron_cap_sweep.sh --ticks $(IRON_SWEEP_TICKS) --seeds $(IRON_SWEEP_SEEDS) --caps '$(IRON_CAPS)' --run-name '$(IRON_SWEEP_RUN_NAME)' $(IRON_SWEEP_PROBLEM_FLAG) $(IRON_SWEEP_TICKDUMP_FLAG) --overwrite"
	@$(MAKE) remote-fetch-latest

# --------------- Short per-map aliases ---------------
# `make <map>` / `make remote-<map>` for every competition domain, so any map
# (not just the `make quick` pair) is one word away both locally and on the
# remote. The 7 canonical names delegate to the existing bench-* / remote-bench-*
# targets (single source of truth — no duplicated bench.sh invocation). iron-mini
# and the submission-name aliases (fulfill==warehouse, orz==game) are layered on
# top. Honors the same TICKS=N override as the bench-* targets.

MAP_ALIASES := random warehouse city game maze room iron

define _map_alias
$(1): bench-$(1)
remote-$(1): remote-bench-$(1)
endef
$(foreach _m,$(MAP_ALIASES),$(eval $(call _map_alias,$(_m))))

# iron-mini: 2000-agent dev proxy. iron (10k agents) needs a >=48GB host and
# OOM-hangs the 19GB dev box; iron-mini fits and is the practical dev command.
iron-mini:
	bash ./scripts/bench.sh --problem iron_mini $(if $(TICKS),--ticks $(TICKS)) $(BENCH_FLAGS)

remote-iron-mini: remote-push
	@echo "==> Running iron-mini (2000 agents) on remote"
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && LORR_USE_PROVENANCE=1 bash ./scripts/bench.sh --problem iron_mini $(if $(TICKS),--ticks $(TICKS)) $(TICKDUMP_FLAG) $(PROFILE_FLAG) $(REMOTE_LOCAL_FLAG)"
	@$(MAKE) remote-fetch-latest

IRON_PROXY_SIZES := 3000 4000 6000

define _iron_proxy_target
iron-proxy-$(1):
	bash ./scripts/bench.sh --problem iron_proxy_$(1) $$(if $$(TICKS),--ticks $$(TICKS)) $$(BENCH_FLAGS)

remote-iron-proxy-$(1): remote-push
	@echo "==> Running iron-proxy-$(1) ($(1) agents) on remote"
	ssh $$(REMOTE_HOST) "cd $$(REMOTE_DIR) && LORR_USE_PROVENANCE=1 bash ./scripts/bench.sh --problem iron_proxy_$(1) $$(if $$(TICKS),--ticks $$(TICKS)) $$(TICKDUMP_FLAG) $$(PROFILE_FLAG) $$(REMOTE_LOCAL_FLAG)"
	@$$(MAKE) remote-fetch-latest
endef
$(foreach _n,$(IRON_PROXY_SIZES),$(eval $(call _iron_proxy_target,$(_n))))

# Submission-name aliases (scoreboard naming): fulfill==warehouse, orz==game,
# bos==city, rand==random. All four delegate to the domain bench targets so any
# scoreboard map name works for bench, run, and planviz.
fulfill: bench-warehouse
orz: bench-game
bos: bench-city
rand: bench-random
remote-fulfill: remote-bench-warehouse
remote-orz: remote-bench-game
remote-bos: remote-bench-city
remote-rand: remote-bench-random

# Paired A/B on remote. Example:
#   make remote-ab PROBLEM=random A='' B='LORR_REASSIGN=off' \
#        EXPECT_A='reassign=on' EXPECT_B='reassign=off' ARGS='--seeds 8'
remote-ab: remote-push
	@echo "==> Running paired A/B on remote: $(PROBLEM)"
	@if [ -z "$(EXPECT_A)" ] || [ -z "$(EXPECT_B)" ]; then \
		echo "ERROR: remote-ab requires EXPECT_A and EXPECT_B, e.g. EXPECT_A='epibt=off' EXPECT_B='epibt=on'" >&2; \
		exit 1; \
	fi
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && LORR_USE_PROVENANCE=1 bash ./scripts/ab_bench.sh '$(A)' '$(B)' --problem $(PROBLEM) --expect-a '$(EXPECT_A)' --expect-b '$(EXPECT_B)' $(ARGS) $(REMOTE_LOCAL_FLAG)"
	@$(MAKE) --no-print-directory remote-fetch-ab

# ab_bench.sh writes its CSV under the REMOTE's results/ab. Nothing mirrored it
# back, so a local reader (lorrh's Bench) silently picked up the newest csv
# lying around -- a two-day-old, unrelated experiment. Mirror it; the harness
# also refuses any csv its own run did not produce.
remote-fetch-ab:
	@mkdir -p results/ab
	@$(RSYNC) -az $(REMOTE_HOST):$(REMOTE_DIR)/results/ab/ ./results/ab/

# Fetch: latest/ mirrors the remote exactly (--delete prevents stale-problem
# mixing); runs/ merges (local history is preserved); the remote DuckDB stays
# remote so it never clobbers the local one.
remote-fetch:
	@echo "==> Fetching results from $(REMOTE_HOST)"
	@mkdir -p results/latest results/runs
	$(RSYNC) -avz --delete $(REMOTE_HOST):$(REMOTE_DIR)/results/latest/ ./results/latest/
	$(RSYNC) -avz $(REMOTE_HOST):$(REMOTE_DIR)/results/runs/ ./results/runs/

remote-fetch-quiet:
	@echo "==> Syncing results..."
	@mkdir -p results/latest results/runs
	@if $(RSYNC) -az --delete $(REMOTE_HOST):$(REMOTE_DIR)/results/latest/ ./results/latest/ \
		&& $(RSYNC) -az $(REMOTE_HOST):$(REMOTE_DIR)/results/runs/ ./results/runs/; then \
		echo "==> Results synced to local"; \
	else \
		echo "==> WARNING: result sync failed" >&2; \
	fi

# --------------- Congestion visualizer (tools/congest_viz.py) ---------------
# Turns the stall-probe log into a congestion heatmap (.png), a per-tick GIF,
# and a CODE root-cause verdict (cap-idle vs active congestion, door vs
# open-cell). Positions are the EXACT live env->curr_states pose (no actualPaths
# decode). Two probe sources:
#   [FLEET] : ALL agents each plan() tick (LORR_FLEET_DUMP=1)  -> --fleet-log
#   [STALL] : stalled agents only (LORR_STALL_WIN)             -> --stall-log
#
# Usage:
#   make remote-congest                              # room, window 2000:2100
#   make remote-congest PROBLEM=warehouse WIN=1400:1500 TICKS=1600
#   make congest-render PROBLEM=room                 # re-render an existing log
# Output: results/congest/<PROBLEM>.{png,gif,json}
# NOTE: remote-congest rsyncs ONLY src/dp_fork/stall_probe.h (not the whole
# tree) so it never clobbers concurrent WIP; it then recompiles + runs --local.
CONGEST_PY        := PlanViz/venv/bin/python
CONGEST_PROBLEM   := $(or $(PROBLEM),room)
WIN               ?= 2000:2100
CONGEST_TICKS     := $(or $(TICKS),2100)
CONGEST_MAP_room      := example_problems/room.domain/maps/room-64-64-16.map
CONGEST_MAP_warehouse := example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map
CONGEST_MAP_city      := example_problems/city.domain/maps/Boston_0_256.map
CONGEST_MAP_game      := example_problems/game.domain/maps/orz900d.map
CONGEST_MAP_maze      := example_problems/maze.domain/maps/maze-32-32-2.map
CONGEST_MAP_random    := example_problems/random.domain/maps/random-64-64-10.map
CONGEST_MAP_iron_mini := example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map
CONGEST_MAP        = $(or $(MAP),$(CONGEST_MAP_$(CONGEST_PROBLEM)))

.PHONY: remote-congest congest-render

remote-congest:
	@echo "==> [congest] $(CONGEST_PROBLEM) window=$(WIN) ticks=$(CONGEST_TICKS) (recompiles + runs --local on remote)"
	$(RSYNC) -az src/dp_fork/stall_probe.h src/dp_fork/exec_probe.h $(REMOTE_HOST):$(REMOTE_DIR)/src/dp_fork/
	$(RSYNC) -az src/Executor.cpp $(REMOTE_HOST):$(REMOTE_DIR)/src/Executor.cpp
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && LORR_USE_PROVENANCE=1 LORR_STALL_WIN=$(WIN) LORR_FLEET_DUMP=1 LORR_EXEC_DUMP=$(WIN) bash ./scripts/bench.sh --problem $(CONGEST_PROBLEM) --ticks $(CONGEST_TICKS) --local --allow-dirty"
	@mkdir -p results/congest
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && L=\$$(ls -t results/runs/*/$(CONGEST_PROBLEM).log | head -1) && grep -E '^\[FLEET\]|^\[TICKACT\]|^\[STALL\]|^\[STALLTOP\]' \$$L > results/congest/$(CONGEST_PROBLEM).fleetlog.txt && grep -E '^\[EXEC\]' \$$L > results/congest/$(CONGEST_PROBLEM).execlog.txt; echo fleet=\$$(wc -l < results/congest/$(CONGEST_PROBLEM).fleetlog.txt) exec=\$$(wc -l < results/congest/$(CONGEST_PROBLEM).execlog.txt)"
	$(RSYNC) -az $(REMOTE_HOST):$(REMOTE_DIR)/results/congest/$(CONGEST_PROBLEM).fleetlog.txt $(REMOTE_HOST):$(REMOTE_DIR)/results/congest/$(CONGEST_PROBLEM).execlog.txt results/congest/
	@$(MAKE) congest-render PROBLEM=$(CONGEST_PROBLEM)

# Render all available views from already-fetched logs:
#   <P>.png         congestion heatmap   (--view congest, where robots stop)
#   <P>_sched.png   scheduler assignment (--view scheduler, agent->task + cap-idle)
#   <P>_exec.png    executor GO/STOP     (--view executor, delay vs congestion-hold)
congest-render:
	@mkdir -p results/congest
	$(CONGEST_PY) tools/congest_viz.py --view congest   --fleet-log results/congest/$(CONGEST_PROBLEM).fleetlog.txt --map $(CONGEST_MAP) --out results/congest/$(CONGEST_PROBLEM)
	$(CONGEST_PY) tools/congest_viz.py --view scheduler --fleet-log results/congest/$(CONGEST_PROBLEM).fleetlog.txt --map $(CONGEST_MAP) --out results/congest/$(CONGEST_PROBLEM)_sched
	@if [ -s results/congest/$(CONGEST_PROBLEM).execlog.txt ]; then \
		$(CONGEST_PY) tools/congest_viz.py --view executor --exec-log results/congest/$(CONGEST_PROBLEM).execlog.txt --map $(CONGEST_MAP) --out results/congest/$(CONGEST_PROBLEM)_exec; \
	else echo "  (no execlog -> skip executor view; run remote-congest to generate it)"; fi
	@echo "==> [congest] wrote results/congest/$(CONGEST_PROBLEM){,_sched,_exec}.{png,gif,json}"

# Lightweight fetch for visualization: ONLY results/latest/ (the newest run),
# never the results/runs/ archive history. Used by remote-planviz-*.
remote-fetch-latest:
	@echo "==> Fetching latest results only from $(REMOTE_HOST)"
	@mkdir -p results/latest
	@$(RSYNC) -az --delete $(REMOTE_HOST):$(REMOTE_DIR)/results/latest/ ./results/latest/

remote-results: remote-fetch results-latest

# Remote planviz: fetch results then visualize locally.
# random/warehouse are the `make quick` problems: run a fresh 3000-tick quick on
# the remote (== `make quick`) so the visualized JSON is the latest, not a stale
# results/latest/ mirror. The other maps keep fetch-only (re-views the last run).
remote-planviz-random: remote-quick planviz-random
remote-planviz-warehouse: remote-quick planviz-warehouse
remote-planviz-city: remote-fetch-latest planviz-city
remote-planviz-game: remote-fetch-latest planviz-game
remote-planviz-maze: remote-fetch-latest planviz-maze
remote-planviz-room: remote-fetch-latest planviz-room
remote-planviz-iron: remote-fetch-latest planviz-iron
# Fetch-only (re-view the last run), like remote-planviz-iron — Docker-independent.
# To (re)generate the JSON first: `make remote-iron-mini`.
remote-planviz-iron-mini: remote-fetch-latest planviz-iron-mini

# --- Submission-name planviz aliases (scoreboard names -> domain targets) ---
# bos=city, fulfill=warehouse, orz=game, rand=random share the domain map+results.
planviz-bos: planviz-city
planviz-fulfill: planviz-warehouse
planviz-orz: planviz-game
planviz-rand: planviz-random
remote-planviz-bos: remote-planviz-city
remote-planviz-fulfill: remote-planviz-warehouse
remote-planviz-orz: remote-planviz-game
remote-planviz-rand: remote-planviz-random

remote-ssh:
	@echo "==> Connecting to $(REMOTE_HOST)"
	ssh $(REMOTE_HOST)

remote-status:
	@echo "==> Remote disk and process status"
	ssh $(REMOTE_HOST) "df -h ~ && echo '---' && ps aux | grep -E 'bench|lifelong' | grep -v grep || echo 'No benchmarks running'"

# --------------- Tests ---------------

test:
	mkdir -p build
	cmake -B build ./ -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=ON
	cmake --build build
	cd build && ctest --output-on-failure

# Standalone tests: compile directly with g++, no cmake required.
# Boost headers (header-only subset) are needed by inc/common.h.
# Standalone tests are also reached through `make -n` guard targets. Keep the
# Boost include resolver parse-safe: Homebrew may touch its cache/API even for
# `brew --prefix`, which breaks sandboxed dry-runs.
LOCAL_BOOST_INC := $(firstword $(wildcard /opt/homebrew/opt/boost/include /usr/local/opt/boost/include))
BOOST_INC ?= $(if $(LOCAL_BOOST_INC),-I$(LOCAL_BOOST_INC),$(shell command -v brew >/dev/null 2>&1 && prefix=$$(brew --prefix boost 2>/dev/null) && echo -I$$prefix/include))

test-standalone:
	@echo "=== Standalone Tests ==="
	@bash tests/measurement_hardening_guard_test.sh
	@bash tests/benchmark_tooling_guard_test.sh
	@bash tests/map_targets_guard_test.sh
	@bash tests/planning_docs_guard_test.sh
	@bash tests/iron_cap_sweep_guard_test.sh
	@bash tests/iron_proxy_guard_test.sh
	@bash tests/runtime_tuning_guard_test.sh
	@bash tests/executor_gate_guard_test.sh
	@bash tests/harness_guard_test.sh
	@python3 scripts/kpi_extra.py --self-test
	@python3 scripts/analyze_run.py --self-test
	@python3 scripts/map_flow_profiler.py --self-test
	@python3 scripts/lorr_instance.py --self-test
	@python3 scripts/make_bootstrap_proxy.py --self-test
	@# The validator is the deliverable, not the fixture: this asserts it still
	@# rejects orz-proxy_3600 / orz-t2000 as deterministic doublings. Never pipe
	@# a test into `tail` -- the pipeline's status is tail's, and two failures
	@# have already been committed green that way.
	@python3 tests/bootstrap_proxy_test.py >/dev/null && echo "  bootstrap_proxy (G0-B fixture validator rejects the doublings): OK"
	@g++ -std=c++17 -O2 -I src/dp_fork -I inc -I default_planner $(BOOST_INC) tests/h0_probe_test.cpp -o /tmp/h0p_test && /tmp/h0p_test off && LORR_ALT=on /tmp/h0p_test alt && LORR_H0=on /tmp/h0p_test h0 && echo "  h0_probe (S1-M0-2 gates: ALT unseal / guide-skip, default OFF): OK"
	@g++ -std=c++17 -O2 tests/alt_tristate_test.cpp -o /tmp/alt3_test && /tmp/alt3_test && LORR_ALT=on /tmp/alt3_test on && LORR_ALT=off /tmp/alt3_test off && echo "  alt_tristate (env kill-switch over iron map pin): OK"
	@g++ -std=c++17 -O2 -I src/dp_fork tests/room_zones_test.cpp -o /tmp/rz_test && /tmp/rz_test off && LORR_ZONE=affinity LORR_ZONE_LAMBDA=32 /tmp/rz_test on && LORR_DOOR_WAIT=on /tmp/rz_test dw && LORR_DOOR_ROT=on /tmp/rz_test dr && echo "  room_zones (door labeling + crossing table + door-wait/rot gates, default OFF): OK"
	@g++ -std=c++17 -O2 tests/scheduler_policy_test.cpp -o /tmp/sp_test && /tmp/sp_test && echo "  scheduler_policy: OK"
	@$(MAKE) --no-print-directory contract-test
	@g++ -std=c++17 -O2 tests/reassignment_test.cpp -o /tmp/ra_test && /tmp/ra_test && echo "  reassignment: OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner -I src/dp_fork $(BOOST_INC) tests/preopen_rematch_test.cpp -o /tmp/pr_test && /tmp/pr_test && echo "  preopen_rematch: OK"
	@g++ -std=c++17 -O2 -pthread -I inc -I default_planner -I src/dp_fork $(BOOST_INC) tests/preopen_batch_test.cpp -o /tmp/pb_test && /tmp/pb_test && echo "  preopen_batch: OK"
	@g++ -std=c++17 -O2 tests/delay_clock_test.cpp -o /tmp/dc_test && /tmp/dc_test && echo "  delay_clock: OK"
	@g++ -std=c++17 -O2 tests/action_check_test.cpp -o /tmp/ac_test && /tmp/ac_test && echo "  action_check (vertex/edge/swap + geometric gate): OK"
	@g++ -std=c++17 -O2 tests/btpg_switch_test.cpp -o /tmp/btpg_switch_test && /tmp/btpg_switch_test >/dev/null && echo "  btpg_switch (safe temporal order switch policy): OK"
	@g++ -std=c++17 -O2 tests/adg_order_test.cpp -o /tmp/adg_order_test && /tmp/adg_order_test && echo "  adg_order (executor ADG/TPG command helper): OK"
	@g++ -std=c++17 -O2 tests/guide_budget_test.cpp -o /tmp/gb_test && /tmp/gb_test && echo "  guide_budget (large-map idle guide budgeting): OK"
	@g++ -std=c++17 -O2 tests/guide_order_test.cpp -o /tmp/go_test && /tmp/go_test && echo "  guide_order (deadline-aware guide rebuild priority): OK"
	@g++ -std=c++17 -O2 tests/epibt_ext_test.cpp -o /tmp/ee_test && /tmp/ee_test && echo "  epibt_ext: OK"
	@g++ -std=c++17 -O2 -I default_planner tests/search_node_objective_test.cpp -o /tmp/sno_test && /tmp/sno_test >/dev/null && echo "  search_node_objective (guide-A* re_of/cmp_less_of path objective ordering): OK"
	@g++ -std=c++17 -O2 -I src/dp_fork -I inc -I default_planner $(BOOST_INC) tests/astar_determinism_test.cpp src/dp_fork/search.cpp default_planner/utils.cpp -o /tmp/adt_test && /tmp/adt_test >/dev/null && echo "  astar_determinism (cmp_less_of rand-free via det_cell_jitter; path reproducible): OK"
	@g++ -std=c++17 -O2 tests/lane_field_test.cpp -o /tmp/lf_test && /tmp/lf_test >/dev/null && echo "  lane_field: OK"
	@g++ -std=c++17 -O2 tests/occupancy_field_test.cpp -o /tmp/occ_test && /tmp/occ_test >/dev/null && echo "  occupancy_field (bottleneck hottest + Sum-usage^2): OK"
	@g++ -std=c++17 -O2 -pthread tests/async_refine_test.cpp -o /tmp/ar_test && /tmp/ar_test >/dev/null && echo "  async_refine (execute-while-planning core: lifecycle/cancel/RAII): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/dist_oracle_test.cpp -o /tmp/do_test && /tmp/do_test >/dev/null && echo "  dist_oracle: OK"
	@g++ -std=c++17 -O2 tests/gpu_dist_test.cpp -o /tmp/gd_test && /tmp/gd_test >/dev/null && echo "  gpu_dist (CPU twin == per-source BFS, gating): OK"
	@g++ -std=c++17 -O2 -I src/dp_fork tests/map_weights_test.cpp -o /tmp/mw_test && /tmp/mw_test >/dev/null && echo "  map_weights (.w save/load): OK"
	@g++ -std=c++17 -O2 -I src/dp_fork tests/edge_usage_test.cpp -o /tmp/eu_test && /tmp/eu_test >/dev/null && echo "  edge_usage (dump + sumSquares): OK"
	@g++ -std=c++17 -O2 -I tools tests/gg_solver_core_test.cpp -o /tmp/ggc_test && /tmp/ggc_test >/dev/null && echo "  gg_solver_core (full score + parsers): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/gpu_dist_oracle_test.cpp -o /tmp/gdo_test && env -u LORR_GPU_DIST /tmp/gdo_test >/dev/null && env LORR_GPU_DIST=on /tmp/gdo_test on >/dev/null && echo "  gpu_dist_oracle (iron tier: dormant off / exact CPU-twin fields on): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/goal_bfs_test.cpp -o /tmp/goal_bfs_test && /tmp/goal_bfs_test >/dev/null && echo "  goal_bfs (O1-C lazy BFS + active LRU): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/orient_h_test.cpp -o /tmp/oh_test && LORR_ORIENT= /tmp/oh_test >/dev/null && LORR_ORIENT=on /tmp/oh_test on >/dev/null && echo "  orient_h (both arms): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/sched_orient_test.cpp -o /tmp/so_test && LORR_SCHED_ORIENT= /tmp/so_test >/dev/null && LORR_SCHED_ORIENT=on /tmp/so_test on >/dev/null && echo "  sched_orient (rotation-aware pickup cost, both arms): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/epibt_core_test.cpp -o /tmp/ec_test && /tmp/ec_test >/dev/null && echo "  epibt_core: OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/epibt_ref_test.cpp -o /tmp/er_test && /tmp/er_test >/dev/null && LORR_EPIBT_AGE=on /tmp/er_test age >/dev/null && echo "  epibt_ref (both arms): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/epibt_opsa_test.cpp -o /tmp/eo_test && env -u LORR_EPIBT_OPSA /tmp/eo_test >/dev/null && LORR_EPIBT_OPSA=on /tmp/eo_test on >/dev/null && echo "  epibt_opsa (run_round_opsa conflict-free + deterministic, 2 arms): OK"
	@g++ -std=c++17 -O2 tests/restart_racing_test.cpp -o /tmp/rr_test && env -u LORR_RESTARTS -u LORR_SA -u LORR_RESTARTS_K -u LORR_RESTARTS_THREADS -u LORR_RACE_TPUT -u LORR_RACE_SCORE -u LORR_BASE_DIVERSITY -u LORR_BASE_RESTART -u LORR_FW_REALLOC /tmp/rr_test >/dev/null && env -u LORR_SA -u LORR_RESTARTS_K -u LORR_RESTARTS_THREADS -u LORR_RACE_TPUT -u LORR_RACE_SCORE -u LORR_BASE_DIVERSITY -u LORR_BASE_RESTART -u LORR_FW_REALLOC LORR_RESTARTS=on /tmp/rr_test on >/dev/null && env -u LORR_RESTARTS_K -u LORR_RESTARTS_THREADS -u LORR_RACE_TPUT -u LORR_RACE_SCORE -u LORR_FW_REALLOC LORR_RESTARTS=on LORR_SA=on /tmp/rr_test on sa >/dev/null && env -u LORR_RESTARTS_K -u LORR_RESTARTS_THREADS -u LORR_RACE_TPUT -u LORR_RACE_SCORE -u LORR_FW_REALLOC LORR_RESTARTS=on LORR_SA=off /tmp/rr_test on saoff >/dev/null && env -u LORR_RACE_TPUT -u LORR_RACE_SCORE -u LORR_FW_REALLOC LORR_RESTARTS=on LORR_RESTARTS_K=3 LORR_RESTARTS_THREADS=99 /tmp/rr_test on auto k3 >/dev/null && env -u LORR_RESTARTS -u LORR_SA -u LORR_RESTARTS_K -u LORR_RESTARTS_THREADS -u LORR_RACE_TPUT -u LORR_RACE_SCORE -u LORR_BASE_DIVERSITY -u LORR_BASE_RESTART LORR_FW_REALLOC=on /tmp/rr_test realloc >/dev/null && env -u LORR_RESTARTS -u LORR_SA -u LORR_RESTARTS_K -u LORR_RESTARTS_THREADS -u LORR_RACE_SCORE -u LORR_BASE_DIVERSITY -u LORR_BASE_RESTART -u LORR_FW_REALLOC LORR_RACE_TPUT=on /tmp/rr_test tput >/dev/null && env -u LORR_RESTARTS -u LORR_SA -u LORR_RESTARTS_K -u LORR_RESTARTS_THREADS -u LORR_RACE_TPUT -u LORR_BASE_DIVERSITY -u LORR_BASE_RESTART -u LORR_FW_REALLOC LORR_RACE_SCORE=tput2 /tmp/rr_test tput2 >/dev/null && echo "  restart_racing (8 arms): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/race_writeback_test.cpp src/dp_fork/flow.cpp src/dp_fork/search.cpp default_planner/heuristics.cpp default_planner/utils.cpp -o /tmp/rw_test && /tmp/rw_test >/dev/null && echo "  race_writeback (task-ending traj + flow/d2p apply): OK"
	@g++ -std=c++17 -O2 tests/refine_test.cpp -o /tmp/refine_test && env -u LORR_REFINE -u LORR_REFINE_K -u LORR_REFINE_PAR -u LORR_REFINE_THREADS /tmp/refine_test >/dev/null && env -u LORR_REFINE_K -u LORR_REFINE_PAR -u LORR_REFINE_THREADS LORR_REFINE=on /tmp/refine_test on >/dev/null && echo "  refine (gates default-OFF + no-worse-than-base reduce, 2 arms): OK"
	@g++ -std=c++17 -O2 -I src tests/objective_correlation_test.cpp -o /tmp/objcorr_test && /tmp/objcorr_test >/dev/null && echo "  objective_correlation (throughput-aligned objective kill-gate): OK"
	@g++ -std=c++17 -O2 -I src/dp_fork tests/op_gen_dump_test.cpp -o /tmp/op_gen_dump_test && /tmp/op_gen_dump_test >/dev/null && echo "  op_gen_dump (candidate score dump forms + RF1 tput2): OK"
	@python3 tests/opgen_corr_test.py >/dev/null && echo "  opgen_corr (rank-corr parser/gate): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/race_accept_log_test.cpp -o /tmp/race_accept_log_test && /tmp/race_accept_log_test >/dev/null && echo "  race_accept_log (RF0 acceptance ledger rows): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/epibt_race_test.cpp -o /tmp/epibt_race_test && /tmp/epibt_race_test >/dev/null && echo "  epibt_race (RF3/RF4 wrapper K1 parity + memory): OK"
	@g++ -std=c++17 -O2 -I src/dp_fork tests/route_eff_test.cpp -o /tmp/route_eff_test && /tmp/route_eff_test >/dev/null && echo "  route_eff (pickup/deliver realized-vs-oracle split): OK"
	@g++ -std=c++17 -O2 -I src/dp_fork tests/flow_sum_test.cpp -o /tmp/flow_sum_test && /tmp/flow_sum_test >/dev/null && echo "  flow_sum (directed edge counterflow ledger): OK"
	@python3 tests/route_decomp_test.py >/dev/null && python3 scripts/route_decomp.py --self-test >/dev/null && echo "  route_decomp (field/interaction/rot split): OK"
	@python3 tests/field_synth_test.py >/dev/null && python3 scripts/field_synth.py --self-test >/dev/null && echo "  field_synth (measured-lane penalty synthesis): OK"
	@g++ -std=c++17 -O2 tests/op_reservation_test.cpp -o /tmp/op_res_test && /tmp/op_res_test >/dev/null && echo "  op_reservation (sparse op reservation + greedy sampler): OK"
	@g++ -std=c++17 -O2 tests/tiebreak_rng_test.cpp -o /tmp/tb_test && /tmp/tb_test >/dev/null && echo "  tiebreak_rng: OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/map_config_test.cpp -o /tmp/mc_test && /tmp/mc_test >/dev/null && echo "  map_config (map defaults): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner -I src/dp_fork $(BOOST_INC) tests/fw_replan_cap_test.cpp src/dp_fork/flow.cpp src/dp_fork/search.cpp default_planner/heuristics.cpp default_planner/utils.cpp -o /tmp/fw_replan_cap_test && env -u LORR_FW_REPLAN_CAP -u LORR_FW_REALLOC /tmp/fw_replan_cap_test unset_default_zero >/dev/null && env -u LORR_FW_REPLAN_CAP -u LORR_FW_REALLOC /tmp/fw_replan_cap_test map_default >/dev/null && env -u LORR_FW_REALLOC LORR_FW_REPLAN_CAP=64 /tmp/fw_replan_cap_test env_overrides >/dev/null && env -u LORR_FW_REALLOC LORR_FW_REPLAN_CAP=0 /tmp/fw_replan_cap_test env_zero_unbounded >/dev/null && env -u LORR_FW_REALLOC LORR_FW_REPLAN_CAP=-7 /tmp/fw_replan_cap_test negative_falls_back >/dev/null && LORR_FW_REALLOC=on /tmp/fw_replan_cap_test fw_realloc_disables_fw >/dev/null && LORR_FW=on LORR_FW_REALLOC=on /tmp/fw_replan_cap_test fw_realloc_overrides_fw_on >/dev/null && echo "  fw_replan_cap (deterministic FW partial-pass + realloc gate): OK"
	@g++ -std=c++17 -O2 -pthread -I inc -I default_planner -I src/dp_fork $(BOOST_INC) tests/fw_jacobi_test.cpp src/dp_fork/flow.cpp src/dp_fork/search.cpp default_planner/heuristics.cpp default_planner/utils.cpp -o /tmp/fw_jacobi_test && /tmp/fw_jacobi_test >/dev/null && echo "  fw_jacobi (frozen-flow batch replan): OK"
	@g++ -std=c++17 -O2 -pthread -I inc -I default_planner -I src/dp_fork $(BOOST_INC) tests/fw_multistart_test.cpp src/dp_fork/flow.cpp src/dp_fork/search.cpp default_planner/heuristics.cpp default_planner/utils.cpp -o /tmp/fw_multistart_test && env -u LORR_FW_MULTISTART -u LORR_FW_MULTISTART_N /tmp/fw_multistart_test gate_default >/dev/null && LORR_FW_MULTISTART=on LORR_FW_MULTISTART_N=3 /tmp/fw_multistart_test gate_on >/dev/null && env -u LORR_FW_MULTISTART -u LORR_FW_MULTISTART_N /tmp/fw_multistart_test >/dev/null && echo "  fw_multistart (seeded FW equilibria + flow_sumsq selection): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner -I src/dp_fork $(BOOST_INC) tests/parallel_guide_gate_test.cpp default_planner/utils.cpp -o /tmp/pg_gate_test && env -u LORR_GUIDE_PAR -u LORR_GUIDE_PAR_BATCH /tmp/pg_gate_test unset_default_off >/dev/null && env -u LORR_GUIDE_PAR -u LORR_GUIDE_PAR_BATCH /tmp/pg_gate_test unset_default_on >/dev/null && env -u LORR_GUIDE_PAR_BATCH LORR_GUIDE_PAR=off /tmp/pg_gate_test env_off_overrides >/dev/null && env -u LORR_GUIDE_PAR_BATCH LORR_GUIDE_PAR=on /tmp/pg_gate_test env_on_overrides >/dev/null && env -u LORR_GUIDE_PAR -u LORR_GUIDE_PAR_BATCH /tmp/pg_gate_test batch_map_default >/dev/null && env -u LORR_GUIDE_PAR -u LORR_GUIDE_PAR_BATCH /tmp/pg_gate_test batch_fallback >/dev/null && env -u LORR_GUIDE_PAR LORR_GUIDE_PAR_BATCH=64 /tmp/pg_gate_test batch_env_overrides >/dev/null && env -u LORR_GUIDE_PAR_BATCH /tmp/pg_gate_test small_map_env_on_requires_eligibility >/dev/null && env -u LORR_GUIDE_PAR -u LORR_GUIDE_PAR_BATCH /tmp/pg_gate_test eligible_unset_still_off >/dev/null && env -u LORR_GUIDE_PAR_BATCH /tmp/pg_gate_test large_map_env_on_allowed >/dev/null && echo "  parallel_guide_gate (map default + env overrides): OK"
	@g++ -std=c++17 -O2 -pthread -I inc -I default_planner -I src/dp_fork $(BOOST_INC) tests/parallel_guide_prewarm_test.cpp src/dp_fork/flow.cpp src/dp_fork/search.cpp default_planner/heuristics.cpp default_planner/utils.cpp -o /tmp/pg_prewarm_test && /tmp/pg_prewarm_test >/dev/null && echo "  parallel_guide_prewarm (heuristic-map entries are single-thread precreated): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/global_assign_tristate_test.cpp -o /tmp/ga_tri && /tmp/ga_tri >/dev/null && echo "  global_assign_tristate (3-state env: unset==default, off!=on): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/cap_route_invariant_test.cpp -o /tmp/cap_route_test && /tmp/cap_route_test >/dev/null && echo "  cap_route_invariant (capped maps route CUSTOM so the cap is enforced): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/action_model_collision_test.cpp -o /tmp/amc_test && /tmp/amc_test >/dev/null && echo "  action_model_collision (same-dir column safe / swap+frozen collide @agentSize=1): OK"
	@g++ -std=c++17 -O2 tests/geom_collision_test.cpp -o /tmp/geom_test && /tmp/geom_test >/dev/null && echo "  geom_collision (swept-box predicate for BTPG bi-clearance: touching/mid-action/rotation/perp edge cases): OK"
	@g++ -std=c++17 -O2 tests/btpg_detect_test.cpp -o /tmp/btpgd_test && /tmp/btpgd_test >/dev/null && echo "  btpg_detect (dep-graph reachability + acyclicity guard incl. chaining + geometric both-orders-clear): OK"
	@g++ -std=c++17 -O2 tests/dyn_cap_test.cpp -o /tmp/dyn_cap_test && /tmp/dyn_cap_test >/dev/null && echo "  dyn_cap (dynamic cap-membership selection: near kept / far parked / working forced): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/planner_cap_test.cpp -o /tmp/planner_cap_test && /tmp/planner_cap_test >/dev/null && echo "  planner_cap (static cap bounds FW scan/sort work): OK"
	@g++ -std=c++17 -O2 tests/sched_queue_test.cpp -o /tmp/sched_queue_test && /tmp/sched_queue_test >/dev/null && echo "  sched_queue (queue is capacity-bound min(cap,agents)<tasks, sort-invariant, uncap!=drain): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/occ_tie_test.cpp -o /tmp/occ_tie_test && /tmp/occ_tie_test >/dev/null && echo "  occ_tie (occupancy-aware guide tie-break: quiet door preferred, stays tie-break <0.1): OK"
	@g++ -std=c++17 -O2 tests/spread_tie_test.cpp -o /tmp/spread_tie_test && /tmp/spread_tie_test >/dev/null && echo "  spread_tie (per-agent tie-break spreads door load N/K vs global herd N; K=1 unspreadable): OK"
	@g++ -std=c++17 -O2 tests/idle_dwell_test.cpp -o /tmp/idle_dwell_test && env -u LORR_IDLE_DWELL -u LORR_IDLE_DWELL_CLEAR -u LORR_IDLE_DWELL_RADIUS /tmp/idle_dwell_test >/dev/null && env -u LORR_IDLE_DWELL_CLEAR -u LORR_IDLE_DWELL_RADIUS LORR_IDLE_DWELL=on /tmp/idle_dwell_test on >/dev/null && env -u LORR_IDLE_DWELL_CLEAR -u LORR_IDLE_DWELL_RADIUS LORR_IDLE_DWELL=off /tmp/idle_dwell_test off >/dev/null && echo "  idle_dwell (per-map idle dispersal, 3 arms): OK"
	@g++ -std=c++17 -O2 tests/meter_test.cpp -o /tmp/meter_test && env -u LORR_METER -u LORR_METER_BLOCK -u LORR_METER_CAP /tmp/meter_test >/dev/null && env -u LORR_METER_BLOCK -u LORR_METER_CAP LORR_METER=on /tmp/meter_test on >/dev/null && env -u LORR_METER_BLOCK -u LORR_METER_CAP LORR_METER=off /tmp/meter_test off >/dev/null && echo "  meter (junction inflow metering, 3 arms): OK"
	@g++ -std=c++17 -O2 tests/meter_occ_test.cpp -o /tmp/meter_occ_test && /tmp/meter_occ_test >/dev/null && echo "  meter_occ (per-region occupancy + capacity aggregates): OK"
	@g++ -std=c++17 -O2 tests/meter_focus_test.cpp -o /tmp/meter_focus_test && /tmp/meter_focus_test >/dev/null && echo "  meter_focus (junction-targeted regions): OK"
	@g++ -std=c++17 -O2 tests/ramp_meter_test.cpp -o /tmp/ramp_meter_test && /tmp/ramp_meter_test >/dev/null && echo "  ramp_meter (hysteresis + liveness max-hold + token bucket, C5-C9): OK"
	@g++ -std=c++17 -O2 tests/meter_apply_test.cpp -o /tmp/meter_apply_test && /tmp/meter_apply_test >/dev/null && echo "  meter_apply (executor seam: GO->STOP only, non-boundary/non-GO untouched, identity when open): OK"
	@g++ -std=c++17 -O2 tests/congestion_test.cpp -o /tmp/cg_test && env -u LORR_CONG -u LORR_CONG_W /tmp/cg_test >/dev/null && env -u LORR_CONG_W LORR_CONG=on /tmp/cg_test on >/dev/null && env LORR_CONG=on LORR_CONG_W=2 /tmp/cg_test on w2 >/dev/null && env -u LORR_CONG_W LORR_CONG=off /tmp/cg_test off >/dev/null && echo "  congestion (4 arms): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra tests/traffic_signal_test.cpp -o /tmp/ts_test && env -u LORR_TRAFFIC /tmp/ts_test >/dev/null && env LORR_TRAFFIC=on /tmp/ts_test on >/dev/null && env LORR_TRAFFIC=off /tmp/ts_test off >/dev/null && echo "  traffic_signal (master gate, 3 arms): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra tests/excess_pressure_test.cpp -o /tmp/ep_test && env -u LORR_TRAFFIC_WS -u LORR_TRAFFIC_SMAX /tmp/ep_test >/dev/null && env -u LORR_TRAFFIC_SMAX LORR_TRAFFIC_WS=15 /tmp/ep_test 0.15 8 >/dev/null && env LORR_TRAFFIC_WS=500 LORR_TRAFFIC_SMAX=2 /tmp/ep_test 5.0 2 >/dev/null && echo "  excess_pressure (actual-congestion EMA + bounded sched penalty, 3 arms): OK"
	@g++ -std=c++17 -O2 tests/sched_extras_test.cpp -o /tmp/se_test && env -u LORR_COST_SHAPE -u LORR_COST_K -u LORR_SCHED_CONG -u LORR_SCHED_CONG_W -u LORR_NARROW_PENALTY -u LORR_EARLY_FINISH -u LORR_EARLY_FINISH_D -u LORR_TASK_AGE -u LORR_TASK_AGE_W -u LORR_PERCELL_CAP -u LORR_MINCOST_FLOW /tmp/se_test >/dev/null && env -u LORR_SCHED_CONG -u LORR_SCHED_CONG_W -u LORR_NARROW_PENALTY -u LORR_EARLY_FINISH -u LORR_EARLY_FINISH_D -u LORR_TASK_AGE -u LORR_TASK_AGE_W -u LORR_PERCELL_CAP -u LORR_MINCOST_FLOW LORR_COST_SHAPE=pickupk LORR_COST_K=5 /tmp/se_test shape >/dev/null && env -u LORR_COST_SHAPE -u LORR_NARROW_PENALTY -u LORR_EARLY_FINISH -u LORR_EARLY_FINISH_D -u LORR_TASK_AGE -u LORR_TASK_AGE_W -u LORR_PERCELL_CAP -u LORR_MINCOST_FLOW LORR_SCHED_CONG=on LORR_SCHED_CONG_W=3 /tmp/se_test schedcong >/dev/null && env -u LORR_COST_SHAPE -u LORR_SCHED_CONG -u LORR_SCHED_CONG_W -u LORR_EARLY_FINISH -u LORR_EARLY_FINISH_D -u LORR_TASK_AGE -u LORR_TASK_AGE_W -u LORR_PERCELL_CAP -u LORR_MINCOST_FLOW LORR_NARROW_PENALTY=100 /tmp/se_test narrow >/dev/null && env -u LORR_COST_SHAPE -u LORR_SCHED_CONG -u LORR_SCHED_CONG_W -u LORR_NARROW_PENALTY -u LORR_TASK_AGE -u LORR_TASK_AGE_W -u LORR_PERCELL_CAP -u LORR_MINCOST_FLOW LORR_EARLY_FINISH=on LORR_EARLY_FINISH_D=2 /tmp/se_test early >/dev/null && env -u LORR_COST_SHAPE -u LORR_SCHED_CONG -u LORR_SCHED_CONG_W -u LORR_NARROW_PENALTY -u LORR_EARLY_FINISH -u LORR_EARLY_FINISH_D -u LORR_PERCELL_CAP -u LORR_MINCOST_FLOW LORR_TASK_AGE=on LORR_TASK_AGE_W=4 /tmp/se_test age >/dev/null && env -u LORR_COST_SHAPE -u LORR_SCHED_CONG -u LORR_SCHED_CONG_W -u LORR_NARROW_PENALTY -u LORR_EARLY_FINISH -u LORR_EARLY_FINISH_D -u LORR_TASK_AGE -u LORR_TASK_AGE_W -u LORR_MINCOST_FLOW LORR_PERCELL_CAP=1 /tmp/se_test cap >/dev/null && env -u LORR_COST_SHAPE -u LORR_SCHED_CONG -u LORR_SCHED_CONG_W -u LORR_NARROW_PENALTY -u LORR_EARLY_FINISH -u LORR_EARLY_FINISH_D -u LORR_TASK_AGE -u LORR_TASK_AGE_W -u LORR_PERCELL_CAP LORR_MINCOST_FLOW=on /tmp/se_test flow >/dev/null && echo "  sched_extras (8 arms): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra tests/lacam_core_test.cpp -o /tmp/lc_test && /tmp/lc_test >/dev/null && echo "  lacam_core (state+grid+rotation-aware h): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra tests/lacam_search_test.cpp -o /tmp/ls_test && /tmp/ls_test >/dev/null && echo "  lacam_search ((loc,ori) config search solves PIBT-hard swaps): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra tests/lacam_pibt_test.cpp -o /tmp/lp_test && /tmp/lp_test >/dev/null && echo "  lacam_pibt (constrained PIBT + hindrance/regret, 4 modes fuzzed): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra tests/lacam_delay_test.cpp -o /tmp/ld_test && /tmp/ld_test >/dev/null && echo "  lacam_delay (frozen agents non-pushable + routed around): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra tests/lacam_lns_test.cpp -o /tmp/lln_test && /tmp/lln_test >/dev/null && echo "  lacam_lns (anytime destroy-repair improvement loop): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra -I src/dp_fork -pthread tests/parallel_lns_test.cpp -o /tmp/pln_test && /tmp/pln_test >/dev/null && echo "  parallel_lns (seed-race + adopt-best, lock-free / TSan-clean): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra -I src/dp_fork -pthread tests/coop_lns_test.cpp -o /tmp/coop_test && /tmp/coop_test >/dev/null && echo "  coop_lns (shared incumbent + gossip, compounds iters / TSan-clean): OK"
	@g++ -std=c++17 -O2 -I inc -I default_planner $(BOOST_INC) tests/lacam_prod_test.cpp -o /tmp/lpr_test && /tmp/lpr_test >/dev/null && echo "  lacam_prod (SharedEnvironment binding + OrientH cost-to-go): OK"
	@g++ -std=c++17 -O2 -I src/dp_fork -I inc -I default_planner $(BOOST_INC) -pthread tests/winner_gate_policy_test.cpp -o /tmp/wgp_test && /tmp/wgp_test >/dev/null && echo "  winner_gate_policy (warm-accept + lacam-seed-viability budget guard): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra -I src/dp_fork tests/winner_lns_test.cpp -o /tmp/wln_test && env -u LORR_WLNS_SA -u LORR_WLNS_SA_T0 /tmp/wln_test >/dev/null && env LORR_WLNS_SA=on /tmp/wln_test sa >/dev/null && echo "  winner_lns (architecture-B destroy-repair + SA anneal, both arms): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra -I src/dp_fork tests/rescue_valve_test.cpp -o /tmp/rescue_test && env -u LORR_RESCUE /tmp/rescue_test >/dev/null && env -u LORR_RESCUE /tmp/rescue_test gates_off >/dev/null && LORR_RESCUE=on /tmp/rescue_test gates_on >/dev/null && echo "  rescue_valve (stall-triggered LaCAM deadlock rescue): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra -I src/dp_fork tests/guide_transfer_test.cpp -o /tmp/gt_test && env -u LORR_GUIDE_TRANSFER /tmp/gt_test >/dev/null && env -u LORR_GUIDE_TRANSFER /tmp/gt_test gates_off >/dev/null && LORR_GUIDE_TRANSFER=on /tmp/gt_test gates_on >/dev/null && python3 scripts/ggo/transfer.py --self-test >/dev/null && python3 tests/ggo_fwkeep_test.py >/dev/null && echo "  guide_transfer (coordinate-free features + cross-map transfer): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra -I src/dp_fork tests/hier_decomp_test.cpp -o /tmp/hier_test && env -u LORR_HIER /tmp/hier_test >/dev/null && env -u LORR_HIER /tmp/hier_test gates_off >/dev/null && LORR_HIER=on /tmp/hier_test gates_on >/dev/null && echo "  hier_decomp (articulation-point region/portal decomposition): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra -I src/dp_fork tests/junction_reservation_test.cpp -o /tmp/jr_test && env -u LORR_JUNC_RESERVE /tmp/jr_test >/dev/null && env -u LORR_JUNC_RESERVE /tmp/jr_test gates_off >/dev/null && LORR_JUNC_RESERVE=on /tmp/jr_test gates_on >/dev/null && echo "  junction_reservation (space-time junction tile scheduling): OK"
	@g++ -std=c++17 -O2 -Wall -Wextra -I src/dp_fork tests/ltm_field_test.cpp -o /tmp/ltm_test && /tmp/ltm_test >/dev/null && echo "  ltm_field (dynamic directed traffic map: record/bound/goal-wait/decay): OK"
	@g++ -std=c++17 -O2 -I inc $(BOOST_INC) tests/task_context_test.cpp -o /tmp/tctx_test && /tmp/tctx_test >/dev/null && echo "  task_context (executor task/goal projection): OK"
	@echo "--- TickDump (enabled: schema v2, single-write, TICKDUMP_PATH) ---"
	@g++ -std=c++17 -O2 -DENABLE_TICK_DUMP=1 -I inc $(BOOST_INC) tests/tick_dump_test.cpp -o /tmp/td_test
	@/tmp/td_test 2>/tmp/td_out.ndjson
	@python3 -c "import json; \
lines = [l for l in open('/tmp/td_out.ndjson') if l.strip()]; \
assert len(lines) == 4, f'expected 4 ticks, got {len(lines)}'; \
recs = [json.loads(l) for l in lines]; \
d0 = recs[0]; \
assert d0['_td'] == 1, 'marker _td must stay 1 for consumer compatibility'; \
assert d0['v'] == 2, f\"schema version must be 2, got {d0.get('v')}\"; \
assert d0['qg'] == [6, 9] and d0['tq'] == 2 and d0['ta'] == 2 and d0['td'] == 5; \
assert len(d0['a']) == 3 and all(len(a) == 11 for a in d0['a']), 'agent tuple must have 11 fields'; \
print('  tick_dump enabled: OK')"
	@TICKDUMP_PATH=/tmp/td_path.ndjson /tmp/td_test 2>/tmp/td_stderr.txt
	@python3 -c "import json; \
lines = [l for l in open('/tmp/td_path.ndjson') if l.strip()]; \
assert len(lines) == 4 and json.loads(lines[0])['v'] == 2; \
import os; assert os.path.getsize('/tmp/td_stderr.txt') == 0, 'stderr must stay clean when TICKDUMP_PATH is set'; \
print('  tick_dump TICKDUMP_PATH: OK')"
	@echo "--- TickDump (disabled: zero output) ---"
	@g++ -std=c++17 -O2 -I inc $(BOOST_INC) tests/tick_dump_test.cpp -o /tmp/td_test0
	@/tmp/td_test0 2>/tmp/td0.ndjson
	@test ! -s /tmp/td0.ndjson && echo "  tick_dump disabled: OK"
	@$(MAKE) -s layer-bench-smoke
	@echo "=== All Standalone Tests Passed ==="

# The official-simulator contract: what ActionModel actually permits. Split out
# of test-standalone so it can be run on its own, because test-standalone is
# gated behind runtime_tuning_guard_test.sh -- a chain of
# `grep -Eq '<verbatim source line>'` assertions that goes red on semantically
# inert refactors and has kept the whole target down for weeks.
#
# The first two tests settled on 2026-06-27 that a same-direction column is
# collision-FREE under the official swept-box model -- i.e. the executor's
# one-robot-per-tick hold is policy, not geometry. Neither was registered
# anywhere, so the finding sat dark for three weeks while three plans were
# written on the opposite assumption.
contract-test:
	@echo "=== Official simulator contract (ATLAS P0) ==="
	@g++ -std=c++17 -O2 -UNDEBUG -I inc -I . $(BOOST_INC) tests/action_model_collision_test.cpp -o /tmp/amc_test && /tmp/amc_test && echo "  action_model_collision (official swept-box CD): OK"
	@g++ -std=c++17 -O2 -UNDEBUG -I inc -I . tests/geom_collision_test.cpp -o /tmp/geom_test && /tmp/geom_test && echo "  geom_collision: OK"
	@# four-point (d): the LORR_ATLAS_TAX gate, unset / on / off, against the
	@# real header. A diagnostic that is not inert when OFF is a regression.
	@g++ -std=c++17 -O2 -UNDEBUG -I inc -I src -I default_planner $(BOOST_INC) tests/atlas_tax_gate_test.cpp -o /tmp/att_test \
		&& /tmp/att_test unset && LORR_ATLAS_TAX=1 /tmp/att_test on && LORR_ATLAS_TAX=0 /tmp/att_test off \
		&& echo "  atlas_tax_gate (unset/on/off, cached, silent when OFF): OK"
	@$(MAKE) --no-print-directory -C atlas test

# --------------- Layer benches (L1/L2/L4: seconds-fast, no framework deps) ---------------
# tools/bench_h.cpp   = L1 heuristic-quality bench (ordering agreement,
#                       ns/query, budget-aware score, iron ALT cost model)
# tools/bench_lanes.cpp = L2 lane-exposure bench (wedge potential, detour,
#                       orz plug-complex opposing loads)
# tools/bench_l4.cpp  = L4 window-optimizer bench (annealing vs greedy vs
#                       random-restart over EPIBT op assignments on frozen
#                       arena snapshots; uses tests/planner_arena headers)
# tools/bench_sched.cpp = L5 task-assignment bench (arbitrary-order greedy =
#                       default scheduler, vs global heap-greedy, vs Hungarian
#                       optimum on synthetic snapshots; regret = %over-optimum)
# tools/bench_exec.cpp  = L6 executor-replayer bench (TPG GO/STOP discipline of
#                       default_executor.cpp mcp() reimplemented as a pluggable
#                       policy: stock-TPG vs clairvoyant ceiling vs I1 frozen-
#                       head bypass; GO-rate headroom + invalid-action rig)

LAYER_BENCH_MAPS := example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map \
                    example_problems/game.domain/maps/orz900d.map \
                    example_problems/random.domain/maps/random-64-64-10.map

bench-h:
	@mkdir -p build/bench
	@g++ -std=c++17 -O2 -I src/dp_fork tools/bench_h.cpp -o build/bench/bench_h
	@for m in $(LAYER_BENCH_MAPS); do ./build/bench/bench_h $$m 2000 12345 || exit 1; echo; done

bench-lanes:
	@mkdir -p build/bench
	@g++ -std=c++17 -O2 -I src/dp_fork tools/bench_lanes.cpp -o build/bench/bench_lanes
	@for m in $(LAYER_BENCH_MAPS); do ./build/bench/bench_lanes $$m 2000 12345 || exit 1; echo; done

bench-l4:
	@mkdir -p build/bench
	@g++ -std=c++17 -O2 -I tests/planner_arena tools/bench_l4.cpp -o build/bench/bench_l4
	@./build/bench/bench_l4 12345

# L5: warehouse_long_corridor_large (140x500), random-64-64-10, orz900d (96k).
SCHED_BENCH_MAPS := example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map \
                    example_problems/random.domain/maps/random-64-64-10.map \
                    example_problems/game.domain/maps/orz900d.map

bench-sched:
	@mkdir -p build/bench
	@g++ -std=c++17 -O2 tools/bench_sched.cpp -o build/bench/bench_sched
	@for m in $(SCHED_BENCH_MAPS); do ./build/bench/bench_sched $$m 12345 || exit 1; echo; done

# L6: executor-replayer. random-64-64-10 (open: recoverable headroom) +
# warehouse long-corridor (single-lane: physical cascade). Built per-map; each
# run appends a built-in corridor-strip scenario for the physical-cascade ref.
EXEC_BENCH_MAPS := example_problems/random.domain/maps/random-64-64-10.map \
                   example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map

bench-exec:
	@mkdir -p build/bench
	@g++ -std=c++17 -O2 tools/bench_exec.cpp -o build/bench/bench_exec
	@for m in $(EXEC_BENCH_MAPS); do ./build/bench/bench_exec $$m 12345 || exit 1; echo; done

gg-solver:
	@mkdir -p build/tools
	@g++ -std=c++17 -O2 -pthread -I inc -I src/dp_fork -I tools tools/gg_solver.cpp -o build/tools/gg_solver
	@echo "built build/tools/gg_solver"

# Unified layer-bench harness: retro-validation scoreboard (the executable
# 6/8 sign-agreement adoption bar — runs every bench, scores its prediction
# against the measured A/B history in scripts/layer_retro_fixtures.json).
layer-check:
	@python3 scripts/layer_retro.py

# Fast guard: every layer bench must still COMPILE and pass its self-test
# (a code change must not silently break a bench's assumptions). One small
# map each; the full scoreboard is `make layer-check`.
layer-bench-smoke:
	@mkdir -p build/bench
	@g++ -std=c++17 -O2 -I src/dp_fork tools/bench_h.cpp -o build/bench/bench_h && ./build/bench/bench_h example_problems/random.domain/maps/random-64-64-10.map 200 1 | grep -q "SELF-TESTS: OK" && echo "  bench_h: OK"
	@g++ -std=c++17 -O2 -I src/dp_fork tools/bench_lanes.cpp -o build/bench/bench_lanes && ./build/bench/bench_lanes example_problems/random.domain/maps/random-64-64-10.map 200 1 | grep -q "SELF-TESTS: OK" && echo "  bench_lanes: OK"
	@g++ -std=c++17 -O2 tools/bench_sched.cpp -o build/bench/bench_sched && ./build/bench/bench_sched example_problems/random.domain/maps/random-64-64-10.map 1 | grep -q "SELF-TESTS: OK" && echo "  bench_sched: OK"
	@g++ -std=c++17 -O2 tools/bench_exec.cpp -o build/bench/bench_exec && ./build/bench/bench_exec example_problems/random.domain/maps/random-64-64-10.map 1 | grep -q "SELF-TESTS: OK" && echo "  bench_exec: OK"
	@python3 scripts/layer_retro.py --self-test

# Agent-harness guard (lorrh). harness/ is gitignored and absent from a clean
# clone, so the script skips itself there and this target is always safe to run.
harness-guard:
	@bash tests/harness_guard_test.sh

test-docker:
	docker run --rm \
		-v "$(shell pwd):/MAPF/codes" \
		-w /MAPF/codes \
		lorr26_base \
		bash -c "rm -f build/CMakeCache.txt && bash ./compile.sh && cd build && ctest --output-on-failure"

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
	rm -rf docker-build/ build-tickdump/

clean-all: clean docker-clean

# --------------- Debug Builds (local, no Docker) ---------------

debug-build:
	mkdir -p build-debug && cmake -B build-debug -DCMAKE_BUILD_TYPE=Debug . && make -C build-debug -j4

asan-build:
	mkdir -p build-asan && cmake -B build-asan -DCMAKE_BUILD_TYPE=Debug -DENABLE_ASAN=ON -DENABLE_UBSAN=ON . && make -C build-asan -j4

profile-build:
	mkdir -p build-profile && cmake -B build-profile -DCMAKE_BUILD_TYPE=RelWithDebInfo . && make -C build-profile -j4

tick-dump-build:
	mkdir -p build-tickdump && cmake -B build-tickdump -DCMAKE_BUILD_TYPE=RelWithDebInfo -DENABLE_TICK_DUMP=ON . && make -C build-tickdump -j4

all-debug-build:
	mkdir -p build-alldebug && cmake -B build-alldebug -DCMAKE_BUILD_TYPE=Debug -DENABLE_TICK_DUMP=ON . && make -C build-alldebug -j4

# Debug run shortcuts (local only)
debug-run:
	./build-debug/lifelong --inputFile example_problems/random.domain/random-example_400.json -o /dev/null -s 100 -c 1

asan-run:
	./build-asan/lifelong --inputFile example_problems/random.domain/random-example_400.json -o /dev/null -s 100 -c 1

tick-dump-run:
	./build-tickdump/lifelong --inputFile example_problems/random.domain/random-example_400.json -o results/tickdump_output.json -s 200 -c 1 2>results/ticks_raw.log
	@echo "Tick data: results/ticks_raw.log"

# LiveViz (Phase 3)
liveviz:
	python3 scripts/liveviz/server.py --port 8002
	@echo "Open http://localhost:8002/liveviz.html"

# Dashboard (Phase 6)
dashboard:
	uv run marimo run scripts/dashboard.py

dashboard-import:
	uv run python scripts/import_to_duckdb.py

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
	@echo "    make build            Build locally via compile.sh"
	@echo "    make docker-build     Build inside Docker (submission-identical)"
	@echo ""
	@echo "  Benchmark Suites:      (flags: ALLOW_DIRTY=1, TICKDUMP=0 to disable KPI tickdump)"
	@echo "    make smoke            Smoke test (500 ticks, random only)"
	@echo "    make quick            Quick test (3000 ticks, random + warehouse)"
	@echo "    make medium           Medium test (2000 ticks, 4 problems)"
	@echo "    make full             Full test (5000 ticks, all 7 problems)"
	@echo "    make <suite>-save NAME=xxx  Save checkpoint with name"
	@echo "    make quick-parallel       Quick test (parallel execution)"
	@echo "    make medium-parallel      Medium test (parallel execution)"
	@echo "    make full-parallel        Full test (parallel execution)"
	@echo "    make iron-cap-sweep       Full iron LORR_CAP sweep (CAPS/TICKS/SEEDS)"
	@echo ""
	@echo "  Single Problem:         (optional: TICKS=N)"
	@echo "    make random / warehouse / city / game / maze / room / iron"
	@echo "    make iron-mini        iron 2000-agent dev proxy (iron=10k needs 48GB)"
	@echo "    make iron-proxy-3000 / iron-proxy-4000 / iron-proxy-6000"
	@echo "    make fulfill / orz    scoreboard aliases (=warehouse / =game)"
	@echo "    (long forms still work: make bench-random, bench-warehouse, ...)"
	@echo ""
	@echo "  PlanViz (visualize latest results):"
	@echo "    make planviz-random / planviz-warehouse / planviz-city"
	@echo "    make planviz-game / planviz-maze / planviz-room / planviz-iron"
	@echo "    make planviz-iron-mini  (iron map, 2000-agent run; or remote-planviz-iron-mini = run+view)"
	@echo ""
	@echo "  Baselines:"
	@echo "    make baseline         Record smoke as baseline"
	@echo "    make baseline-quick   Record quick as baseline"
	@echo "    make baseline-full    Record full as baseline"
	@echo ""
	@echo "  Tests:"
	@echo "    make test             Run unit tests (local build)"
	@echo "    make test-standalone  Run tooling guard tests"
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
	@echo "    make docker-clean     Clean Docker/tickdump builds"
	@echo ""
	@echo "  Remote (ssh.almightty.org):"
	@echo "    make remote-push              Push code + provenance to remote"
	@echo "    make remote-build             Build on remote (native by default)"
	@echo "    make remote-smoke             Smoke benchmark on remote"
	@echo "    make remote-quick             Quick benchmark on remote"
	@echo "    make remote-medium            Medium benchmark on remote"
	@echo "    make remote-full              Full benchmark on remote"
	@echo "    make remote-<map>             random|warehouse|city|game|maze|room|iron"
	@echo "    make remote-iron-mini         iron 2000-agent dev proxy (fits 19GB dev box)"
	@echo "    make remote-iron-proxy-3000 / remote-iron-proxy-4000 / remote-iron-proxy-6000"
	@echo "    make remote-bench-iron-mini   long-form alias for remote-iron-mini"
	@echo "    make remote-iron-cap-sweep    Full iron LORR_CAP sweep (CAPS/TICKS/SEEDS)"
	@echo "    make remote-ab PROBLEM=...    Paired A/B benchmark via env arms"
	@echo "    make remote-fulfill / remote-orz  scoreboard aliases"
	@echo "    (long forms still work: make remote-bench-random, ...)"
	@echo "    make remote-full-parallel     Full parallel on remote"
	@echo "    make remote-fetch             Fetch results to local"
	@echo "    make remote-results           Fetch + show latest results"
	@echo "    make remote-planviz-random    Fetch + planviz random"
	@echo "    make remote-status            Check remote status"
	@echo "    make remote-ssh               SSH into remote"
	@echo ""
	@echo "  Results:"
	@echo "    make results-latest   Show latest results"
	@echo "    make results-baseline Show baseline results"
	@echo "    make results-compare  Compare latest vs baseline"

# ============================================================
# Track D planner arena (framework-independent micro-benchmark)
# ============================================================
arena:
	@mkdir -p build
	g++ -std=c++17 -O2 -Wall -Wextra -pedantic -o build/arena tests/planner_arena/arena_main.cpp
	@echo "built build/arena -- run: ./build/arena smoke"

# W3b pre-registered race: windowed-LaCAM (wlacam) vs pibt1/epibt on the
# SMALL/DENSE archetypes (maze16, rooms, random_dense, open8) x {nd,hd} x
# budgets {200,1000,5000}us x >=8 paired seeds. Prints the table + G-WL1/2/3.
arena-race:
	@mkdir -p build
	g++ -std=c++17 -O2 -Wall -Wextra -pedantic -I tests/planner_arena \
		-o build/arena_race tests/planner_arena/race_wlacam.cpp
	@echo "built build/arena_race -- run: ./build/arena_race --seeds 8"

# ---------------------------------------------------------------------------
# rovnou (from-scratch planner/executor/scheduler) on remote
#
# rovnou is selected purely by environment, so every target below is the normal
# bench/ab path with an env prefix. Knobs stay overridable on the command line:
#
#   make remote-rovnou-orz                      # live + structural dispatch
#   make remote-rovnou-orz PORTAL=1             # + hierarchical portal kernel
#   make remote-rovnou-orz PORTAL=1 PORTAL_TILE=32 TICKS=3000
#   make remote-rovnou-ab PROBLEM=game          # dp_fork vs rovnou, paired
#   make remote-rovnou-portal-ab PROBLEM=game   # portal off vs on, paired
#   make remote-rovnou-test                     # rovnou unit suite on remote
#   make remote-planviz-rovnou-orz              # bench then visualise
#
# ENV= injects arbitrary knobs into any remote-bench-env run.
# ---------------------------------------------------------------------------
comma := ,
ROVNOU_MODE ?= live
DISPATCH    ?= 1
PORTAL      ?=
PORTAL_TILE ?=
PORTAL_PRICE ?=
PRICE_LAMBDA ?=
PRICE_MAX    ?=
PRICE_PERIOD ?=
PRICE_ALPHA  ?=
ORI_H       ?=
PATH_SCORE  ?=
DEADLINE    ?=
DEADLINE_UNITS ?=
FLOW_THREADS ?=
FLOW        ?=
FLOW_LAMBDA ?=
FLOW_PERIOD ?=
FLOW_BATCH  ?=
LANES       ?=
LANES_PENALTY ?=
HEAT        ?=

ROVNOU_BASE_ENV := LORR_ROVNOU=1 LORR_ROVNOU_MODE=$(ROVNOU_MODE) LORR_ROVNOU_DISPATCH=$(DISPATCH)
ROVNOU_PORTAL_ENV := $(if $(PORTAL),LORR_ROVNOU_PORTAL=$(PORTAL)) $(if $(PORTAL_TILE),LORR_ROVNOU_PORTAL_TILE=$(PORTAL_TILE)) \
	$(if $(PORTAL_PRICE),LORR_ROVNOU_PORTAL_PRICE=$(PORTAL_PRICE)) \
	$(if $(PRICE_LAMBDA),LORR_ROVNOU_PORTAL_PRICE_LAMBDA=$(PRICE_LAMBDA)) \
	$(if $(PRICE_MAX),LORR_ROVNOU_PORTAL_PRICE_MAX=$(PRICE_MAX)) \
	$(if $(PRICE_PERIOD),LORR_ROVNOU_PORTAL_PRICE_PERIOD=$(PRICE_PERIOD)) \
	$(if $(PRICE_ALPHA),LORR_ROVNOU_PORTAL_PRICE_ALPHA=$(PRICE_ALPHA))
ROVNOU_O1_ENV := $(if $(ORI_H),LORR_ROVNOU_ORI_H=$(ORI_H))
ROVNOU_P1_ENV := $(if $(PATH_SCORE),LORR_ROVNOU_PATH_SCORE=$(PATH_SCORE))
ROVNOU_X1_ENV := $(if $(DEADLINE),LORR_ROVNOU_DEADLINE=$(DEADLINE)) $(if $(DEADLINE_UNITS),LORR_ROVNOU_DEADLINE_UNITS_PER_MS=$(DEADLINE_UNITS))
ROVNOU_C1_ENV := $(if $(FLOW_THREADS),LORR_ROVNOU_FLOW_THREADS=$(FLOW_THREADS)) \
	$(if $(FLOW),LORR_ROVNOU_FLOW=$(FLOW)) $(if $(FLOW_LAMBDA),LORR_ROVNOU_FLOW_LAMBDA=$(FLOW_LAMBDA)) \
	$(if $(FLOW_PERIOD),LORR_ROVNOU_FLOW_PERIOD=$(FLOW_PERIOD)) \
	$(if $(FLOW_BATCH),LORR_ROVNOU_FLOW_BATCH=$(FLOW_BATCH)) \
	$(if $(LANES),LORR_ROVNOU_LANES=$(LANES)) $(if $(LANES_PENALTY),LORR_ROVNOU_LANES_PENALTY=$(LANES_PENALTY))
ROVNOU_DIAG_ENV := $(if $(HEAT),LORR_ROVNOU_HEAT=$(HEAT))
ROVNOU_ENV := $(strip $(ROVNOU_BASE_ENV) $(ROVNOU_PORTAL_ENV) $(ROVNOU_O1_ENV) $(ROVNOU_P1_ENV) $(ROVNOU_X1_ENV) $(ROVNOU_C1_ENV) $(ROVNOU_DIAG_ENV))
ROVNOU_EXPECT := rovnou=on$(if $(PORTAL),$(comma)rovnou_portal=on)$(if $(PORTAL_PRICE),$(comma)rovnou_portal_price=on)$(if $(ORI_H),$(comma)ori_h=on)$(if $(PATH_SCORE),$(comma)path_score=on)$(if $(DEADLINE),$(comma)rovnou_deadline=on)$(if $(DEADLINE_UNITS),$(comma)rovnou_deadline_units_per_ms=$(DEADLINE_UNITS))$(if $(FLOW_THREADS),$(comma)rovnou_flow_threads=$(FLOW_THREADS))$(if $(FLOW_BATCH),$(comma)rovnou_flow_batch=$(FLOW_BATCH))$(if $(HEAT),$(comma)rovnou_heat=on)
ROVNOU_DEFAULT_TICKS = $(if $(filter game orz orz_t2000 orz_boot_3600 orz_boot_5000 orz_boot_6500,$(PROBLEM)),5000,3000)
ROVNOU_AB_ARGS ?= --ticks $(ROVNOU_DEFAULT_TICKS) --seeds 8

# Generic env-carrying bench. ENV is a space-separated K=V list.
remote-bench-env: remote-bench-problem-check remote-push
	@echo "==> remote bench: $(PROBLEM)  env[$(ENV)]"
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && LORR_USE_PROVENANCE=1 $(ENV) bash ./scripts/bench.sh --problem $(PROBLEM) $(if $(TICKS),--ticks $(TICKS)) $(if $(SEEDS),--seeds $(SEEDS)) $(if $(EXPECT),--expect '$(EXPECT)') $(TICKDUMP_FLAG) $(PROFILE_FLAG) $(REMOTE_LOCAL_FLAG)"
	@$(MAKE) remote-fetch-latest

# Every rovnou run asserts it actually engaged, so a silently-off arm cannot be
# mistaken for a null result (this exact failure produced three void orz runs).
remote-rovnou-bench:
	@$(MAKE) remote-bench-env PROBLEM=$(PROBLEM) TICKS="$(or $(TICKS),$(ROVNOU_DEFAULT_TICKS))" ENV="$(ROVNOU_ENV)" \
		EXPECT="$(ROVNOU_EXPECT)"

define _rovnou_map
remote-rovnou-$(1):
	@$$(MAKE) remote-rovnou-bench PROBLEM=$(2)
remote-planviz-rovnou-$(1): remote-rovnou-$(1) planviz-$(1)
endef
$(eval $(call _rovnou_map,random,random))
$(eval $(call _rovnou_map,rand,random))
$(eval $(call _rovnou_map,warehouse,warehouse))
$(eval $(call _rovnou_map,fulfill,warehouse))
$(eval $(call _rovnou_map,city,city))
$(eval $(call _rovnou_map,bos,city))
$(eval $(call _rovnou_map,game,game))
$(eval $(call _rovnou_map,orz,game))
# V5 G0-B honest K-ladder. orz-t2000 / orz-proxy_3600 are deterministic
# doublings of the official task file and are forbidden for judgement; the boot
# rungs bootstrap-resample real task pairs. See scripts/make_bootstrap_proxy.py.
$(eval $(call _rovnou_map,orz-boot-3600,orz_boot_3600))
$(eval $(call _rovnou_map,orz-boot-5000,orz_boot_5000))
$(eval $(call _rovnou_map,orz-boot-6500,orz_boot_6500))
$(eval $(call _rovnou_map,orz-t2000,orz_t2000))
$(eval $(call _rovnou_map,maze,maze))
$(eval $(call _rovnou_map,room,room))
$(eval $(call _rovnou_map,iron-mini,iron_mini))

# dp_fork incumbent (A) vs rovnou (B), paired, same seeds.
remote-rovnou-ab:
	@$(MAKE) remote-ab PROBLEM=$(PROBLEM) A="" B="$(ROVNOU_ENV)" \
		EXPECT_A='rovnou=off' EXPECT_B='$(ROVNOU_EXPECT)' ARGS="$(ROVNOU_AB_ARGS) $(ARGS)"

# O-1: h(cell,ori) off vs on, both arms rovnou. Isolates the orientation kernel.
# The B arm carries whatever congestion knobs the caller pinned (FLOW/LANES), so
# the lambda re-sweep required by O-1's exit runs through this same target.
remote-rovnou-ori-ab:
	@$(MAKE) remote-ab PROBLEM=$(PROBLEM) \
		A="$(strip $(ROVNOU_BASE_ENV) $(ROVNOU_PORTAL_ENV) $(ROVNOU_X1_ENV) $(ROVNOU_C1_ENV) $(ROVNOU_DIAG_ENV))" \
		B="$(strip $(ROVNOU_BASE_ENV) $(ROVNOU_PORTAL_ENV) LORR_ROVNOU_ORI_H=1 $(ROVNOU_X1_ENV) $(ROVNOU_C1_ENV) $(ROVNOU_DIAG_ENV))" \
		EXPECT_A='ori_h=off' EXPECT_B='ori_h=on' ARGS="$(ROVNOU_AB_ARGS) $(ARGS)"

# C-1b: Jacobi (one-shot) vs Gauss-Seidel batched counter-flow tally. Both arms
# carry the same flow/lanes pins; only the sweep order differs.
FLOW_BATCH_B ?= 128
remote-rovnou-flowbatch-ab:
	@$(MAKE) remote-ab PROBLEM=$(PROBLEM) \
		A="$(strip $(ROVNOU_BASE_ENV) $(ROVNOU_O1_ENV) $(ROVNOU_X1_ENV) $(ROVNOU_C1_ENV))" \
		B="$(strip $(ROVNOU_BASE_ENV) $(ROVNOU_O1_ENV) $(ROVNOU_X1_ENV) $(ROVNOU_C1_ENV) LORR_ROVNOU_FLOW_BATCH=$(FLOW_BATCH_B))" \
		EXPECT_A='rovnou_flow_batch=0' EXPECT_B='rovnou_flow_batch=$(FLOW_BATCH_B)' \
		ARGS="$(ROVNOU_AB_ARGS) $(ARGS)"

# Portal kernel off vs on, both arms rovnou. Isolates the portal knob.
remote-rovnou-portal-ab:
	@$(MAKE) remote-ab PROBLEM=$(PROBLEM) \
		A="$(ROVNOU_BASE_ENV)" \
		B="$(ROVNOU_BASE_ENV) LORR_ROVNOU_PORTAL=1 $(if $(PORTAL_TILE),LORR_ROVNOU_PORTAL_TILE=$(PORTAL_TILE))" \
		EXPECT_A='rovnou_portal=off' EXPECT_B='rovnou_portal=on' ARGS="$(ROVNOU_AB_ARGS) $(ARGS)"

# Portal price off vs on, both arms portal-ON. Isolates the pricing knob.
PRICE_LAMBDA ?=
remote-rovnou-price-ab:
	@$(MAKE) remote-ab PROBLEM=$(PROBLEM) \
		A="$(ROVNOU_BASE_ENV) LORR_ROVNOU_PORTAL=1 $(if $(PORTAL_TILE),LORR_ROVNOU_PORTAL_TILE=$(PORTAL_TILE))" \
		B="$(ROVNOU_BASE_ENV) LORR_ROVNOU_PORTAL=1 $(if $(PORTAL_TILE),LORR_ROVNOU_PORTAL_TILE=$(PORTAL_TILE)) LORR_ROVNOU_PORTAL_PRICE=1 $(if $(PRICE_LAMBDA),LORR_ROVNOU_PORTAL_PRICE_LAMBDA=$(PRICE_LAMBDA))" \
		EXPECT_A='rovnou_portal=on,rovnou_portal_price=off' \
		EXPECT_B='rovnou_portal=on,rovnou_portal_price=on' ARGS="$(ROVNOU_AB_ARGS) $(ARGS)"

remote-rovnou-test: remote-push
	@echo "==> rovnou unit suite on remote"
	ssh $(REMOTE_HOST) "cd $(REMOTE_DIR) && make -C rovnou test"

.PHONY: remote-bench-env remote-rovnou-bench remote-rovnou-ab remote-rovnou-price-ab \
        remote-rovnou-portal-ab remote-rovnou-ori-ab remote-rovnou-flowbatch-ab \
        remote-rovnou-test \
        remote-rovnou-random remote-rovnou-rand remote-rovnou-warehouse \
        remote-rovnou-fulfill remote-rovnou-city remote-rovnou-bos \
        remote-rovnou-game remote-rovnou-orz remote-rovnou-orz-t2000 remote-rovnou-maze \
        remote-rovnou-orz-boot-3600 remote-rovnou-orz-boot-5000 remote-rovnou-orz-boot-6500 \
        remote-rovnou-room remote-rovnou-iron-mini \
        remote-planviz-rovnou-random remote-planviz-rovnou-rand \
        remote-planviz-rovnou-warehouse remote-planviz-rovnou-fulfill \
        remote-planviz-rovnou-city remote-planviz-rovnou-bos \
        remote-planviz-rovnou-game remote-planviz-rovnou-orz remote-planviz-rovnou-orz-t2000 \
        remote-planviz-rovnou-orz-boot-3600 remote-planviz-rovnou-orz-boot-5000 \
        remote-planviz-rovnou-orz-boot-6500 \
        remote-planviz-rovnou-maze remote-planviz-rovnou-room \
        remote-planviz-rovnou-iron-mini

# ---------------------------------------------------------------------------
# Leaderboard watcher (repo root leaderboard.json, hourly via cron or watch)
# ---------------------------------------------------------------------------
leaderboard-fetch:
	@bash scripts/fetch_leaderboard.sh --summary

leaderboard-watch:
	@echo "==> hourly leaderboard watch (Ctrl-C to stop)"
	@while true; do bash scripts/fetch_leaderboard.sh --summary; sleep 3600; done

.PHONY: leaderboard-fetch leaderboard-watch
