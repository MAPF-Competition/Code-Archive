# atlas -- standalone build/test, independent of the repo-root build.
#
# Two suites, two boundaries:
#
#   make -C atlas unit       framework-FREE: stdlib + atlas headers only.
#                            No ../inc, no boost, no ../src/*.cpp. This is the
#                            proof that Atlas algorithms compile independently.
#
#   make -C atlas contract   DIFFERENTIAL against the official simulator: each
#                            test compiles src/ActionModel.cpp in (via
#                            tests/contract/oracle.h) and links ../src/Grid.cpp,
#                            so it needs -I../inc and the boost headers.
#
#   make -C atlas standalone compile the Atlas algorithm library objects with the
#                            unit (framework-free) flags into build/libatlas.a.
#
#   make -C atlas test       unit, then contract. This is what the repo-root
#                            `make contract-test` invokes; it must keep running
#                            the existing differential suite.
#
# Every source set is AUTO-DISCOVERED by wildcard/find. A test that exists on
# disk but is never built is the exact failure mode this repo has shipped before
# (a suite that "passes" because it silently runs nothing). Build output lives
# under build/ and is excluded from every discovery glob so it can never be
# mistaken for a source.
CXX ?= g++
AR  ?= ar
BUILD := build

# --- framework-free flags: stdlib + atlas headers (-I. == the atlas root) ONLY.
# Adding -I../inc, a boost include, or an ../src translation unit here would
# defeat the entire purpose of the unit boundary.
UNIT_FLAGS := -std=c++17 -O2 -Wall -Wextra -UNDEBUG -pthread -I.

# --- differential flags: reach the protected simulator as the test oracle.
BOOST_INC ?= $(shell brew --prefix boost 2>/dev/null)/include
CONTRACT_FLAGS := -std=c++17 -O2 -Wall -Wextra -UNDEBUG -pthread \
                  -I../inc -I.. $(if $(wildcard $(BOOST_INC)),-I$(BOOST_INC),)
ORACLE_SRC := ../src/Grid.cpp

# --- pristine differential flags: the SAME differential suite, but the vendored
# pristine protected headers (tests/pristine/inc) come FIRST on the include path
# so the pristine inc/ActionModel.h shadows the locally-CONTAMINATED one that
# `#include`s the legacy edge-usage header. This is the independence gate for
# blocker B3: the contract oracle compiles ../src/ActionModel.cpp, which includes
# inc/ActionModel.h, which transitively pulls in the legacy tree -- yet
# dependency_scan.sh only scans atlas/** and cannot see a contamination that
# lives in inc/. Shadowing inc/ActionModel.h with the pristine header drops the
# legacy include. Shadowing ALONE is not the teeth, though: -I../inc must stay
# (the pristine framework headers need it) and ../inc/../src still holds the
# legacy tree, so a re-contaminated shadow header would resolve its legacy include
# through that backdoor and compile clean. The teeth are a header-provenance check
# in the per-test recipe below (-H trace + verify_pristine.sh --scan-trace), which
# fails if the pristine build opened any legacy header. (Comments here deliberately
# avoid the literal legacy tree name so this Makefile stays clean under
# dependency-check.)
PRISTINE_DIR     := tests/pristine
PRISTINE_INC     := $(PRISTINE_DIR)/inc
PRISTINE_BUILD   := $(BUILD)/pristine
PRISTINE_HEADERS := $(wildcard $(PRISTINE_INC)/*.h)
CONTRACT_PRISTINE_FLAGS := -std=c++17 -O2 -Wall -Wextra -UNDEBUG -pthread \
                  -I$(PRISTINE_INC) -I../inc -I.. \
                  $(if $(wildcard $(BOOST_INC)),-I$(BOOST_INC),)

# --- integration flags: real-validator concurrency-interleaving tests
# (recovery §10 tests/integration/). Pristine protected headers FIRST so the
# unmodified protected TaskManager (compiled in from tests/pristine/src) decides
# schedule errors; -I. keeps the atlas headers reachable. A test supplies its own
# no-op Logger, so no boost::log LINK is needed (only the boost headers to compile
# Logger.h). The build/ tree is never a source.
INTEGRATION_FLAGS := -std=c++17 -O2 -Wall -Wextra -UNDEBUG -pthread \
                  -I$(PRISTINE_INC) -I../inc -I. \
                  $(if $(wildcard $(BOOST_INC)),-I$(BOOST_INC),)
PRISTINE_TM_SRC := $(PRISTINE_DIR)/src/TaskManager.cpp

# --- discovery (build/ and tests/ are never library/header sources).
UNIT_TESTS        := $(patsubst tests/unit/%.cpp,%,$(wildcard tests/unit/*_test.cpp))
CONTRACT_TESTS    := $(patsubst tests/contract/%.cpp,%,$(wildcard tests/contract/*_test.cpp))
INTEGRATION_TESTS := $(patsubst tests/integration/%.cpp,%,$(wildcard tests/integration/*_test.cpp))

# Atlas algorithm headers, for rebuild dependency tracking. Excludes build/ and
# every test tree (oracle.h and the differential fixtures are not library API).
ATLAS_HEADERS := $(patsubst ./%,%,$(shell find . -name '*.h' \
                   -not -path './build/*' -not -path './tests/*'))
CONTRACT_HEADERS := $(wildcard tests/contract/*.h) $(ATLAS_HEADERS)

# Library sources: every atlas/**/*.cpp EXCEPT the test trees and the framework
# entry adapters (which include protected headers and belong to the linked
# framework build, not the standalone library). There are legitimately zero of
# these today; the target must still exist and pick them up as they land.
STANDALONE_SRC := $(patsubst ./%,%,$(shell find . -name '*.cpp' \
                    -not -path './build/*' \
                    -not -path './tests/*' \
                    -not -path './tools/*' \
                    -not -path './integration/framework_*_entry.cpp'))
STANDALONE_OBJ := $(patsubst %.cpp,$(BUILD)/obj/%.o,$(STANDALONE_SRC))

.PHONY: test unit contract contract-pristine integration pristine-verify standalone dependency-check clean tools runtime-report tsan

# `test` is the root `contract-test` entry point: unit first, then the existing
# differential suite, then the real-validator integration interleavings. Order
# matters -- prove the framework-free boundary before the oracle and the bridge.
evidence-guard:
	@bash tools/evidence_guard.sh

# THE ANALYZERS ARE INSTRUMENTS, AND AN UNTESTED INSTRUMENT IS NOT ONE. tools/tick_ledger.py is
# the only thing in this repository that measures atlas and the incumbent under IDENTICAL
# semantics, and it shipped the headline fulfilment diagnosis with no test of any kind -- after
# having already produced one false finding (atlas idle 25.3%, which was its own parse bug).
# evidence-guard proves the ARTIFACTS survive a clean checkout; this proves the READER that turns
# them into a verdict still means what it meant. stdlib unittest only: this build has no pip
# dependency and must not acquire one.
tools:
	@python3 -m unittest discover -s tests/tools -p '*_test.py' -q \
	  && echo "PASS tools (measurement analyzers)"

test: unit contract integration tools evidence-guard
	@echo "atlas: ALL GREEN (unit + contract + integration + tools + evidence)"

# READ-ONLY DIAGNOSTIC over ONE existing log: how was the 1-second planning call
# actually spent (scheduler vs planner), and did Atlas run any parallel region at
# all. It does not build, does not launch ../build/lifelong, deletes no artifact,
# runs no benchmark, and compares no arms -- a "reporter" that can start a run is
# a reporter whose output will eventually be quoted as effect evidence.
#
# The inputs it refuses to invent:
#   LOG            required, must exist, must be NON-EMPTY. An analyzer handed a
#                  missing or truncated file must fail loudly here, not sail on
#                  and print a plausible zero for a number nobody measured.
#   EXPECT_WINDOWS optional, supplied only by a caller who KNOWS the run cadence.
#                  Never inferred from the filename or the tick count; absent
#                  means coverage is UNKNOWN and the report says so.
#   REQUIRE_FINAL  =1 makes a heartbeat-only log exit nonzero. [ATLAS:WALL] fires
#                  every 32 planning cycles, so a 300-window run's LAST printed
#                  line is a window-288 SNAPSHOT, not an episode total; this is
#                  the flag a caller sets when it needs the whole episode proven.
#                  =0 or unset must NOT pass the flag.
#
# EXIT STATUS: 0 when the reporter succeeds (COMPLETE/PARTIAL/UNKNOWN), NONZERO
# when it refuses the log -- make must fail when the log does. It cannot preserve
# WHICH nonzero: GNU make collapses every failed recipe to exit 2, so INVALID (the
# reporter's 1) and a usage error (its 2) are indistinguishable here. A caller that
# needs the frozen 0/1/2 table must run tools/runtime_budget_report.py directly.
# Do not "fix" this by swallowing the status -- nonzero staying nonzero is the part
# that matters, and a target that exits 0 on a corrupt log is the failure this
# whole node exists to prevent.
runtime-report:
	@test -n "$(LOG)" || { echo "runtime-report: LOG=/absolute/path/to/run.log is required" >&2; exit 2; }
	@test -f "$(LOG)" || { echo "runtime-report: LOG does not exist: $(LOG)" >&2; exit 2; }
	@test -s "$(LOG)" || { echo "runtime-report: LOG is empty: $(LOG)" >&2; exit 2; }
	@python3 tools/runtime_budget_report.py --log "$(LOG)" \
	  $(if $(EXPECT_WINDOWS),--expect-windows $(EXPECT_WINDOWS),) \
	  $(if $(filter 1,$(REQUIRE_FINAL)),--require-final,)

# ---------------------------------------------------------------- unit ---------
# Framework-free. Passes (and says so) when tests/unit/ is empty so that the
# agents landing the first algorithm unit tests in parallel are never blocked.
unit: $(UNIT_TESTS:%=$(BUILD)/unit/%)
	@if [ -z "$(strip $(UNIT_TESTS))" ]; then \
	  echo "atlas unit: 0 framework-free tests under tests/unit/; boundary target wired, nothing to run yet"; \
	else \
	  for t in $(UNIT_TESTS); do ./$(BUILD)/unit/$$t || exit 1; echo "PASS unit/$$t"; done; \
	  echo "atlas unit: ALL GREEN ($(words $(UNIT_TESTS)) framework-free test(s))"; \
	fi

# Each unit test links the framework-free library objects, so a module may keep
# its nontrivial algorithm in a .cpp (IMPLEMENTATION_PLAN 3.2) instead of being
# forced header-inline by a single-TU recipe. The objects are compiled with the
# unit flags, so the framework-free boundary is preserved. Header-inline modules
# emit only weak/COMDAT symbols and dedup cleanly; non-inline defs resolve from
# their object. $(STANDALONE_OBJ) is empty-safe.
$(BUILD)/unit/%: tests/unit/%.cpp $(STANDALONE_OBJ) $(ATLAS_HEADERS)
	@mkdir -p $(BUILD)/unit
	$(CXX) $(UNIT_FLAGS) $< $(STANDALONE_OBJ) -o $@

# ------------------------------------------------------------ contract ---------
# Differential simulator suite. This must NEVER be empty: an empty contract set
# means the 11 protected-simulator differential tests silently vanished, so we
# fail loudly rather than report a green suite that ran nothing.
contract: $(CONTRACT_TESTS:%=$(BUILD)/contract/%)
	@if [ -z "$(strip $(CONTRACT_TESTS))" ]; then \
	  echo "atlas contract: 0 differential tests discovered under tests/contract/ -- REGRESSION, the differential suite must never be empty" >&2; \
	  exit 1; \
	fi
	@for t in $(CONTRACT_TESTS); do ./$(BUILD)/contract/$$t || exit 1; echo "PASS contract/$$t"; done
	@echo "atlas contract: ALL GREEN ($(words $(CONTRACT_TESTS)) differential test(s))"

$(BUILD)/contract/%: tests/contract/%.cpp $(STANDALONE_OBJ) $(CONTRACT_HEADERS)
	@mkdir -p $(BUILD)/contract
	$(CXX) $(CONTRACT_FLAGS) $< $(STANDALONE_OBJ) $(ORACLE_SRC) -o $@

# ------------------------------------------------- contract-pristine ---------
# The SAME differential suite as `contract`, built against the vendored PRISTINE
# upstream protected headers with the legacy tree OFF the include path. This is
# the B3 independence proof: the pristine inc/ActionModel.h has no legacy include,
# so a suite that still transitively needed the legacy tree would fail to compile
# here. verify_pristine.sh runs FIRST (order-only prerequisite), so a drifted,
# absent, or unverifiable vendored header fails the gate before an object builds.
# Objects go under build/pristine so this gate never collides with `contract`.
contract-pristine: pristine-verify $(CONTRACT_TESTS:%=$(PRISTINE_BUILD)/%)
	@if [ -z "$(strip $(CONTRACT_TESTS))" ]; then \
	  echo "atlas contract-pristine: 0 differential tests discovered under tests/contract/ -- REGRESSION, the differential suite must never be empty" >&2; \
	  exit 1; \
	fi
	@for t in $(CONTRACT_TESTS); do ./$(PRISTINE_BUILD)/$$t || exit 1; echo "PASS contract-pristine/$$t"; done
	@echo "atlas contract-pristine: ALL GREEN ($(words $(CONTRACT_TESTS)) differential test(s), pristine protected headers, legacy tree excluded)"

# Vendor + sha256-verify the pristine protected headers against MANIFEST.sha256.
# Idempotent; fails loudly on drift, on absence without network, or any mismatch.
pristine-verify:
	@bash tools/verify_pristine.sh

$(PRISTINE_BUILD)/%: tests/contract/%.cpp $(STANDALONE_OBJ) $(CONTRACT_HEADERS) $(PRISTINE_HEADERS) | pristine-verify
	@mkdir -p $(PRISTINE_BUILD)
	@# TEETH (header provenance). -I../inc must stay -- the pristine framework
	@# headers (Grid.h, States.h, ...) live under ../inc -- but ../inc/../src holds
	@# the legacy tree, so a re-contaminated shadow header could resolve its legacy
	@# include through that backdoor and still compile clean. Include-path
	@# exclusion alone is therefore toothless. So trace every header this TU opens
	@# (-H, through the shadowed inc/ActionModel.h that is the contamination point)
	@# and assert the trace reached NO legacy tree. verify_pristine.sh --scan-trace
	@# owns the literal legacy names, keeping them out of this Makefile (which
	@# dependency_scan.sh scans). A failure here is a real gate failure.
	@$(CXX) $(CONTRACT_PRISTINE_FLAGS) -fsyntax-only -H $< 2> $@.htrace \
	  || { cat $@.htrace >&2; rm -f $@.htrace; exit 1; }
	@bash tools/verify_pristine.sh --scan-trace $@.htrace
	@rm -f $@.htrace
	$(CXX) $(CONTRACT_PRISTINE_FLAGS) $< $(STANDALONE_OBJ) $(ORACLE_SRC) -o $@

# ------------------------------------------------------- integration ---------
# Real-validator concurrency-interleaving tests (recovery §10 tests/integration/).
# Each test compiles the PRISTINE protected TaskManager in from tests/pristine/src
# with the pristine headers FIRST on the include path, so a schedule error is
# decided by the unmodified protected validator, not a re-model. pristine-verify
# runs first (order-only) so a drifted vendored header fails before an object
# builds. Empty is a valid early state (like unit); when present, every test must
# pass. Objects go under build/integration so this never collides with contract.
integration: $(INTEGRATION_TESTS:%=$(BUILD)/integration/%)
	@if [ -z "$(strip $(INTEGRATION_TESTS))" ]; then \
	  echo "atlas integration: 0 real-validator tests under tests/integration/; target wired, nothing to run yet"; \
	else \
	  for t in $(INTEGRATION_TESTS); do ./$(BUILD)/integration/$$t || exit 1; echo "PASS integration/$$t"; done; \
	  echo "atlas integration: ALL GREEN ($(words $(INTEGRATION_TESTS)) real-validator test(s))"; \
	fi

# The literal-bridge test (owner 2nd review finding 4) compiles the PRODUCTION
# bridge translation unit itself -- the exact TU the framework wrappers call --
# under the pristine overlay (the vendored pristine Plan.h makes both ActionModel
# includes resolve to the ONE pristine copy). A specific rule beats the pattern.
$(BUILD)/integration/literal_bridge_identity_test: tests/integration/literal_bridge_identity_test.cpp integration/framework_bridge_entry.cpp $(STANDALONE_OBJ) $(PRISTINE_TM_SRC) $(PRISTINE_HEADERS) $(ATLAS_HEADERS) | pristine-verify
	@mkdir -p $(BUILD)/integration
	$(CXX) $(INTEGRATION_FLAGS) $< integration/framework_bridge_entry.cpp $(PRISTINE_TM_SRC) $(STANDALONE_OBJ) -o $@

# R2.3 step 1: the RED barrier test drives the LITERAL bridge TU's entries itself, so it needs the
# SAME link line as literal_bridge_identity -- the generic rule below does not compile
# integration/framework_bridge_entry.cpp and the test would fail to LINK, which is not the failure
# it exists to report. A specific rule beats the pattern.
$(BUILD)/integration/summary_hybrid_window_test: tests/integration/summary_hybrid_window_test.cpp integration/framework_bridge_entry.cpp ../inc/ProfTimer.h $(STANDALONE_OBJ) $(PRISTINE_TM_SRC) $(PRISTINE_HEADERS) $(ATLAS_HEADERS) | pristine-verify
	@mkdir -p $(BUILD)/integration
	$(CXX) $(INTEGRATION_FLAGS) $< integration/framework_bridge_entry.cpp $(PRISTINE_TM_SRC) $(STANDALONE_OBJ) -o $@

# The thread-ownership test (N1) drives the SAME literal production TU from TWO REAL THREADS --
# controller_next_command on main (which writes the M0 ledger) and controller_plan on a second
# thread (whose heartbeat reads it) -- so it needs the bridge TU compiled in, exactly like the
# literal-bridge test above. A specific rule beats the pattern.
#
# Running it HERE, without a sanitizer, proves only that the interleaving executes. It cannot
# return a verdict on the race, and its exit code must never be read as one: an unsynchronised
# `long long` increment does not fail, it just quietly reports a number nobody measured. The
# verdict is issued by `make -C atlas tsan`, below.
$(BUILD)/integration/summary_thread_ownership_test: tests/integration/summary_thread_ownership_test.cpp integration/framework_bridge_entry.cpp $(STANDALONE_OBJ) $(PRISTINE_TM_SRC) $(PRISTINE_HEADERS) $(ATLAS_HEADERS) | pristine-verify
	@mkdir -p $(BUILD)/integration
	$(CXX) $(INTEGRATION_FLAGS) $< integration/framework_bridge_entry.cpp $(PRISTINE_TM_SRC) $(STANDALONE_OBJ) -o $@

# N2: THE TELEMETRY-OWNERSHIP RED TEST. It drives the LITERAL production bridge TU from MAIN and a
# second thread and reads back the records the bridge printed, so it needs the SAME link line as
# literal_bridge_identity above -- the generic pattern rule below does not compile
# integration/framework_bridge_entry.cpp and the test would fail to LINK, which is not the failure
# it exists to report. A specific rule beats the pattern.
#
# ../inc/ProfTimer.h is named as a prerequisite because the test FIRES THE EXIT HOOK itself
# (LorrProf::log_process_summary, the only end-of-run callback the bridge has: src/driver.cpp
# terminates with _exit(0), which runs no destructor and no atexit). A change to that hook's
# semantics must rebuild the test that asserts what the hook prints.
$(BUILD)/integration/telemetry_ownership_test: tests/integration/telemetry_ownership_test.cpp integration/framework_bridge_entry.cpp ../inc/ProfTimer.h $(STANDALONE_OBJ) $(PRISTINE_TM_SRC) $(PRISTINE_HEADERS) $(ATLAS_HEADERS) | pristine-verify
	@mkdir -p $(BUILD)/integration
	$(CXX) $(INTEGRATION_FLAGS) $< integration/framework_bridge_entry.cpp $(PRISTINE_TM_SRC) $(STANDALONE_OBJ) -o $@

# B3/I2: THE COMMAND-PLANE LINEARIZATION ORACLE. Cloned from literal_bridge_identity above -- it
# drives the LITERAL production bridge TU, so it needs the same link line (the generic pattern rule
# does not compile integration/framework_bridge_entry.cpp and the test would fail to LINK, which is
# not the failure it exists to report).
#
# IT DIFFERS IN EXACTLY ONE WAY, and here is the justification. The oracle must land a planner
# publish BETWEEN robot k-1 and robot k of ONE executor tick. Racing a thread against that loop
# would be a TIMING test -- green by luck on the day it mattered -- so the publish is driven from a
# seam INSIDE the fleet loop (atlas::testing::run_command_fleet_seam, exec/execution_runtime.h),
# which exists ONLY under -DATLAS_COMMAND_SEAM. This is the ONLY compile line in the tree that
# defines it. Every other build -- unit, contract, integration, tsan, the root binary, the
# evaluation binary -- compiles execution_runtime.cpp without it, and the emitted production object
# is BYTE-IDENTICAL to the one built before the seam source existed (verified by sha256 of the .o).
# The seam is a FREE function, never a member, so ExecutionRuntime's layout does not depend on the
# macro and no TU in this binary can disagree about the class.
#
# Because $(STANDALONE_OBJ) already holds a seam-FREE build/obj/exec/execution_runtime.o, that one
# object is filtered out and the source is compiled into the link line instead. Linking both would
# be a duplicate definition. And forgetting the define does not silently produce a seam-less binary
# that misses the interleaving and passes: without -DATLAS_COMMAND_SEAM the header does not even
# DECLARE the seam, so the test fails to COMPILE. It cannot go green by losing its instrument.
SEAM_RUNTIME_SRC := exec/execution_runtime.cpp
SEAM_RUNTIME_OBJ := $(BUILD)/obj/exec/execution_runtime.o
SEAM_STANDALONE_OBJ := $(filter-out $(SEAM_RUNTIME_OBJ),$(STANDALONE_OBJ))

$(BUILD)/integration/command_linearization_test: tests/integration/command_linearization_test.cpp integration/framework_bridge_entry.cpp $(SEAM_RUNTIME_SRC) $(SEAM_STANDALONE_OBJ) $(PRISTINE_TM_SRC) $(PRISTINE_HEADERS) $(ATLAS_HEADERS) | pristine-verify
	@mkdir -p $(BUILD)/integration
	$(CXX) $(INTEGRATION_FLAGS) -DATLAS_COMMAND_SEAM $< integration/framework_bridge_entry.cpp $(SEAM_RUNTIME_SRC) $(PRISTINE_TM_SRC) $(SEAM_STANDALONE_OBJ) -o $@

# The process-exit hook test exercises inc/ProfTimer.h, which is stdlib-only. The generic rule
# below links the pristine TaskManager into every integration test, which drags in Logger and
# would force a SEVENTH copy of the same Logger stubs into this tree to satisfy a dependency the
# test does not have. A specific rule beats the pattern.
$(BUILD)/integration/process_exit_hook_test: tests/integration/process_exit_hook_test.cpp ../inc/ProfTimer.h
	@mkdir -p $(BUILD)/integration
	$(CXX) $(INTEGRATION_FLAGS) $< -o $@

$(BUILD)/integration/%: tests/integration/%.cpp $(STANDALONE_OBJ) $(PRISTINE_TM_SRC) $(PRISTINE_HEADERS) $(ATLAS_HEADERS) | pristine-verify
	@mkdir -p $(BUILD)/integration
	$(CXX) $(INTEGRATION_FLAGS) $< $(PRISTINE_TM_SRC) $(STANDALONE_OBJ) -o $@

# -------------------------------------------------------------- tsan ---------
# THE THREAD-OWNERSHIP RECEIPT. An assertion is not a receipt; ThreadSanitizer is.
#
# WHY THIS GATE EXISTS. The M0 ledger is written by the MAIN/EXECUTOR thread
# (controller_next_command -> b.m0.add()) and read by the PLANNER thread
# (controller_plan -> print_plan_summary -> format_m0_line / b.m0.count()). Its fields are
# plain `long long` -- no mutex, no atomic, no happens-before edge. The planner thread is
# never joined (every join in BaseSystem::simulate() is inside the tick loop; the only
# end-of-run join is ~BaseSystem(); driver.cpp calls _exit(0) and runs no destructor), so
# this is not an exit-time corner case: it is live on every window of every run, and no join
# could fix it. The measurement registry's M0 row KILLS on a live planner-thread read of
# main/executor-owned counters, and this target is the only thing in the tree that can
# actually TELL us whether one is happening, as opposed to reading the source and believing.
#
# WHY IT IS NOT WIRED INTO `test` (owner declined, deliberately). A TSan build is a
# different binary with different timing; it is an INSTRUMENT, run on demand. It is also
# EXPECTED TO FAIL today -- that failure IS the node N1 evidence -- and a permanently-red
# `make test` teaches everyone to ignore it.
#
# WHY IT BUILDS ITS OWN OBJECT TREE. TSan is only sound when EVERY translation unit in the
# binary carries -fsanitize=thread. $(STANDALONE_OBJ) is prebuilt under build/obj with the
# UNIT flags and no sanitizer, and linking those in would produce a binary that looks CLEAN
# because the un-instrumented TUs report nothing -- a green result from an instrument that
# was switched off. So the objects are rebuilt into build/tsan/obj with the sanitizer on,
# exactly as contract-pristine keeps its own build/pristine tree. The framework-free boundary
# is preserved: the standalone objects still compile with -I. only.
#
# WHAT A PASS IS NOT. The other integration tests are single-threaded, so TSan finds nothing
# in them. That is not a clean bill of health for anything; it is an instrument reporting on
# code that never raced. The test that gives TSan something to find is
# tests/integration/summary_thread_ownership_test.cpp, and its verdict is TSan's, not its own
# exit code. If this target ever goes GREEN, do not celebrate: first prove TSan is still
# switched on (a deliberately-racy scratch program must still be caught under these flags),
# because a quiet sanitizer over a race you can point at in the source means the INSTRUMENT
# is broken, and that is the finding.
#
# WHY NOT halt_on_error=1 (a deliberate deviation, recorded so it is not "fixed" back).
# halt_on_error=1 stops the process at the FIRST race. On this bridge the first race is reliably
# the FleetUtilization one (framework_bridge_entry.cpp:1772 vs :2148) -- real, but NOT the finding
# this target exists to produce. Aborting there would hide the M0 ledger receipt the measurement
# registry actually demands, and a gate that halts before it reaches its own subject reports the
# wrong number. So every race is REPORTED (halt_on_error=0, abort_on_error=0) and the process still
# EXITS 66, which still fails the target. The requirement that a detected race fail the build is
# met in full; only the stop-at-first behaviour is dropped, and dropping it is what makes the
# receipt readable.
TSAN_BUILD := $(BUILD)/tsan
TSAN_SAN   := -fsanitize=thread -g -O1 -fno-omit-frame-pointer
TSAN_UNIT_FLAGS := -std=c++17 -Wall -Wextra -UNDEBUG -pthread -I. $(TSAN_SAN)
TSAN_INTEGRATION_FLAGS := -std=c++17 -Wall -Wextra -UNDEBUG -pthread \
                  -I$(PRISTINE_INC) -I../inc -I. \
                  $(if $(wildcard $(BOOST_INC)),-I$(BOOST_INC),) $(TSAN_SAN)
TSAN_STANDALONE_OBJ := $(patsubst %.cpp,$(TSAN_BUILD)/obj/%.o,$(STANDALONE_SRC))
TSAN_OPTS := halt_on_error=0 abort_on_error=0 exitcode=66 history_size=7

# EVERY binary RUNS, and the loop does not stop at the first failure. An instrument that
# halts before it reaches its own subject is not an instrument: the integration suite is
# auto-discovered and alphabetical, and a deliberately-RED test earlier in the alphabet
# (summary_hybrid_window_test is one, by design) would otherwise suppress the M0 race receipt
# and report a build error in its place. So the two kinds of failure are separated and both
# are named: a ThreadSanitizer abort is a RACE; any other nonzero is a test failing its own
# assertions, which is a real failure but NOT a TSan finding, and must never be quoted as one.
tsan: $(INTEGRATION_TESTS:%=$(TSAN_BUILD)/%)
	@if [ -z "$(strip $(INTEGRATION_TESTS))" ]; then \
	  echo "atlas tsan: 0 integration tests discovered -- REGRESSION, the thread-ownership receipt cannot come from an empty suite" >&2; \
	  exit 1; \
	fi
	@races=0; asserts=0; \
	for t in $(INTEGRATION_TESTS); do \
	  echo "--- tsan/$$t"; \
	  TSAN_OPTIONS="$(TSAN_OPTS)" ./$(TSAN_BUILD)/$$t; rc=$$?; \
	  if [ $$rc -eq 0 ]; then \
	    echo "    tsan/$$t: no race reported (for a single-threaded test this is NOT a receipt)"; \
	  elif [ $$rc -eq 66 ] || [ $$rc -eq 134 ]; then \
	    echo "    tsan/$$t: DATA RACE REPORTED by ThreadSanitizer (exit $$rc)"; \
	    races=$$((races+1)); \
	  else \
	    echo "    tsan/$$t: failed its OWN assertions (exit $$rc) -- NOT a ThreadSanitizer finding"; \
	    asserts=$$((asserts+1)); \
	  fi; \
	done; \
	echo "atlas tsan: $$races data race(s), $$asserts assertion failure(s) across $(words $(INTEGRATION_TESTS)) integration test(s)"; \
	if [ $$races -gt 0 ] || [ $$asserts -gt 0 ]; then exit 1; fi; \
	echo "atlas tsan: no data race reported -- and remember that a quiet sanitizer over a race you can point at in the source means the INSTRUMENT is broken"

$(TSAN_BUILD)/obj/%.o: %.cpp $(ATLAS_HEADERS)
	@mkdir -p $(dir $@)
	$(CXX) $(TSAN_UNIT_FLAGS) -c $< -o $@

# stdlib-only (inc/ProfTimer.h); linking the pristine TaskManager would drag in Logger it does
# not need. Mirrors the non-tsan special case.
$(TSAN_BUILD)/process_exit_hook_test: tests/integration/process_exit_hook_test.cpp ../inc/ProfTimer.h
	@mkdir -p $(TSAN_BUILD)
	$(CXX) $(TSAN_INTEGRATION_FLAGS) $< -o $@

# B3/I2 under TSan. The linearization oracle needs -DATLAS_COMMAND_SEAM to compile AT ALL (without
# it the header does not declare the seam), and this target AUTO-DISCOVERS every integration test.
# So the generic rule below would fail to compile it and take the whole TSan receipt dark -- the
# exact failure the comment on that rule warns about. Hence a specific rule, mirroring the non-tsan
# one: seam define, seam-enabled execution_runtime.cpp compiled in, its seam-free TSan object
# filtered out of the link line.
#
# WHAT THIS RUN IS AND IS NOT. The fixture is SINGLE-THREADED by design -- the interleaving is a
# seam, not a thread -- so TSan will report NOTHING here, and that silence is not a clean bill for
# the command plane. The command-plane race receipt comes from the thread-ownership fixture and
# from the lifelong binary. What this rule buys is only that the oracle still builds and still
# fails RED under the sanitizer's flags. Its nonzero exit is its OWN assertion (a hybrid), and the
# tsan loop above correctly books that as an assertion failure and NOT as a ThreadSanitizer finding.
TSAN_SEAM_RUNTIME_OBJ := $(TSAN_BUILD)/obj/exec/execution_runtime.o
TSAN_SEAM_STANDALONE_OBJ := $(filter-out $(TSAN_SEAM_RUNTIME_OBJ),$(TSAN_STANDALONE_OBJ))

$(TSAN_BUILD)/command_linearization_test: tests/integration/command_linearization_test.cpp integration/framework_bridge_entry.cpp $(SEAM_RUNTIME_SRC) $(TSAN_SEAM_STANDALONE_OBJ) $(PRISTINE_TM_SRC) $(PRISTINE_HEADERS) $(ATLAS_HEADERS) | pristine-verify
	@mkdir -p $(TSAN_BUILD)
	$(CXX) $(TSAN_INTEGRATION_FLAGS) -DATLAS_COMMAND_SEAM $< integration/framework_bridge_entry.cpp $(SEAM_RUNTIME_SRC) $(PRISTINE_TM_SRC) $(TSAN_SEAM_STANDALONE_OBJ) -o $@

# UNLIKE the non-tsan integration build, this ONE rule links the production bridge TU into
# EVERY test. That is deliberate, and it is not laziness. The non-tsan build gives each
# bridge-driving test its own specific rule, so a new one that forgets it fails to link --
# loudly, and that is fine there. Here the set of tests is AUTO-DISCOVERED and this target is
# the only instrument that can see the M0 thread-ownership defect: if a newly-added
# bridge-driving test broke the tsan link, the receipt would go dark for a reason that has
# nothing to do with threads. Linking the TU unconditionally costs a few seconds of compile
# and cannot change a result -- a test that never calls the bridge never constructs its state.
$(TSAN_BUILD)/%: tests/integration/%.cpp integration/framework_bridge_entry.cpp $(TSAN_STANDALONE_OBJ) $(PRISTINE_TM_SRC) $(PRISTINE_HEADERS) $(ATLAS_HEADERS) | pristine-verify
	@mkdir -p $(TSAN_BUILD)
	$(CXX) $(TSAN_INTEGRATION_FLAGS) $< integration/framework_bridge_entry.cpp $(PRISTINE_TM_SRC) $(TSAN_STANDALONE_OBJ) -o $@

# ---------------------------------------------------------- standalone ---------
# Compile the framework-free Atlas library with the unit flags. Zero sources
# today is a valid state (A0 has not landed core/ yet); the target stays real so
# it archives library objects the moment they appear.
standalone: $(STANDALONE_OBJ)
	@mkdir -p $(BUILD)
	@if [ -z "$(strip $(STANDALONE_OBJ))" ]; then \
	  echo "atlas standalone: 0 library sources under atlas/ (tests and framework entries excluded); target wired, will archive them as they land"; \
	else \
	  $(AR) rcs $(BUILD)/libatlas.a $(STANDALONE_OBJ); \
	  echo "atlas standalone: archived $(words $(STANDALONE_OBJ)) object(s) -> $(BUILD)/libatlas.a"; \
	fi

$(BUILD)/obj/%.o: %.cpp $(ATLAS_HEADERS)
	@mkdir -p $(dir $@)
	$(CXX) $(UNIT_FLAGS) -c $< -o $@

# ---------------------------------------------------- dependency-check ---------
# Reject legacy names and framework includes in compilable atlas sources. The
# scanner takes an optional root so its own self-test can point it at a scratch
# copy with a planted violation.
dependency-check:
	@bash tools/dependency_scan.sh ..

clean:
	rm -rf $(BUILD)
