# rovnou — standalone build/test (independent of the repo root build).
# Usage: make -C rovnou test
CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -UNDEBUG -pthread
BUILD := build

# Auto-discovered: a test file that exists but is not listed would be a test
# that silently never runs. 13 of them were dark before this became a wildcard.
TESTS := $(patsubst tests/%.cpp,%,$(wildcard tests/*_test.cpp))
TOOLS := rovnou_preprocess
ADAPTERS_SRC := adapters/rovnou_entry.cpp

.PHONY: test clean
test: $(TESTS:%=$(BUILD)/%) $(TOOLS:%=$(BUILD)/%)
	@for t in $(TESTS); do ./$(BUILD)/$$t && echo "PASS $$t" || exit 1; done
	@python3 bench/ctr_view.py --self-test
	@python3 bench/ledger_view.py --self-test
	@python3 bench/bench.py --self-test
	@./$(BUILD)/rovnou_preprocess --self-test
	@echo "rovnou: ALL GREEN"

$(BUILD)/%: tests/%.cpp $(ADAPTERS_SRC) adapters/*.h core/*.h static/*.h slow/*.h mid/*.h fast/*.h exec/*.h telemetry/*.h sim/*.h tests/harness/*.h
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) $< $(ADAPTERS_SRC) -o $@

$(BUILD)/rovnou_preprocess: static/preprocess_main.cpp adapters/*.h core/*.h static/*.h slow/*.h mid/*.h fast/*.h exec/*.h telemetry/*.h
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) $< -o $@

clean:
	rm -rf $(BUILD)
