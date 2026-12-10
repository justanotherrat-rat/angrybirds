CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror -Isrc
LIB = src/params.cc src/propagation.cc src/scenario.cc src/linkbudget.cc src/rate_planner.cc src/measurement.cc src/traffic_plan.cc

all: build/linkbudget build/run_tests
build/old_ref_dir:
	@mkdir -p build
build/linkbudget: tools/linkbudget_main.cc $(LIB) $(wildcard src/*.h)
	@mkdir -p build && $(CXX) $(CXXFLAGS) -o $@ tools/linkbudget_main.cc $(LIB)
build/run_tests: tests/test_main.cc tests/test_input.cc tests/test_prop.cc tests/test_measurement.cc tests/test_planner.cc tests/test_traffic_plan.cc $(LIB) $(wildcard src/*.h tests/*.h)
	@mkdir -p build && $(CXX) $(CXXFLAGS) -Itests -o $@ tests/test_main.cc tests/test_input.cc tests/test_prop.cc tests/test_measurement.cc tests/test_planner.cc tests/test_traffic_plan.cc $(LIB)
test: build/run_tests
	./build/run_tests
golden:
	$(CXX) -std=c++17 -O2 -o build/old_ref tests/golden/old_reference.cc && ./build/old_ref > tests/golden/old_impl_table.csv
clean:
	rm -rf build
.PHONY: all test clean golden
