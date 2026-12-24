CXX ?= c++
CXXFLAGS ?= -O2 -Wall -Wextra -Werror -pedantic

.PHONY: check clean
check:
	mkdir -p build
	$(CXX) $(CXXFLAGS) -std=c++17 firmware/check.cpp -o build/luna-check
	./build/luna-check
	python3 analysis/compare_runs.py
	python3 analysis/design_checks.py

clean:
	rm -f build/luna-check
