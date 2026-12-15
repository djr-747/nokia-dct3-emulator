#!/usr/bin/env bash
# Run under tools/safe_run.sh --kind build. See ff05aff for baseline recipe.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
mkdir -p build
lib=src/lib/gsm_sim
cc -std=gnu11 -O2 -I"$lib" tools/perf/sim_bench.c "$lib"/*.c -o build/sim_bench
build/sim_bench --vectors | python3 tests/check_sim_reference.py
for i in 1 2 3 4 5; do build/sim_bench; done
size build/sim_bench
