#!/usr/bin/env bash
# Build + run the whole-pipeline functional test (tb_full + prog_full.hex).
# Kept as a convenience wrapper; all logic lives in 28_CPU_Pipeline/build.sh.
# Usage:  ./run_full_tb.sh              (default program)
#         HEX=/path/prog.hex ./run_full_tb.sh   (custom program)
set -euo pipefail
cd "$(dirname "$0")"
RUN=1 ./28_CPU_Pipeline/build.sh full
