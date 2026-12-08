#!/usr/bin/env bash
# Build and run sim/tb_gpu_tri.sv: the filled-triangle command (TRI, 0x20) of
# the GPU command engine, checked pixel by pixel.
#
# Nothing is written inside the repository: the Verilator build tree goes to
# ${OUT}, which defaults to a directory under $TMPDIR.
#
#   ./run_tri_sim.sh
#
# Requires Verilator >= 5.020 (--binary, --timing), a C++ compiler and make.
# OSS CAD Suite provides Verilator. No RISC-V toolchain is needed: the
# testbench drives the GPU's command-word entry directly.
set -euo pipefail

SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$SIM/../.." && pwd)"
OUT="${OUT:-${TMPDIR:-/tmp}/gpu_tri_sim}"

set +u
if [[ -f "$HOME/tools/oss-cad-suite/environment" ]]; then
    source "$HOME/tools/oss-cad-suite/environment"
fi
set -u

command -v verilator >/dev/null 2>&1 || { echo "ERROR: missing verilator" >&2; exit 1; }

GPU_DIR="$ROOT/third_party/tang-tiny-gpu/rtl/vdp"
RTL=("$GPU_DIR/gpu.sv")
[[ -f "$GPU_DIR/tri_span.sv" ]] && RTL+=("$GPU_DIR/tri_span.sv")

mkdir -p "$OUT"

echo "=== 1/2: elaborate with Verilator ==="
verilator --binary --timing -sv -Wno-fatal -Wno-PINMISSING -Wno-WIDTH \
    --top-module tb --Mdir "$OUT/obj" -o sim -j 0 \
    "${RTL[@]}" "$SIM/tb_gpu_tri.sv" > "$OUT/verilator.log" 2>&1 || {
        echo "ERROR: Verilator failed, see $OUT/verilator.log" >&2
        grep -E "%Error" "$OUT/verilator.log" | head -20 >&2
        exit 1; }

echo "=== 2/2: run ==="
"$OUT/obj/sim" | tee "$OUT/run.log" | grep -v -E "^pass " || true
grep -q "ALL TESTS PASSED" "$OUT/run.log"
