#!/usr/bin/env bash
# Build and run sim/tb_uart_rx_fifo.sv: the buffered UART receiver.
# Nothing is written inside the repository (build tree goes to ${OUT}).
# Requires Verilator >= 5.020, a C++ compiler and make.
set -euo pipefail

SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$SIM/../.." && pwd)"
OUT="${OUT:-${TMPDIR:-/tmp}/uart_fifo_sim}"

set +u
if [[ -f "$HOME/tools/oss-cad-suite/environment" ]]; then
    source "$HOME/tools/oss-cad-suite/environment"
fi
set -u

command -v verilator >/dev/null 2>&1 || { echo "ERROR: missing verilator" >&2; exit 1; }
mkdir -p "$OUT"

echo "=== 1/2: elaborate with Verilator ==="
verilator --binary --timing -sv -Wno-fatal -Wno-WIDTH \
    --top-module tb --Mdir "$OUT/obj" -o sim -j 0 \
    "$ROOT/27_CPU_GPU/uart_rx.sv" "$ROOT/27_CPU_GPU/uart_rx_fifo.sv" \
    "$SIM/tb_uart_rx_fifo.sv" > "$OUT/verilator.log" 2>&1 || {
        echo "ERROR: Verilator failed, see $OUT/verilator.log" >&2
        grep -E "%Error" "$OUT/verilator.log" | head -20 >&2
        exit 1; }

echo "=== 2/2: run ==="
"$OUT/obj/sim" | tee "$OUT/run.log" | grep -v -E "^pass " || true
grep -q "ALL TESTS PASSED" "$OUT/run.log"
