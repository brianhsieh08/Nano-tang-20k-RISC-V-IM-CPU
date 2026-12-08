#!/usr/bin/env bash
# Build and run sim/tb_cpu_cache.sv (cpu_mem_adapter's cache against an SDRAM model).
# The Verilator build tree goes to ${OUT} (default under $TMPDIR).
set -euo pipefail

SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${OUT:-${TMPDIR:-/tmp}/cpu_cache_sim}"

set +u
if [[ -f "$HOME/tools/oss-cad-suite/environment" ]]; then
    source "$HOME/tools/oss-cad-suite/environment"
fi
set -u
command -v verilator >/dev/null 2>&1 || { echo "ERROR: missing verilator" >&2; exit 1; }

mkdir -p "$OUT"
verilator --binary --timing -sv -Wno-fatal -Wno-WIDTH -Wno-UNUSEDSIGNAL \
    --top-module tb_cpu_cache -Mdir "$OUT/obj" \
    "$SIM/../cpu_mem_adapter.sv" "$SIM/tb_cpu_cache.sv" > "$OUT/build.log" 2>&1 \
    || { tail -30 "$OUT/build.log"; exit 1; }
"$OUT/obj/Vtb_cpu_cache" | tee "$OUT/run.log"
grep -q "^PASS" "$OUT/run.log"
