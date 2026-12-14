#!/usr/bin/env bash
# Build the synthetic raycast workload and run it on the full CPU+GPU+display
# system under tb_bottleneck.sv, then print the bottleneck report.
#
#   ./run_bottleneck_sim.sh                    # defaults: BUF_WORDS=4, LAT=6
#   BUF_WORDS=1 ./run_bottleneck_sim.sh        # no cache: word-at-a-time CPU
#   FAST_FETCH=0 ./run_bottleneck_sim.sh       # no instruction cache
#   SDRAM_LAT=20 FRAMES=6 MAX_CYCLES=80000000 ./run_bottleneck_sim.sh
#   FLUSH_AT=1500000 ./run_bottleneck_sim.sh   # pulse a cache flush mid-run
#
# Everything generated (hex, Verilator tree, log) goes to ${OUT}, default
# $TMPDIR/bottleneck_sim, so the repository is not modified by a run.
set -euo pipefail

SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$SIM/../.." && pwd)"
OUT="${OUT:-${TMPDIR:-/tmp}/bottleneck_sim}"
BUF_WORDS="${BUF_WORDS:-4}"
FAST_FETCH="${FAST_FETCH:-1}"
SDRAM_LAT="${SDRAM_LAT:-6}"
MAX_CYCLES="${MAX_CYCLES:-30000000}"
FLUSH_AT="${FLUSH_AT:--1}"
FRAMES="${FRAMES:-3}"
CACHE_LINES="${CACHE_LINES:-1024}"
BOOT_HEX="$ROOT/27_CPU_GPU/software/boot_stub.hex"

set +u
if [[ -f "$HOME/tools/oss-cad-suite/environment" ]]; then
    source "$HOME/tools/oss-cad-suite/environment"
fi
set -u

for tool in riscv64-elf-gcc riscv64-elf-as riscv64-elf-objcopy \
            riscv64-elf-nm python3 verilator; do
    command -v "$tool" >/dev/null 2>&1 || { echo "ERROR: missing $tool" >&2; exit 1; }
done

mkdir -p "$OUT"
HEX="$OUT/bottleneck.hex"

echo "=== 1/3: build the raycast workload (FRAMES=$FRAMES) ==="
OUT="$OUT/build" HEX="$HEX" FRAMES="$FRAMES" "$SIM/bottleneck/build.sh"
TEXT_WORDS="$(wc -l < "$HEX" | tr -d ' ')"
echo "    TEXT_WORDS=$TEXT_WORDS"

echo "=== 2/3: elaborate with Verilator ==="
echo "    BUF_WORDS=$BUF_WORDS FAST_FETCH=$FAST_FETCH SDRAM_LAT=$SDRAM_LAT" \
     "MAX_CYCLES=$MAX_CYCLES FLUSH_AT=$FLUSH_AT CACHE_LINES=$CACHE_LINES"
verilator --binary --timing -sv -Wno-fatal -Wno-PINMISSING -Wno-WIDTH -Wno-UNUSED \
    --top-module tb_bottleneck \
    -GBUF_WORDS="$BUF_WORDS" -GFAST_FETCH="$FAST_FETCH" \
    -GSDRAM_LAT="$SDRAM_LAT" -GMAX_CYCLES="$MAX_CYCLES" \
    -GFLUSH_AT="$FLUSH_AT" -GCACHE_LINES="$CACHE_LINES" \
    -GBOOT_HEX="\"$BOOT_HEX\"" -GTEXT_HEX="\"$HEX\"" -GTEXT_WORDS="$TEXT_WORDS" \
    --Mdir "$OUT/obj" -o sim \
    "$ROOT/19_CPU/CPU.sv" \
    "$ROOT/01_Register_File/register_file.sv" \
    "$ROOT/06_memory/memory_subword.sv" \
    "$ROOT/12_muxes_32/mux4_32.sv" \
    "$ROOT/12_muxes_32/mux2_32.sv" \
    "$ROOT/02_alu/alu.sv" \
    "$ROOT/09_ALU_out_reg/alu_out_reg.sv" \
    "$ROOT/16_memory_address_mux/memory_address_mux.sv" \
    "$ROOT/15_next_pc_mux/next_pc_mux.sv" \
    "$ROOT/03_imm_gen/imm_gen.sv" \
    "$ROOT/08_MDR/mdr.sv" \
    "$ROOT/17_memory_writeback_mux/memory_writeback_mux.sv" \
    "$ROOT/14_alu_input_muxes/alu_input_muxes.sv" \
    "$ROOT/05_PC/pc.sv" \
    "$ROOT/04_decoder/decoder.sv" \
    "$ROOT/11_op_AB_reg/op_AB_reg.sv" \
    "$ROOT/07_instruction_register/instruction_reg.sv" \
    "$ROOT/18_control_fsm/control_fsm.sv" \
    "$ROOT/10_MAR/mar.sv" \
    "$ROOT/13_branch_control/branch_control.sv" \
    "$ROOT/21_CSR/machine_csrs.sv" \
    "$ROOT/22_M_Extension/m_extension.sv" \
    "$ROOT/22_M_Extension/m_division.sv" \
    "$ROOT/23_SDRAM/sdram_adapter.sv" \
    "$ROOT/third_party/tang-tiny-gpu/rtl/vdp/gpu.sv" \
    "$ROOT/third_party/tang-tiny-gpu/rtl/vdp/tri_span.sv" \
    "$ROOT/third_party/tang-tiny-gpu/rtl/vdp/vdp_core.sv" \
    "$ROOT/third_party/tang-tiny-gpu/rtl/vdp/vdp_video.sv" \
    "$ROOT/third_party/tang-tiny-gpu/rtl/vdp/video_timing.sv" \
    "$ROOT/third_party/tang-tiny-gpu/rtl/vdp/tmds_encoder.sv" \
    "$ROOT/third_party/tang-tiny-gpu/rtl/gpu3d/fb_line.sv" \
    "$ROOT/27_CPU_GPU/sdram_arb_rr.sv" \
    "$ROOT/27_CPU_GPU/cpu_mem_adapter.sv" \
    "$ROOT/27_CPU_GPU/cpu_gpu_mmio.sv" \
    "$ROOT/27_CPU_GPU/uart_rx_fifo.sv" \
    "$ROOT/27_CPU_GPU/uart_rx.sv" \
    "$ROOT/27_CPU_GPU/sim/sdram_contract_model.sv" \
    "$SIM/tb_bottleneck.sv" > "$OUT/verilator.log" 2>&1 || {
        echo "ERROR: Verilator failed, see $OUT/verilator.log" >&2
        tail -40 "$OUT/verilator.log" >&2
        exit 1; }

echo "=== 3/3: run ==="
"$OUT/obj/sim" 2>&1 | tee "$OUT/run.log"

if grep -q "RESULT: PASS" "$OUT/run.log"; then
    echo ""
    echo "PASS  (log: $OUT/run.log)"
else
    echo ""
    echo "FAIL  (log: $OUT/run.log)" >&2
    exit 1
fi
