#!/usr/bin/env bash
# Build (and optionally run) the 28_CPU_Pipeline testbenches with Verilator.
#
#   ./build.sh                       # build all six TBs
#   ./build.sh full                  # build only tb_full   (whole-pipeline test)
#   ./build.sh smoke                 # build only tb_smoke
#   ./build.sh mem_stall             # build only tb_mem_stall
#   ./build.sh sdram_fetch           # build only tb_sdram_fetch (SDRAM program)
#   ./build.sh display               # build only tb_display (HDMI scanout chain)
#   ./build.sh gpu_mmio              # build only tb_gpu_mmio (GPU registers + display)
#   RUN=1 ./build.sh                 # build, then run each
#
#   HEX=/path/to/prog.hex RUN=1 ./build.sh full      # run a custom program on tb_full
#   SMOKE_HEX=/path/to/p.hex RUN=1 ./build.sh smoke   # custom program on tb_smoke
#
# Difference from 27_CPU_GPU/sim/bottleneck/build.sh: THAT script compiles a C
# workload into a $readmemh image. The 28 programs are already-assembled .hex
# images, so here "build" means Verilate the RTL; use HEX= to swap in a new image.
#
# Artifacts: ./build/<target>/sim. TBs load their .hex by a relative path, so
# runs are executed with 28_CPU_Pipeline as the cwd (or a baked absolute HEX).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"   # 28_CPU_Pipeline
ROOT="$(cd "$HERE/.." && pwd)"                          # repo root

command -v verilator >/dev/null 2>&1 || { echo "ERROR: verilator not found on PATH" >&2; exit 1; }

RUN="${RUN:-0}"

# Shared RTL for the pipelined CPU (Mem_stall is also used standalone by tb_mem_stall).
SRC=(
    "$HERE/cpu_pipeline.sv"
    "$HERE/Mem_stall.sv"
    "$HERE/Forwarding_unit.sv"
    "$HERE/Hazard_unit.sv"
    "$HERE/WB_unit.sv"
    "$ROOT/01_Register_File/register_file.sv"
    "$ROOT/02_alu/alu.sv"
    "$ROOT/03_imm_gen/imm_gen.sv"
    "$ROOT/04_decoder/decoder.sv"
    "$ROOT/06_memory/memory_subword.sv"
    "$ROOT/13_branch_control/branch_control.sv"
    "$ROOT/21_CSR/machine_csrs.sv"
    "$ROOT/22_M_Extension/m_extension.sv"
    "$ROOT/22_M_Extension/m_division.sv"
    "$ROOT/23_SDRAM/sdram_adapter.sv"
)

VLFLAGS=(--binary -Wno-fatal -Wno-lint -Wno-TIMESCALEMOD -Wno-MULTIDRIVEN -I"$HERE")

# Turn a hex path into an absolute, build-time `INIT_FILE_PATH define.
hex_define() {
    local abs
    abs="$(cd "$(dirname "$1")" && pwd)/$(basename "$1")"
    printf '%s' "-DINIT_FILE_PATH=\"$abs\""
}

build() {
    local name="$1" top="$2"; shift 2
    local mdir="$HERE/build/$name"
    mkdir -p "$mdir"
    echo "=== building $name ($top) -> build/$name/sim ==="
    verilator "${VLFLAGS[@]}" --top-module "$top" "$@" "${SRC[@]}" \
        --Mdir "$mdir" -o sim >/dev/null
}

run() {
    local name="$1"
    echo "--- running $name ---"
    ( cd "$HERE" && "$HERE/build/$name/sim" )
}

targets=("$@")
[[ ${#targets[@]} -eq 0 ]] && targets=(full smoke mem_stall sdram_fetch display gpu_mmio)

# Extra RTL for the SDRAM-fetch test: the cache adapter and the behavioural
# SDRAM model from project 27's sim directory.
SDRAM_SRC=("$HERE/cpu_mem_adapter.sv" "$ROOT/27_CPU_GPU/sim/sdram_contract_model.sv")

# Extra RTL for the display test: the shared fb_line / vdp_video chain.
DISPLAY_SRC=(
    "$ROOT/third_party/tang-tiny-gpu/rtl/gpu3d/fb_line.sv"
    "$ROOT/third_party/tang-tiny-gpu/rtl/vdp/video_timing.sv"
    "$ROOT/third_party/tang-tiny-gpu/rtl/vdp/vdp_core.sv"
    "$ROOT/third_party/tang-tiny-gpu/rtl/vdp/vdp_video.sv"
)

for t in "${targets[@]}"; do
    case "$t" in
        full)
            extra=()
            [[ -n "${HEX:-}" ]] && extra=("$(hex_define "$HEX")")
            build full tb "$HERE/tb_full.sv" ${extra[@]+"${extra[@]}"} ;;
        smoke)
            extra=()
            [[ -n "${SMOKE_HEX:-}" ]] && extra=("$(hex_define "$SMOKE_HEX")")
            build smoke tb "$HERE/tb_smoke.sv" ${extra[@]+"${extra[@]}"} ;;
        mem_stall)
            build mem_stall tb_mem_stall "$HERE/tb_mem_stall.sv" ;;
        sdram_fetch)
            build sdram_fetch tb_sdram_fetch "$HERE/tb_sdram_fetch.sv" "${SDRAM_SRC[@]}" ;;
        display)
            build display tb_display "$HERE/tb_display.sv" "${DISPLAY_SRC[@]}" ;;
        gpu_mmio)
            build gpu_mmio tb_gpu_mmio "$HERE/tb_gpu_mmio.sv" \
                "$ROOT/27_CPU_GPU/cpu_gpu_mmio.sv" \
                "$ROOT/third_party/tang-tiny-gpu/rtl/vdp/gpu.sv" \
                "$ROOT/third_party/tang-tiny-gpu/rtl/vdp/tri_span.sv" \
                "${DISPLAY_SRC[@]}" ;;
        *)
            echo "ERROR: unknown target '$t' (choose: full | smoke | mem_stall | sdram_fetch | display | gpu_mmio)" >&2; exit 1 ;;
    esac
    [[ "$RUN" == "1" ]] && run "$t"
done

echo "done. artifacts in $HERE/build/"
