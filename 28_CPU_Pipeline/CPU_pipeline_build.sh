#!/usr/bin/env bash
# CPU_pipeline_build.sh -- build the Tang Nano 20K bitstream for the 5-stage
# pipelined RV32I+M CPU (28_CPU_Pipeline/pipeline_top.sv).
#
# Does NOT program the board. After it succeeds:
#   openFPGALoader -b tangnano20k 28_CPU_Pipeline/build/pipeline.fs
#
# The program image is baked into the CPU's internal 4 KiB BRAM at synthesis
# time. Pick a different image with:
#   HEX=prog_full.hex ./CPU_pipeline_build.sh
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$HERE/build}"
HEX="${HEX:-$HERE/prog_full.hex}"
OUT="${OUT:-$BUILD_DIR/pipeline.fs}"

# OSS CAD Suite's environment script may reference unset variables.
set +u
source "$HOME/tools/oss-cad-suite/environment"
set -u

cd "$ROOT"

echo "[1/4] Tool check"
for t in yosys nextpnr-himbaechel gowin_pack; do
    command -v "$t" >/dev/null 2>&1 || { echo "ERROR: $t not found"; exit 1; }
done
echo "      ok: yosys, nextpnr-himbaechel, gowin_pack"

if [[ ! -f "$HEX" ]]; then
    echo "ERROR: program image not found: $HEX"
    exit 1
fi
mkdir -p "$BUILD_DIR"
cp "$HEX" "$BUILD_DIR/prog.hex"
echo "      program image: $HEX"

echo "[2/4] Synthesis (yosys + slang)"
# Explicit RTL allowlist (same shared blocks as the CPU-only top, with the
# pipeline core and its units in place of the multi-cycle FSM).
#
# Video/framebuffer/SDRAM blocks go through yosys read_verilog -sv because
# 24_HDMI/gowin_hdmi_pll.sv sets Gowin rPLL primitive parameters with
# defparam, which slang refuses (the primitive is only known to synth_gowin).
# All files are read with read_verilog -sv for one consistent elaboration.
VIDEO_FILES="$(printf '%s ' \
  './20_UART/uart_tx.sv' \
  './23_SDRAM/sdram_adapter.sv' \
  './23_SDRAM/sdram_service.sv' \
  '24_HDMI/gowin_hdmi_pll.sv' \
  '24_HDMI/video_timing.sv' \
  '24_HDMI/video_pattern.sv' \
  '24_HDMI/video_core.sv' \
  '24_HDMI/tmds_encoder.sv' \
  '24_HDMI/tmds_video_core.sv' \
  '24_HDMI/serializer.sv' \
  '24_HDMI/differential_output.sv' \
  '25_framebuffer/framebuffer_controller.sv' \
  '25_framebuffer/framebuffer_line_buffer.sv' \
  '25_framebuffer/framebuffer_scanout.sv' \
  '26_physical_pins/button_input.sv' \
)"
FILES="$(printf '%s ' \
  '28_CPU_Pipeline/cpu_pipeline.sv' \
  '28_CPU_Pipeline/pipeline_top.sv' \
  '28_CPU_Pipeline/Forwarding_unit.sv' \
  '28_CPU_Pipeline/Hazard_unit.sv' \
  '28_CPU_Pipeline/WB_unit.sv' \
  '28_CPU_Pipeline/Mem_stall.sv' \
  './01_Register_File/register_file.sv' \
  './06_memory/memory_subword.sv' \
  './02_alu/alu.sv' \
  './03_imm_gen/imm_gen.sv' \
  './04_decoder/decoder.sv' \
  './13_branch_control/branch_control.sv' \
  './21_CSR/machine_csrs.sv' \
  './22_M_Extension/m_extension.sv' \
  './22_M_Extension/m_division.sv' \
)"

yosys -p "read_verilog -sv ./23_SDRAM/gowin_rpll.v ./23_SDRAM/sdram.v $VIDEO_FILES $FILES; synth_gowin -family gw2a -nolutram -top pipeline_top -json $BUILD_DIR/pipeline.json" \
    > "$BUILD_DIR/synth.log" 2>&1 || { tail -40 "$BUILD_DIR/synth.log"; exit 1; }
echo "      ok: $BUILD_DIR/pipeline.json"

echo "[3/4] Place and route (nextpnr-himbaechel)"
nextpnr-himbaechel \
    --json "$BUILD_DIR/pipeline.json" \
    --write "$BUILD_DIR/pipeline_pnr.json" \
    --device GW2AR-LV18QN88C8/I7 \
    --vopt family=GW2A-18C \
    --vopt cst="$HERE/constraints/pipeline_top.cst" \
    > "$BUILD_DIR/pnr.log" 2>&1 || { tail -40 "$BUILD_DIR/pnr.log"; exit 1; }
echo "      ok: $BUILD_DIR/pipeline_pnr.json"

echo "[4/4] Pack bitstream (gowin_pack)"
gowin_pack -d GW2A-18C -o "$OUT" "$BUILD_DIR/pipeline_pnr.json"
test -s "$OUT"
echo "      ok: $OUT"

echo
echo "Bitstream built. Program the board with:"
echo "  openFPGALoader -b tangnano20k $OUT"
