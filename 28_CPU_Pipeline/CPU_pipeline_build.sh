#!/usr/bin/env bash
# CPU_pipeline_build.sh -- build the Tang Nano 20K bitstream for the 5-stage
# pipelined RV32I+M CPU with SDRAM-loaded programs
# (28_CPU_Pipeline/pipeline_top.sv).
#
# Does NOT program the board. After it succeeds:
#   openFPGALoader -b tangnano20k 28_CPU_Pipeline/build/pipeline.fs
#   python3 27_CPU_GPU/tools/send_program.py app.hex -p /dev/cu.usbserial-XXXX
#
# The bitstream is the same for every program: the 4 KiB BRAM holds only the
# jump stub into SDRAM (28_CPU_Pipeline/boot_stub.hex). Applications are sent
# over USB serial by send_program.py and loaded into SDRAM at 0x0008_0000.
# Override the stub with:  STUB_HEX=path/to/stub.hex ./CPU_pipeline_build.sh
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-$HERE/build}"
STUB_HEX="${STUB_HEX:-$HERE/boot_stub.hex}"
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

if [[ ! -f "$STUB_HEX" ]]; then
    echo "ERROR: boot stub image not found: $STUB_HEX"
    exit 1
fi
mkdir -p "$BUILD_DIR"
cp "$STUB_HEX" "$BUILD_DIR/stub.hex"
# pipeline_top's default INIT_FILE is 28_CPU_Pipeline/boot_stub.hex; that file
# is used directly when STUB_HEX is the default. For an override, rewrite the
# copied stub in place so the yosys default keeps pointing at a valid path.
if [[ "$STUB_HEX" != "$HERE/boot_stub.hex" ]]; then
    cp "$STUB_HEX" "$HERE/boot_stub.hex"
fi
echo "      boot stub: $STUB_HEX"

echo "[2/4] Synthesis (yosys)"
# Explicit RTL allowlist (CPU, memory path and the shared display chain).
FILES="$(printf '%s ' \
  '28_CPU_Pipeline/cpu_pipeline.sv' \
  '28_CPU_Pipeline/pipeline_top.sv' \
  '28_CPU_Pipeline/Forwarding_unit.sv' \
  '28_CPU_Pipeline/Hazard_unit.sv' \
  '28_CPU_Pipeline/WB_unit.sv' \
  '28_CPU_Pipeline/Mem_stall.sv' \
  '28_CPU_Pipeline/cpu_mem_adapter.sv' \
  './01_Register_File/register_file.sv' \
  './06_memory/memory_subword.sv' \
  './02_alu/alu.sv' \
  './03_imm_gen/imm_gen.sv' \
  './04_decoder/decoder.sv' \
  './13_branch_control/branch_control.sv' \
  './21_CSR/machine_csrs.sv' \
  './22_M_Extension/m_extension.sv' \
  './22_M_Extension/m_division.sv' \
  './23_SDRAM/sdram_adapter.sv' \
  './20_UART/uart_tx.sv' \
  './26_physical_pins/button_input.sv' \
  './27_CPU_GPU/cpu_gpu_clocks.sv' \
  './27_CPU_GPU/sdram_arb_rr.sv' \
  './27_CPU_GPU/cpu_gpu_mmio.sv' \
  './27_CPU_GPU/uart_rx.sv' \
  './27_CPU_GPU/uart_rx_fifo.sv' \
  './27_CPU_GPU/program_loader.sv' \
  './third_party/tang-tiny-gpu/rtl/vdp/gpu.sv' \
  './third_party/tang-tiny-gpu/rtl/vdp/tri_span.sv' \
  './third_party/tang-tiny-gpu/rtl/vdp/sdram_ctrl.sv' \
  './third_party/tang-tiny-gpu/rtl/gpu3d/fb_line.sv' \
  './third_party/tang-tiny-gpu/rtl/vdp/video_timing.sv' \
  './third_party/tang-tiny-gpu/rtl/vdp/vdp_core.sv' \
  './third_party/tang-tiny-gpu/rtl/vdp/vdp_video.sv' \
  './third_party/tang-tiny-gpu/rtl/vdp/tmds_encoder.sv' \
  './third_party/tang-tiny-gpu/rtl/gowin/dvi_tx.sv' \
  './third_party/tang-tiny-gpu/rtl/gowin/blackbox/gowin_prims.sv' \
)"

yosys -m slang -p "read_slang --std 1800-2017 --top pipeline_top $FILES; synth_gowin -family gw2a -nolutram -top pipeline_top -json $BUILD_DIR/pipeline.json" \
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
echo "Then send an application:"
echo "  python3 27_CPU_GPU/tools/send_program.py app.hex -p /dev/cu.usbserial-XXXX"
