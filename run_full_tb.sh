#!/usr/bin/env bash
# Build + run the whole-pipeline functional test (tb_full + prog_full.hex).
# Usage:  ./run_full_tb.sh
set -e
cd "$(dirname "$0")"

SRC=(
  28_CPU_Pipeline/cpu_pipeline.sv
  28_CPU_Pipeline/Mem_stall.sv
  28_CPU_Pipeline/Forwarding_unit.sv
  28_CPU_Pipeline/Hazard_unit.sv
  28_CPU_Pipeline/WB_unit.sv
  01_Register_File/register_file.sv
  02_alu/alu.sv
  03_imm_gen/imm_gen.sv
  04_decoder/decoder.sv
  06_memory/memory_subword.sv
  13_branch_control/branch_control.sv
  21_CSR/machine_csrs.sv
  22_M_Extension/m_extension.sv
  22_M_Extension/m_division.sv
  23_SDRAM/sdram_adapter.sv
)

verilator --binary -Wno-fatal -Wno-lint -Wno-TIMESCALEMOD \
  -I28_CPU_Pipeline --top-module tb \
  28_CPU_Pipeline/tb_full.sv "${SRC[@]}" \
  --Mdir build_full -o sim >/dev/null

./build_full/sim
