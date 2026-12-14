# Bottleneck benchmark: CPU + GPU + cache + arbiter + SDRAM

A synthetic Wolf3D hot-path workload run on the full 27_CPU_GPU system, with
counters for every place the CPU can lose a cycle. It answers "why is the
frame not faster" rather than "is the picture correct" -- use `tb_wolf3d.sv`
for pixels.

```
sim/tb_bottleneck.sv          full-system testbench + report
sim/sdram_contract_model.sv   SDRAM chip stand-in (copy of the model in
                              tb_cpu_gpu_path.sv, so this TB elaborates alone)
sim/run_bottleneck_sim.sh     build + Verilator + run, one command
sim/bottleneck/build.sh       C -> $(readmemh) hex
sim/bottleneck/raycast_test.c synthetic workload
sim/bottleneck/raycast_test.hex  prebuilt image (regenerate with build.sh)
```

## Run

```
cd 27_CPU_GPU/sim
./run_bottleneck_sim.sh                         # 3 frames, BUF_WORDS=4, LAT=6
BUF_WORDS=1 ./run_bottleneck_sim.sh             # no cache
FAST_FETCH=0 ./run_bottleneck_sim.sh            # fetch through the data path
SDRAM_LAT=20 ./run_bottleneck_sim.sh            # slower memory
FLUSH_AT=1200000 ./run_bottleneck_sim.sh        # pulse cache flush mid-run
FRAMES=8 CACHE_LINES=64 ./run_bottleneck_sim.sh # smaller direct-mapped cache
```

Everything generated goes to `$OUT` (default `$TMPDIR/bottleneck_sim`):
`bottleneck.hex`, `obj/` (Verilator), `run.log`. The script exits non-zero
unless the log contains `RESULT: PASS`.

To build only the image:

```
cd 27_CPU_GPU/sim/bottleneck && ./build.sh   # writes ./raycast_test.hex
```

`build.sh` needs `riscv64-elf-*` + `python3`; it links with
`software/wolf3d/link.ld` at `0x0008_0000`, `.rodata`/`.data` inside `.text`,
`.bss` in NOLOAD cleared by `software/wolf3d/start.S`. It also refuses an
image with undefined symbols (no libgcc is linked) and prints the number of
`mul/div/rem` instructions it emitted.

Verilator comes from `$HOME/tools/oss-cad-suite/environment` if present.

## Workload (`raycast_test.c`)

Per frame, on the 16x16 `rc_wolf_world` map:

- `rc_cast()`: 160 DDA rays, Q16.16 stepping, `rc_mul_fix`/`rc_recip`,
  texture coordinate derivation, side/distance decisions.
- 4 vertically stacked, distance-shaded `fill_rect` bands per wall column,
  texture sampled from an 8x64 tile array (four bands keep the GPU pixel
  count realistic while the ALU cost stays dominated by the DDA).
- two sprites: `rc_recip` + `rc_mul_fix` scale from Manhattan distance,
  16 columns x 4 bands each.
- `rc_move()` map traversal plus a 37-unit camera turn.
- a runtime integer division and remainder of the frame's pixel sum, so
  `DIV`/`DIV_WAIT` always have work (`%(f&3)` keeps the divisor unknown to
  the compiler).
- `gpu_clear`, a floor rect, `gpu_swap`.

It ends by writing a 12-word result block at `0x000F_F000` and then
`DONE_MAGIC`; the TB polls that word, stops the clock and prints the report.
Values the TB cross-checks against its own counters: frames, rays, columns,
wall rects, checksum, div/rem, pixel sum, sprite rects.

## Report sections

| section | meaning |
|---|---|
| WORKLOAD | run length, frames, checksum agreement, cycles/frame |
| CPU | DECODE-counted instructions, IPC/CPI over the whole run, total stall cycles |
| PIPELINE STATE CYCLES | one FSM state per cycle, so the column sums to the run length: EXECUTE vs MEMORY vs WRITEBACK, and every wait state |
| INSTRUCTION MIX | decoded class counts (ALU reg/imm, load, store, branch, jump, MUL, DIV, CSR, LUI, AUIPC, other, illegal) |
| INSTRUCTION FETCH PORT | fetch-buffer lookups, hit rate, 1 wait/lookup |
| DATA CACHE | read/write lookups, hits, misses, line fills, flush events, words/fill |
| SDRAM / BANDWIDTH | bursts, read/write words, busy vs idle, latency-only wait (M_WAIT), words/cycle |
| ARBITER | per-client bursts and grant cycles, CPU request/grant/starvation, longest CPU wait |
| GPU | MMIO bytes, command heads by opcode, FIFO-full backpressure, error pulses, display underflows |
| CSVs | one line of the same numbers for regression scripts |

Counter hygiene: the pipeline histogram counts `EXECUTE` on `S_EXECUTE`
cycles and attributes each wait to its state, so no cycle is double counted;
the arbiter's grant cycles and the SDRAM busy cycles agree by construction
(same source); cache "read lookups" include instruction fetches when
`FAST_FETCH=0`, because in that mode the CPU fetches through the memory
path.

## Measured (this machine, 3 frames)

| config | cycles | IPC | dominant stall | notes |
|---|---|---|---|---|
| BUF_WORDS=4, FAST_FETCH=1, LAT=6 | 2,601,581 | 0.0837 | SDRAM_WAIT 52.0% | GPU holds 51.5% of arbiter grants, CPU blocked 36.8% of requests, GPU FIFO full 55.7% of the run |
| BUF_WORDS=1 (no cache) | 5,451,908 | 0.0399 | FETCH_WAIT 72.4% | 2.1x slower, FIFO never fills: the CPU is too slow to feed the GPU |
| FAST_FETCH=0 | 2,607,241 | 0.0835 | FETCH_WAIT 42.0% | almost the same wall time, work just moves from SDRAM_WAIT to FETCH_WAIT: the system is GPU/memory bound |
| SDRAM_LAT=20 | 5,217,820 | 0.0417 | SDRAM_WAIT 76.0% | 2x slower, latency wait 50.9% |
| FLUSH_AT=1200000 | 2,602,099 | 0.0837 | SDRAM_WAIT 52.0% | 1 flush, checksum identical (write-through cache) |
| CACHE_LINES=64 | 2,620,457 | 0.0834 | SDRAM_WAIT 37.0% | read hit 45.2%, 17,812 fills (71,248 words): more traffic, same wall time |

Baseline cache rates: fetch 99.90% hit, data read 98.00%, data write 67.52%
(write-through, no write allocate), 409 fills of 4 words.

## Notes and limits

- Video runs at the 640x480 default `MODE` of `vdp_video`, exactly as in
  `tb_wolf3d.sv`, while the framebuffer is composed as 320x240. The display
  path therefore reads more lines than a real 320x240 panel would; that is
  the reference integration, not a benchmark knob.
- `S_SWAP_WAIT` needs a live display: the GPU swap completes at a frame
  boundary, so if the video clock/reset is held the CPU blocks forever in
  the second frame (this is why the TB releases `rst_pix` explicitly).
- `CSR` is instrumented but this workload executes none (0). Add a `csrr`
  to `raycast_test.c` if you want nonzero CSR counts.
- `FETCH_SLOW_WAIT` is the rare fetch-buffer refill handshake (6,496 cycles
  in the baseline, 0 with `FAST_FETCH=0` or `BUF_WORDS=1`), not a deadlock.
- The `GPU error pulses` counter reads `GPU_REG_STATUS`; a non-zero value
  means the GPU rejected a command (e.g. triangle with `GPU3D=0`), not a
  harness bug.
