## 5-Stage Pipelined CPU Upgrade

Replaced the previous multi-cycle CPU with a **5-stage pipelined architecture**:

`IF → ID → EX → MEM → WB`

Each stage handles a different part of instruction execution, allowing multiple instructions to be processed simultaneously.

### Key Improvements
- **Forwarding:** Passes results directly between pipeline stages to resolve data dependencies.
- **Hazard handling:** Detects dependencies that cannot be resolved immediately and stalls the pipeline when necessary.
- **Branch flushing:** Discards incorrectly fetched instructions after a taken branch or jump by invalidating their pipeline registers.
- **Multi-cycle support:** Handles division and SDRAM accesses through dedicated stall logic.
- **Valid bits:** Track whether each pipeline stage contains a real instruction, allowing bubbles and flushes without clearing all stored data.

- THIS WAS SO HARD, I AM A NOOB :(
  but it seems to work now?

### FPGA build (Tang Nano 20K)

Programs are now loaded into **SDRAM** (not the 4 KiB BRAM), using the same
memory map and loader flow as `27_CPU_GPU`:

`28_CPU_Pipeline/pipeline_top.sv` is the board top. The internal BRAM holds
only the one-instruction jump stub `boot_stub.hex` (`jal x0, 0x0008_0000`).
The CPU is held in reset until `program_loader` (project 27's UART loader) has
received an image at 0x0008_0000; the loader replies `K` and releases the CPU.

```
./28_CPU_Pipeline/CPU_pipeline_build.sh          # builds build/pipeline.fs, does not flash
openFPGALoader -b tangnano20k 28_CPU_Pipeline/build/pipeline.fs
python3 27_CPU_GPU/tools/send_program.py my_app.hex -p /dev/cu.usbserial-XXXX
```

The bitstream no longer depends on the application: any program linked at
`0x0008_0000` (any size, up to SDRAM capacity) can be sent over USB serial
without rebuilding. Assembly/linking for project 27's board targets the same
base address.

Memory-block constraints (same as project 27): SDRAM controller `sdram_ctrl`
(63 MHz) with the 4-client `sdram_arb_rr`; client `a` is the display scanout
(`fb_line` reading the bitmap framebuffer), client `b` is GPU draw traffic,
client `c` is the CPU's cache adapter, client `d` is the loader.
`cpu_mem_adapter` holds the
instruction word as well as the line cache, so the fast fetch port
(`fetch_addr` / `fetch_hit` / `fetch_rdata`) reads SDRAM through the cache.
On a fetch miss, the cache adapter does a line fill (`BUF_WORDS` = 4 words, set
`BUF_WORDS=1` for no read-ahead), and the pipeline's line-fill FSM stalls the
fetch into the FIFO while the line fills. Data loads/stores use the existing
`Mem_stall` FSM and the adapter's normal port.

All RTL is read with `yosys -m slang` (`read_slang --std 1800-2017`), same as
project 27's build: the tang-tiny-gpu display files (e.g. `tmds_encoder.sv`)
use SystemVerilog sized casts that yosys's built-in `read_verilog -sv` rejects.
Slang is stricter about declaration order, so the SDRAM handshake signals in
`cpu_pipeline.sv` are declared at the top of the fetch section.

### GPU integration (same GPU block as project 27)
`27_CPU_GPU/cpu_gpu_mmio.sv`, `third_party/tang-tiny-gpu/rtl/vdp/gpu.sv`
(reduced 2D configuration, `GPU3D = 0`) and `tri_span.sv` are used verbatim.
CPU addresses `0x0080_0000..0x0080_0FFF` are decoded as MMIO by
`cpu_mem_adapter` (its `mmio_*` port, the same window project 27 uses) and go
to `cpu_gpu_mmio`: `GPU_CMD` (+0x000, word, four byte lanes), `GPU_STATUS`
(+0x004), `GPU_REG_SEL` (+0x00C) / `GPU_REG_DATA` (+0x010), `SYS_STATUS`
(+0x008), `CMD_FLUSH` (+0x014), `UART_RX_DATA`/`UART_RX_STATUS`
(+0x100/+0x104). The FIFO command interface drives the GPU's
`ext_valid`/`ext_word`, the GPU answers on arbiter client `b`, and the GPU's
layer registers (`fb_base`, `bg_color`, `layer_ctrl`, `bitmap_key`, `mark`)
now configure `fb_line` directly, exactly as in `27_CPU_GPU/cpu_gpu_top.sv`.
The pipeline CPU's legacy display registers (`0x1000_0010` base,
`0x1000_0014` enable) are still writable but no longer drive the display:
the GPU owns it (use project 27's `software/gpu.h` register/command calls).
The second serial port (ARD) of `cpu_gpu_mmio` is not wired (pins are not in
constraints); the UART RX data path is shared between loader and CPU by
OR-ing their pop requests into `uart_rx_fifo`.
SWAP commands wait for `fb_line` to latch the new `fb_base` (`base_latched`),
same handshake as project 27.

### Verification
- Integrated pipeline smoke test passed (`tb_smoke.sv`).
- Full ISA/conformance test passed (`tb_full.sv`: 257 checks, RV32I+M incl.
  loads/stores of every width, branches, jumps, DIV/REM, FENCE).
- SDRAM stall controller unit test passed (`tb_mem_stall.sv`).
- End-to-end SDRAM fetch test passed (`tb_sdram_fetch.sv`): executes a
  position-independent program from SDRAM through the cache, including a
  store-then-load-use-then-branch sequence; `SDRAM[0..3] = 5050 100 5051 5051`
  after 1107 cycles with 11 cache line fills.
- Verilator lint completed with zero errors.
- Display chain test passed (`tb_display.sv`): drives `fb_line` directly with
  constants (fb_base, layer_ctrl): 160-word line reads on client `a` at
  `fb_base*256 + line*256`; 0xF800 framebuffer shows as red pixels
  (`layer_ctrl=01`) and as black with the bitmap disabled (`layer_ctrl=00`).
- GPU integration test passed (`tb_gpu_mmio.sv`): CPU-window writes reach
  `cpu_gpu_mmio`, GPU byte registers read back, a CLEAR command word pushed
  through `GPU_CMD` fills the 320x240 framebuffer at the draw base with
  0xF800, and `fb_line`/`vdp_video` scan it out at the GPU-set `fb_base`
  (red pixel at (200,120) on screen). 10 checks.
- Bitstream builds cleanly (`CPU_pipeline_build.sh`): 15668 LUT4 (75%),
  5764 DFF (37%), 21/46 BSRAM (45%); post-PnR post-route fmax `clk_sys`
  63.03 MHz (target 63 MHz, marginal) and `clk_pix` 98.88 MHz (target 25.2).

Run all six testbenches with `cd 28_CPU_Pipeline && RUN=1 ./build.sh`
(or one: `RUN=1 ./build.sh gpu_mmio`).

### Fetch-path notes (SDRAM-backed)
- `fetch_pause = mem_stall_busy`: a MEM-stage SDRAM access owns the cache
  adapter's normal port, which invalidates the fetch probe, so the fetch
  pointer is held while a MEM stall is active.
- `probe_lost_at_pause`: if the MEM stall begins in the same cycle a fetch
  probe was issued, that probe is dropped. The fetch pointer is rewound to that
  address (`pc_out <= fetch_addr_prev`, only while `pc_out == fap + 4`) so it
  is re-probed after the stall.
- `memwb` is held (not flushed) while `mem_stall_busy || if_fill_busy`, so the
  WB instruction stays available for EX forwarding through long freezes. Its
  load data is sampled on the first freeze cycle (`freeze_q`), since the live
  MEM read data is only valid in the WB cycle itself.
- Line-fill FSM: `IF_REQ → IF_WAIT → IF_DRAIN`, where `IF_DRAIN` waits for the
  re-probe of `if_fill_addr` to hit before resuming normal fetch.

The new architecture is functionally verified for the tested cases. FPGA timing
closure remains outstanding.

### NOTE
- this pipeline integration follows a fairly basic approach
- the codes for each modules in 28_CPU_Pipeline were written by me, however the testbenches were generated by LLM
- LLM was also used in some cases to debug, especially in the stall causing instructions to dissapear becasue of inflight instructions were not stored. The LLM proposed and successfully fixed this by utilizing an extra register called 'skid', which allowed inflight instructions too be stored when backpressure arrizes due to stall (fq_full = 1), and is fed back in first once stall is resumed.