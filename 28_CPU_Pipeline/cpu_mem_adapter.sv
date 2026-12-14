// ============================================================================
//  cpu_mem_adapter -- CPU SDRAM client port  ->  sdram_arb_rr client "c"
//                     plus the split between SDRAM and the register window
// ----------------------------------------------------------------------------
//  WHAT THE CPU ACTUALLY EXPORTS
//  19_CPU/CPU.sv (with SDRAM_WORD_WRITES = 1) exports one memory port for
//  everything that is not the 4 KiB BRAM and not the legacy 0x1000_00xx MMIO
//  block:
//
//     sdram_mem_req   request, held until sdram_mem_ready
//     sdram_mem_ready acceptance (this module's req_ready)
//     sdram_mem_we    1 = store, 0 = load or instruction fetch
//     sdram_mem_addr  23-bit BYTE OFFSET from 19_CPU/CPU.sv's SDRAM_BASE
//                     (32'h0000_1000), i.e. offset = cpu_address - 0x1000
//     sdram_mem_wdata32  the whole store, already moved into its byte lanes
//     sdram_mem_wmask    which of the word's four byte lanes the store covers
//                        (SB = one lane, SH = two, SW = all four)
//     sdram_mem_done  one-cycle completion pulse
//     sdram_mem_rdata 32-bit aligned word of the containing address
//                     (the CPU's internal adapter extracts byte/halfword)
//
//  A store is ONE SDRAM transaction whatever its size: the data and the lane
//  mask go straight to the controller's write mask (no read-modify-write).
//  (The CPU used to hand a store over one byte per transaction, which made a
//  32-bit store four SDRAM writes and about 41 cycles; it is about 16 now.)
//
//  WHAT THIS MODULE DOES
//   1. Address split: offsets inside MMIO_WINDOW go to the GPU/peripheral
//      register block (cpu_gpu_mmio.sv) and never touch SDRAM.
//   2. Loads inside [RAM_LO, RAM_HI] go through a direct-mapped cache of
//      CACHE_LINES lines of BUF_WORDS words (default 1024 x 4 words = 16 KiB,
//      held in block RAM). A miss fills the whole line with one SDRAM burst.
//      Instruction fetch and data loads share the cache, but unlike the old
//      single read-ahead line they no longer evict each other on every
//      access, and a loop longer than one line stays cached.
//   3. Stores write through to SDRAM. A store to a cached line also updates
//      the same byte lanes in the cache (no invalidate, no write-allocate).
//   3b. The register window still takes one byte per write (it puts a GPU
//      command word together from four of them), so a store into the window
//      is handed over one byte lane at a time. See S_MMIO / S_MMIO_NEXT.
//   4. The framebuffer region (below RAM_LO) is deliberately NOT cached, so
//      the CPU always sees what the GPU has just drawn there.
//   5. The cache is emptied on rst and while `flush` is high (the top ties it
//      to the CPU reset, which is held while the program loader writes a new
//      image into SDRAM).
//
//  COHERENCE LIMIT: only the CPU's own stores update the cache. If another
//  SDRAM client (the GPU's UPLOAD command, the loader while the CPU runs)
//  writes into [RAM_LO, RAM_HI] at an address the CPU has already read, the
//  CPU keeps seeing the old value until that line is replaced. No program in
//  this repository reads back GPU-written RAM; keep it that way, or put such
//  buffers below RAM_LO.
//
//  HAND SHAKE CONTRACT (both sides measured against the RTL, not assumed)
//   CPU side : accepted while req_ready is high; done is registered and
//              asserted at least one full cycle after acceptance, which is
//              what 18_control_fsm/control_fsm.sv requires (FETCH ->
//              FETCH_WAIT -> done, MEMORY -> MEMORY_WAIT -> done,
//              MEMORY -> SDRAM_WAIT -> done).
//   SDRAM side: req/we/addr/wdata/wmask/len held until ack, exactly the
//              sdram_ctrl contract documented in
//              third_party/tang-tiny-gpu/rtl/vdp/sdram_ctrl.sv.
//
//  TIMING: a cache hit takes 2 cycles (accept, then the block-RAM read and
//  the tag compare), the same as the old read-ahead hit.
//
//  FETCH PORT (fetch_addr / fetch_hit / fetch_rdata)
//  A second, read-only way into the same cache, for the CPU's instruction
//  fetch. It skips the request/done handshake: whenever the normal port is
//  not asking (req low), the cache is read at fetch_addr, and one cycle later
//  fetch_hit says whether that word is in the cache and fetch_rdata is the
//  word. [28_CPU_Pipeline] The probe is fully pipelined: fetch_addr may change
//  every cycle (the pipelined CPU advances its PC every cycle), and fetch_hit
//  / fetch_rdata always describe the fetch_addr presented one cycle earlier.
//  (The 27 copy compared look_q against the live fetch_addr, which required
//  holding the address for a cycle.) look_ok_q still drops on any cycle where
//  the normal port owns the RAMs (req or state != S_IDLE), so fetch_hit is 0
//  then and the CPU knows the probe was not performed. On a miss fetch_hit
//  stays low and the CPU uses the normal port, which fills the line.
// ============================================================================

module cpu_mem_adapter #(
    // --- address map, in CPU byte offsets (offset = cpu_address - 0x1000) ---
    parameter logic [22:0] MMIO_OFFSET = 23'h7F_F000,  // CPU 0x0080_0000
    parameter logic [22:0] RAM_LO      = 23'h07_F000,  // CPU 0x0008_0000
    parameter logic [22:0] RAM_HI      = 23'h7F_EFFF,  // CPU 0x007F_FFFF
    // --- cache line size in 32-bit words (power of two). 1 disables the cache.
    parameter int          BUF_WORDS   = 4,
    // --- number of cache lines (power of two) ---
    parameter int          CACHE_LINES = 1024
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        flush,      // empties the cache (held = stays empty)

    // ---- direct instruction-fetch port into the cache (read only) ----
    input  logic [22:0] fetch_addr, // byte offset, same form as addr
    output logic        fetch_hit,  // the word at fetch_addr (held since the
                                    // previous cycle) is in fetch_rdata
    output logic [31:0] fetch_rdata,

    // ---- CPU memory port (19_CPU/CPU.sv sdram_mem_* port) ----
    input  logic        req,
    output logic        req_ready,
    input  logic        we,
    input  logic [22:0] addr,       // for a store: the address of its first byte
    input  logic [31:0] wdata,      // sdram_mem_wdata32: data in its byte lanes
    input  logic [3:0]  wmask,      // sdram_mem_wmask: byte lanes to write
    output logic        done,
    output logic [31:0] rdata,

    // ---- shared SDRAM, client "c" of sdram_arb_rr ----
    output logic        mem_req,
    output logic        mem_we,
    output logic [20:0] mem_addr,
    output logic [31:0] mem_wdata,
    output logic [3:0]  mem_wmask,
    output logic [8:0]  mem_len,
    input  logic        mem_ack,
    input  logic        mem_rvalid,
    input  logic [31:0] mem_rdata,

    // ---- GPU / peripheral register window (cpu_gpu_mmio.sv) ----
    output logic        mmio_req,
    output logic        mmio_we,
    output logic [11:0] mmio_addr,
    output logic [7:0]  mmio_wdata,
    input  logic        mmio_done,
    input  logic [31:0] mmio_rdata
);

    // ------------------------------------------------------------------
    // Address decode
    // ------------------------------------------------------------------
    // The register window is 4 KiB aligned, so comparing the 11 page bits is
    // exactly equivalent to comparing the whole address range.
    wire is_mmio = (addr[22:12] == MMIO_OFFSET[22:12]);
    wire is_ram  = (addr >= RAM_LO) && (addr <= RAM_HI);

    localparam bit CACHE_ON  = (BUF_WORDS > 1);
    localparam int WORD_BITS = (BUF_WORDS > 1) ? $clog2(BUF_WORDS) : 1;
    localparam int IDX_BITS  = $clog2(CACHE_LINES);
    localparam int TAG_BITS  = 21 - IDX_BITS - WORD_BITS;
    localparam int DEPTH     = CACHE_LINES * BUF_WORDS;

    // Word address split: | tag | line index | word in line |
    // RAM_LO is 4 KiB aligned and BUF_WORDS is a power of two, so an aligned
    // line never straddles an SDRAM row boundary (sdram_ctrl requires
    // addr[7:0] + len <= 256).
    wire [20:0]          word_addr = addr[22:2];

    // The cache RAMs are read every cycle: at the normal port's address while
    // it is asking, otherwise at the fetch port's address.
    wire [20:0]          rd_word   = req ? word_addr : fetch_addr[22:2];
    wire [IDX_BITS-1:0]  idx_in    = rd_word[WORD_BITS +: IDX_BITS];
    wire fetch_is_ram = (fetch_addr >= RAM_LO) && (fetch_addr <= RAM_HI);

    // ------------------------------------------------------------------
    // Request latches
    // ------------------------------------------------------------------
    logic        we_q;
    logic [22:0] addr_q;
    logic [31:0] wdata_q;
    logic [3:0]  wmask_q;
    logic [1:0]  lane_q;         // register window: the byte lane being handed over
    logic        use_buf_q;      // the active SDRAM read is a line fill
    logic        wr_check_q;     // first cycle of a cacheable store

    wire [20:0]           word_q  = addr_q[22:2];
    wire [IDX_BITS-1:0]   idx_q   = word_q[WORD_BITS +: IDX_BITS];
    wire [TAG_BITS-1:0]   tag_q   = word_q[20 -: TAG_BITS];
    wire [WORD_BITS-1:0]  sel_q   = word_q[WORD_BITS-1:0];
    wire [20:0]           base_q  = {word_q[20:WORD_BITS], {WORD_BITS{1'b0}}};

    logic [WORD_BITS-1:0] fill_idx;

    // ------------------------------------------------------------------
    // Cache storage: data and tags in block RAM, valid bits in flip-flops
    // (so they can all be cleared in one cycle on reset / flush).
    // Both RAMs are read every cycle at the address on the CPU port; the
    // result is used in the cycle after a request is accepted.
    // ------------------------------------------------------------------
    logic [TAG_BITS-1:0]  tag_ram  [0:CACHE_LINES-1];
    logic [CACHE_LINES-1:0] valid;

    logic [31:0]          data_rd;
    logic [TAG_BITS-1:0]  tag_rd;

    // One write port for the data RAM: line fill (whole word) or store hit
    // (the byte lanes the store covers).
    logic                 d_we;
    logic [3:0]           d_be;
    logic [$clog2(DEPTH)-1:0] d_waddr;
    logic [31:0]          d_wdata;

    // Four separate byte-wide RAMs, one per byte lane, each with a plain
    // write enable. A single 32-bit RAM with byte enables simulates fine but,
    // as mapped to Gowin BSRAM by the current Yosys flow, wrote byte lanes in
    // pairs on the board (a byte store to lane 2 also wrote lane 3).
    for (genvar b = 0; b < 4; b++) begin : g_lane
        logic [7:0] lane_ram [0:DEPTH-1];
        always_ff @(posedge clk) begin
            if (d_we && d_be[b]) lane_ram[d_waddr] <= d_wdata[8*b +: 8];
            data_rd[8*b +: 8] <= lane_ram[{idx_in, rd_word[WORD_BITS-1:0]}];
        end
    end

    logic                 t_we;
    always_ff @(posedge clk) begin
        if (t_we) tag_ram[idx_q] <= tag_q;
        tag_rd <= tag_ram[idx_in];
    end

    // Lookup result, valid in the cycle after acceptance (S_LOOK, and the
    // first S_WR cycle of a store).
    wire hit = valid[idx_q] && (tag_rd == tag_q);

    typedef enum logic [2:0] {
        S_IDLE,
        S_MMIO,
        S_MMIO_NEXT,
        S_LOOK,
        S_RD,
        S_WR
    } state_t;

    state_t state;

    assign req_ready = (state == S_IDLE) && !done;

    // ------------------------------------------------------------------
    // Fetch port: remember what was looked up last cycle and whether that
    // line was present; the RAM outputs now hold its tag and data.
    // ------------------------------------------------------------------
    logic [20:0] look_q;        // word address the RAMs were read at
    logic        look_ok_q;     // it was a fetch lookup of a valid RAM line

    always_ff @(posedge clk) begin
        look_q    <= rd_word;
        look_ok_q <= CACHE_ON && !rst && !flush && !req && (state == S_IDLE)
                     && fetch_is_ram && valid[idx_in];
    end

    // 28_CPU_Pipeline: pipelined fetch probe. look_q / look_ok_q already
    // describe the fetch_addr presented one cycle ago (tag_rd and data_rd are
    // the RAM outputs for look_q), so the result is valid without holding
    // fetch_addr. look_ok_q is 0 whenever the normal port owned the RAMs, so
    // fetch_hit = 0 then (the CPU treats that as "probe not performed").
    assign fetch_hit   = look_ok_q
                         && (tag_rd == look_q[20 -: TAG_BITS]);
    assign fetch_rdata = data_rd;

    // ------------------------------------------------------------------
    // SDRAM / MMIO request outputs (combinational, stable while in state)
    // ------------------------------------------------------------------
    assign mem_req   = (state == S_RD) || (state == S_WR);
    assign mem_we    = (state == S_WR);
    assign mem_addr  = (state == S_RD) && use_buf_q ? base_q : word_q;
    assign mem_len   = ((state == S_RD) && use_buf_q) ? 9'(BUF_WORDS) : 9'd1;
    assign mem_wmask = wmask_q;                      // the lanes of this store
    assign mem_wdata = wdata_q;                      // its data, already in place

    // The register window is byte wide: it gets lane_q's byte, at lane_q's
    // address. (For a read lane_q is just addr_q[1:0], so mmio_addr = addr_q.)
    assign mmio_req   = (state == S_MMIO);
    assign mmio_we    = we_q;
    assign mmio_addr  = {addr_q[11:2], lane_q};
    assign mmio_wdata = wdata_q[8 * lane_q +: 8];

    // A store into the register window that covers more lanes after lane_q
    // (the lanes of a store are always next to each other).
    wire mmio_more_lanes = we_q && (lane_q != 2'd3) && wmask_q[lane_q + 2'd1];

    // Cache writes
    always_comb begin
        d_we    = 1'b0;
        d_be    = 4'b1111;
        d_waddr = {idx_q, fill_idx};
        d_wdata = mem_rdata;
        t_we    = 1'b0;
        if (CACHE_ON && state == S_RD && use_buf_q) begin
            d_we = mem_rvalid;
            t_we = mem_ack;
        end else if (CACHE_ON && state == S_WR && wr_check_q && hit) begin
            d_we    = 1'b1;
            d_be    = wmask_q;
            d_waddr = {idx_q, sel_q};
            d_wdata = wdata_q;
        end
    end

    // ------------------------------------------------------------------
    // Main FSM
    // ------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            state      <= S_IDLE;
            we_q       <= 1'b0;
            addr_q     <= 23'b0;
            wdata_q    <= 32'b0;
            wmask_q    <= 4'b0;
            lane_q     <= 2'b0;
            use_buf_q  <= 1'b0;
            wr_check_q <= 1'b0;
            fill_idx   <= '0;
            valid      <= '0;
            rdata      <= 32'b0;
            done       <= 1'b0;
        end else begin
            done <= 1'b0;

            case (state)

                // ------------------------------------------------------
                S_IDLE: begin
                    if (req) begin
                        we_q      <= we;
                        addr_q    <= addr;
                        wdata_q   <= wdata;
                        wmask_q   <= wmask;
                        lane_q    <= addr[1:0];   // a store starts at its first lane
                        fill_idx  <= '0;
                        use_buf_q <= CACHE_ON && is_ram;
                        wr_check_q <= CACHE_ON && is_ram;

                        if (is_mmio)
                            state <= S_MMIO;
                        else if (we)
                            state <= S_WR;
                        else if (CACHE_ON && is_ram)
                            state <= S_LOOK;
                        else
                            state <= S_RD;
                    end
                end

                // ------------------------------------------------------
                S_LOOK: begin
                    if (hit) begin
                        rdata <= data_rd;
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end else begin
                        state <= S_RD;          // fill the line
                    end
                end

                // ------------------------------------------------------
                // One byte of the request is on the register window's
                // port. A read or a byte store is finished when it is done;
                // a wider store goes on to its next lane.
                S_MMIO: begin
                    if (mmio_done) begin
                        if (mmio_more_lanes) begin
                            lane_q <= lane_q + 2'd1;
                            state  <= S_MMIO_NEXT;
                        end else begin
                            rdata <= mmio_rdata;
                            done  <= 1'b1;
                            state <= S_IDLE;
                        end
                    end
                end

                // One cycle with mmio_req low between two lanes, so the
                // register window sees each lane as a request of its own.
                S_MMIO_NEXT: begin
                    state <= S_MMIO;
                end

                // ------------------------------------------------------
                S_RD: begin
                    if (mem_rvalid) begin
                        if (!use_buf_q || fill_idx == sel_q)
                            rdata <= mem_rdata;
                        fill_idx <= fill_idx + 1'b1;
                    end
                    if (mem_ack) begin
                        // Every word of the burst has arrived by ack; the
                        // tag RAM is written on this same edge (t_we).
                        if (use_buf_q)
                            valid[idx_q] <= 1'b1;
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end
                end

                // ------------------------------------------------------
                S_WR: begin
                    // The cache (if the line is present) is updated in the
                    // first cycle; the store is in SDRAM at ack.
                    wr_check_q <= 1'b0;
                    if (mem_ack) begin
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end
                end

                // ------------------------------------------------------
                default: state <= S_IDLE;

            endcase

            // Flush wins over a fill that completes on the same edge.
            if (flush)
                valid <= '0;
        end
    end

endmodule
