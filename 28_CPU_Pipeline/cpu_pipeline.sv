
// CPU_pipeline: 5-stage pipelined replacement for CPU.sv (same ports)
module CPU_pipeline #(
    parameter INIT_FILE = "program.hex",
    parameter logic [31:0] RESET_MTVEC = 32'h0000_0100,
    parameter bit FAST_FETCH = 1'b0,          // unused until Layer 6
    parameter bit SDRAM_WORD_WRITES = 1'b0
) (
    input  logic        clk,
    input  logic        reset,

    output logic [31:0] result,
    output logic        uart_wr_en,
    output logic [7:0]  uart_wr_data,
    input  logic        uart_busy,

    output wire        sdram_mem_req,
    input  wire        sdram_mem_ready,
    output wire        sdram_mem_we,
    output wire [22:0] sdram_mem_addr,
    output wire [7:0]  sdram_mem_wdata,
    input  wire        sdram_mem_done,
    input  wire [31:0] sdram_mem_rdata,
    output wire [31:0] sdram_mem_wdata32,
    output wire [3:0]  sdram_mem_wmask,

    output wire [22:0] fetch_addr,
    input  wire        fetch_hit,
    input  wire [31:0] fetch_rdata,

    output logic [31:0] video_fb_base,
    output logic        video_enable,
    input  logic        video_display_valid,

    input logic gpio_input
);

    localparam logic [31:0] NOP = 32'h0000_0013;   // addi x0, x0, 0

    // ---- Memory-mapped I/O map (unchanged) ----
    localparam logic [31:0] UART_DATA_ADDR     = 32'h1000_0000;
    localparam logic [31:0] UART_STAT_ADDR     = 32'h1000_0004;
    localparam logic [31:0] VIDEO_FB_BASE_ADDR = 32'h1000_0010;
    localparam logic [31:0] VIDEO_CONTROL_ADDR = 32'h1000_0014;
    localparam logic [31:0] VIDEO_STATUS_ADDR  = 32'h1000_0018;
    localparam logic [31:0] GPIO_INPUT_ADDR    = 32'h1000_001C;

    // =================================================================
    // Pipeline registers
    // =================================================================
    logic [31:0] pc_out;                       // PC module output (IF)

    // IF/ID  (instruction itself is the BRAM output register)
    logic        ifid_valid;
    logic [31:0] ifid_pc;
    logic [31:0] ifid_instr;

    // ID/EX
    logic        idex_valid;
    logic [31:0] idex_pc, idex_instr;
    logic [31:0] idex_rs1_val, idex_rs2_val, idex_imm;
    logic [4:0]  idex_rd, idex_rs1, idex_rs2;
    logic [3:0]  idex_alu_ctrl;
    logic [1:0]  idex_alu_a_sel, idex_alu_b_sel, idex_access_size;
    logic [2:0]  idex_wb_sel, idex_branch_type, idex_m_type;
    logic [1:0]  idex_jump_type;
    logic        idex_load_unsigned, idex_mem_read, idex_mem_write, idex_reg_write;
    logic idex_is_csr, idex_is_mult, idex_is_div;

    // EX/MEM
    logic        exmem_valid;
    logic [31:0] exmem_alu_result, exmem_rs2_val, exmem_pc_plus4;
    logic [4:0]  exmem_rd;
    logic [1:0]  exmem_access_size;
    logic [2:0]  exmem_wb_sel;
    logic        exmem_load_unsigned, exmem_mem_read, exmem_mem_write, exmem_reg_write;

    // MEM/WB
    logic        memwb_valid;
    logic [31:0] memwb_alu_result, memwb_pc_plus4;
    logic [4:0]  memwb_rd;
    logic [2:0]  memwb_wb_sel;
    logic        memwb_reg_write;

    // ---- pipeline control (Hazard_unit outputs) ----
    logic        pc_hold, ifid_hold, idex_hold, idex_bubble, exmem_hold;
    logic        ifid_flush, idex_flush, pc_redirect;
    logic [31:0] redirect_target;

    // ---- IF fetch staging: FIFO absorbs fetch-ahead across long stalls ----
    // Two instruction sources share the same 1-cycle timing:
    //   * pc < 0x0008_0000         : the internal 4 KiB BRAM fetch port
    //   * 0x0008_0000..0x007F_FFFF : the SDRAM cache fetch probe (fetch_addr /
    //     fetch_hit / fetch_rdata from cpu_mem_adapter in the top level)
    // Either way the word for the address presented on pc_out at cycle t shows
    // up one cycle later, tagged by fetch_addr_prev (fetch_addr_prev(t) ==
    // pc_out(t-1)). The cache probe yields a word only when fetch_hit is high;
    // on a miss the front end rewinds pc_out to the address that missed and
    // requests a cache line fill over the normal SDRAM request port
    // (sdram_req_int, shared with MEM-stage accesses) until fetch_hit returns.
    // A small FIFO holds fetch-ahead so a long EX freeze (multi-cycle DIV) can
    // never drop an in-flight instruction. When the FIFO is full, pc_out is
    // held and the pending word simply stays on the bus output until room frees.
    localparam int FQ_DEPTH = 4;
    localparam logic [31:0] FETCH_SDRAM_LO = 32'h0008_0000;
    localparam logic [31:0] FETCH_SDRAM_HI = 32'h007F_FFFF;

    logic [31:0] bram_fetch_data;     // raw word from the BRAM fetch port
    logic [31:0] fetch_addr_prev;     // address whose word is on the fetch bus
    logic        fetch_discard;       // current fetch word is stale (post reset/redirect)
    logic [31:0] fq_pc    [0:FQ_DEPTH-1];
    logic [31:0] fq_instr [0:FQ_DEPTH-1];
    logic [2:0]  fq_cnt;              // 0..FQ_DEPTH
    logic [1:0]  fq_rd, fq_wr;

    // Which source does the word tagged fetch_addr_prev come from?
    wire prev_from_sdram = (fetch_addr_prev >= FETCH_SDRAM_LO) &&
                           (fetch_addr_prev <= FETCH_SDRAM_HI);
    wire [31:0] fetch_word       = prev_from_sdram ? fetch_rdata : bram_fetch_data;
    wire        fetch_word_valid = !fetch_discard && (!prev_from_sdram || fetch_hit);

    // Cache line-fill FSM (SDRAM-backed instruction fetch):
    //   IF_REQ   : hold the request to the CPU's sdram_adapter until accepted
    //   IF_WAIT  : adapter read is in flight, wait for done (line now valid)
    //   IF_DRAIN : wait for the re-probe of if_fill_addr to report a hit
    typedef enum logic [1:0] {IF_IDLE, IF_REQ, IF_WAIT, IF_DRAIN} if_state_t;
    if_state_t   if_fill_state;
    logic [31:0] if_fill_addr;
    logic [1:0]  if_drain_cnt;
    wire         if_fill_busy = (if_fill_state != IF_IDLE);
    wire         if_fill_sel  = (if_fill_state == IF_REQ) ||
                                (if_fill_state == IF_WAIT);   // owns SDRAM request port
    wire         if_in_req    = (if_fill_state == IF_REQ);

    // Declared early: used by the fetch front-end before the SDRAM blocks below.
    logic mem_stall_busy, sdram_req_int, mem_capture;
    logic sdram_req_ready, sdram_done;

    // While a MEM-stage SDRAM access owns the adapter's normal port, the cache
    // RAMs are indexed by that access and the fetch probe is invalid; hold the
    // fetch pointer and ignore the stale probe result on the cycle it clears.
    wire  fetch_pause        = mem_stall_busy;
    logic fetch_pause_q;
    wire  fetch_resume_stale = fetch_pause_q && !fetch_pause;

    wire fq_full  = (fq_cnt == FQ_DEPTH[2:0]);
    wire fq_empty = (fq_cnt == 3'd0);
    // pop: hand the head word to IF/ID this cycle
    wire fq_take  = !fq_empty && !ifid_hold && !ifid_flush && !pc_redirect;
    // 1-deep skid: one word is perpetually in flight between PC and FIFO. When
    // fq fills, the word delivered that cycle has nowhere to go; the skid gives
    // it a home. "fresh" is detected by comparing the tag against the last
    // address stored, which handles stalls, redirects and reset uniformly.
    logic        skid_v;
    logic [31:0] skid_pc, skid_instr;
    logic [31:0] last_fap;             // last fetch address whose word was stored
    logic        last_fap_v;

    wire sink_ready  = !fq_full || fq_take;                           // FIFO can take a word
    wire deliver_new = fetch_word_valid && (!last_fap_v || (fetch_addr_prev != last_fap));

    wire skid_drain  = skid_v && sink_ready;                          // skid (older) -> FIFO
    wire bus_to_fifo = !skid_drain && deliver_new && sink_ready;      // fresh word -> FIFO
    wire bus_park    = !skid_drain && deliver_new && !sink_ready && !skid_v;  // fresh -> skid
    wire do_push     = skid_drain || bus_to_fifo;                     // exactly one FIFO write

    wire [2:0] next_fq_cnt = fq_cnt + (do_push ? 3'd1 : 3'd0) - (fq_take ? 3'd1 : 3'd0);
    wire       next_skid_v = skid_drain ? (deliver_new ? 1'b1 : 1'b0)
                           : (deliver_new ? (sink_ready ? skid_v : 1'b1)
                                          : skid_v);

    // A MEM-stage SDRAM access can claim the adapter's normal port in the very
    // cycle a fetch probe was issued, so that probe is dropped and the word
    // has no data when the pause begins. Rewind the fetch pointer to that
    // address for the duration of the pause; it is re-probed after the pause.
    wire probe_lost_at_pause = fetch_pause && !fetch_discard && prev_from_sdram &&
                               !fetch_hit && (pc_out == fetch_addr_prev + 32'd4) &&
                               (!last_fap_v || (fetch_addr_prev != last_fap));

    // Cache miss recovery: the word on the bus for fetch_addr_prev missed.
    // Rewind pc_out to that address and drop the probe already issued for the
    // following word (pc_out = missed + 4) with fetch_discard.
    wire cache_miss    = !reset && !fetch_pause && !fetch_resume_stale &&
                         !fetch_discard && !if_fill_busy && prev_from_sdram && !fetch_hit;
    wire if_fill_start = cache_miss && !mem_stall_busy && !pc_redirect;

    // Hold the fetch pointer while a cache fill is in progress, and advance
    // only if the next word will have a home in the FIFO or the skid.
    wire fetch_hold = fetch_pause || fetch_resume_stale ||
                      (if_fill_state == IF_REQ) || (if_fill_state == IF_WAIT) ||
                      ((if_fill_state == IF_DRAIN) && !fetch_hit);
    wire can_adv = fetch_discard ? 1'b0
                 : (!fetch_hold && ((next_fq_cnt < FQ_DEPTH[2:0]) || !next_skid_v));

    // The cache probes pc_out one cycle ahead, same as the BRAM fetch port.
    assign fetch_addr = pc_out[22:0] - 23'h00_1000;

    always_ff @(posedge clk) begin
        if (reset) begin
            pc_out          <= 32'd0;
            fetch_addr_prev <= 32'd0;
            fetch_discard   <= 1'b1;
            fq_cnt          <= 3'd0;
            fq_rd           <= 2'd0;
            fq_wr           <= 2'd0;
            skid_v          <= 1'b0;
            last_fap        <= 32'd0;
            last_fap_v      <= 1'b0;
            fetch_pause_q   <= 1'b0;
            if_fill_state   <= IF_IDLE;
            if_fill_addr    <= 32'd0;
            if_drain_cnt    <= 2'd0;
        end
        else begin
            fetch_discard <= 1'b0;          // one stale cycle after reset/redirect
            fetch_pause_q <= fetch_pause;

            if (pc_redirect) begin
                pc_out        <= redirect_target;
                fetch_discard <= 1'b1;      // bus still holds the old-path word
                fq_cnt        <= 3'd0;
                fq_rd         <= 2'd0;
                fq_wr         <= 2'd0;
                skid_v        <= 1'b0;
                last_fap_v    <= 1'b0;
            end
            else begin
                // one FIFO write per cycle; the skid drains first (older word)
                if (skid_drain) begin
                    fq_pc[fq_wr]    <= skid_pc;
                    fq_instr[fq_wr] <= skid_instr;
                    fq_wr           <= fq_wr + 2'd1;
                    if (deliver_new) begin
                        skid_pc    <= fetch_addr_prev;
                        skid_instr <= fetch_word;
                        skid_v     <= 1'b1;
                    end
                    else skid_v <= 1'b0;
                end
                else if (bus_to_fifo) begin
                    fq_pc[fq_wr]    <= fetch_addr_prev;
                    fq_instr[fq_wr] <= fetch_word;
                    fq_wr           <= fq_wr + 2'd1;
                end
                else if (bus_park) begin
                    skid_pc    <= fetch_addr_prev;
                    skid_instr <= fetch_word;
                    skid_v     <= 1'b1;
                end

                if (deliver_new && (skid_drain || bus_to_fifo || bus_park)) begin
                    last_fap   <= fetch_addr_prev;
                    last_fap_v <= 1'b1;
                end

                if (fq_take) fq_rd <= fq_rd + 2'd1;
                fq_cnt <= next_fq_cnt;

                if (if_fill_start) begin
                    // SDRAM fetch miss: rewind to the address that missed and
                    // drop the probe already issued for the following word.
                    pc_out        <= fetch_addr_prev;
                    fetch_discard <= 1'b1;
                end
                else if (can_adv) pc_out <= pc_out + 32'd4;
                else if (probe_lost_at_pause) pc_out <= fetch_addr_prev;
            end

            fetch_addr_prev <= pc_out;      // tracks the presented address

            // SDRAM fetch line-fill FSM
            case (if_fill_state)
                IF_IDLE: begin
                    if (if_fill_start) begin
                        if_fill_state <= IF_REQ;
                        if_fill_addr  <= fetch_addr_prev;
                    end
                end
                IF_REQ:  if (sdram_req_ready) if_fill_state <= IF_WAIT;
                IF_WAIT: begin
                    if (sdram_done) begin
                        if_fill_state <= IF_DRAIN;
                        if_drain_cnt  <= 2'd0;
                    end
                end
                IF_DRAIN: begin
                    if (fetch_hit || (if_drain_cnt == 2'd3))
                        if_fill_state <= IF_IDLE;
                    else
                        if_drain_cnt <= if_drain_cnt + 2'd1;
                end
                default: if_fill_state <= IF_IDLE;
            endcase
        end
    end

    // IF/ID register
    always_ff @(posedge clk) begin
        if (reset) begin
            ifid_valid <= 1'b0;
            ifid_pc    <= 32'd0;
            ifid_instr <= NOP;
        end
        else if (ifid_flush || pc_redirect) begin
            ifid_valid <= 1'b0;
            ifid_instr <= NOP;
        end
        else if (ifid_hold) begin
            // Hold the instruction currently in ID.
        end
        else if (fq_take) begin
            ifid_valid <= 1'b1;
            ifid_pc    <= fq_pc[fq_rd];
            ifid_instr <= fq_instr[fq_rd];
        end
        else begin
            ifid_valid <= 1'b0;
            ifid_instr <= NOP;
        end
    end

    // ID: decode, immediate, register read
    logic [4:0]  rd, rs1, rs2;
    logic [3:0]  decoded_alu_op;
    logic [2:0]  imm_type;
    logic [31:0] immediate;
    logic        is_alu_reg, is_alu_imm, is_lui, is_auipc;
    logic [2:0]  load_type, branch_type, m_type;
    logic [1:0]  store_type, jump_type;
    logic        writes_rd, illegal, is_ecall, is_ebreak;
    logic        is_csr, is_mret, is_mult, is_div;

    decoder decoder_inst (
        .instr(ifid_instr),
        .rd(rd), .rs1(rs1), .rs2(rs2),
        .alu_op(decoded_alu_op),
        .imm_type(imm_type),
        .is_alu_reg(is_alu_reg), .is_alu_imm(is_alu_imm),
        .load_type(load_type), .store_type(store_type),
        .branch_type(branch_type), .jump_type(jump_type),
        .is_lui(is_lui), .is_auipc(is_auipc),
        .is_ecall(is_ecall), .is_ebreak(is_ebreak),
        .writes_rd(writes_rd), .illegal(illegal),
        .is_csr(is_csr), .is_mret(is_mret),
        .is_mult(is_mult), .is_div(is_div), .m_type(m_type)
    );

    imm_gen imm_gen_inst (
        .instr(ifid_instr),
        .imm_type(imm_type),
        .imm(immediate)
    );

    // Which source registers the decoded instruction actually reads.
    // Conservative but sufficient: false positives only cost a stall cycle.
    logic uses_rs1, uses_rs2;
    assign uses_rs1 = is_alu_reg | is_alu_imm | (load_type != 3'b000) |
                      (store_type != 2'b00) | (branch_type != 3'b000) |
                      (jump_type == 2'b10) | is_mult | is_div;
    assign uses_rs2 = is_alu_reg | (store_type != 2'b00) |
                      (branch_type != 3'b000) | is_mult | is_div;

    logic [31:0] reg_data1, reg_data2, writeback_data;
    logic        reg_write_enable;

    register_file regfile_inst (
        .clk(clk),
        .write_en(reg_write_enable),
        .write_addr(memwb_rd),
        .write_data(writeback_data),
        .read_addr1(rs1), .read_data1(reg_data1),
        .read_addr2(rs2), .read_data2(reg_data2)
    );

    // WB -> ID bypass (WB writes the register ID is reading this cycle)
    logic [31:0] id_rs1_val, id_rs2_val;
    assign id_rs1_val = (reg_write_enable && memwb_rd != 5'd0 && memwb_rd == rs1)
                        ? writeback_data : reg_data1;
    assign id_rs2_val = (reg_write_enable && memwb_rd != 5'd0 && memwb_rd == rs2)
                        ? writeback_data : reg_data2;

    // control bundle (the control_fsm chains, as plain logic) 
    // alu_a_sel: 10 = rs1, 01 = pc, 11 = zero
    // alu_b_sel: 00 = rs2, 01 = immediate
    // wb_sel   : 000 = EX result (ALU/mult/CSR/LUI/AUIPC), 001 = load, 010 = pc+4
    logic [1:0] c_alu_a_sel, c_alu_b_sel, c_access_size;
    logic [3:0] c_alu_ctrl;
    logic [2:0] c_wb_sel;
    logic       c_load_unsigned;

    always_comb begin
        c_alu_a_sel = 2'b10;  c_alu_b_sel = 2'b00;  c_alu_ctrl = 4'd0;
        c_access_size = 2'b10; c_load_unsigned = 1'b0; c_wb_sel = 3'b000;

        if (is_alu_reg)       c_alu_ctrl = decoded_alu_op;
        else if (is_alu_imm)  begin c_alu_b_sel = 2'b01; c_alu_ctrl = decoded_alu_op; end
        else if (is_lui)      begin c_alu_a_sel = 2'b11; c_alu_b_sel = 2'b01; end
        else if (is_auipc)    begin c_alu_a_sel = 2'b01; c_alu_b_sel = 2'b01; end
        else if (load_type != 3'b000 || store_type != 2'b00)
                              c_alu_b_sel = 2'b01;

        case (load_type)
            3'b001: c_access_size = 2'b00;                                // LB
            3'b010: c_access_size = 2'b01;                                // LH
            3'b011: c_access_size = 2'b10;                                // LW
            3'b100: begin c_access_size = 2'b00; c_load_unsigned = 1'b1; end // LBU
            3'b101: begin c_access_size = 2'b01; c_load_unsigned = 1'b1; end // LHU
            default: ;
        endcase
        case (store_type)
            2'b01: c_access_size = 2'b00;   // SB
            2'b10: c_access_size = 2'b01;   // SH
            2'b11: c_access_size = 2'b10;   // SW
            default: ;
        endcase

        if (load_type != 3'b000)  c_wb_sel = 3'b001;
        else if (jump_type != 2'b00) c_wb_sel = 3'b010;
    end

    always_ff @(posedge clk) begin
        if (reset) begin
            idex_valid     <= 1'b0;
            idex_mem_read  <= 1'b0;
            idex_mem_write <= 1'b0;
            idex_reg_write <= 1'b0;
            idex_is_csr    <= 1'b0;
            idex_is_mult   <= 1'b0;
            idex_is_div    <= 1'b0;
        end
        else if (idex_hold) begin           // freeze: hold the blocked op
            // nothing changes -- even if idex_flush is high this cycle: the
            // instruction sitting in EX is the redirect source itself (JAL/JALR),
            // so its EX/MEM hand-off (and link write) must not be killed.
        end
        else if (idex_flush) begin          // redirect: kill the wrong-path op
            idex_valid     <= 1'b0;
            idex_mem_read  <= 1'b0;
            idex_mem_write <= 1'b0;
            idex_reg_write <= 1'b0;
            idex_is_csr    <= 1'b0;
            idex_is_mult   <= 1'b0;
            idex_is_div    <= 1'b0;
        end
        else if (idex_bubble) begin         // load-use: insert a bubble
            idex_valid     <= 1'b0;
            idex_mem_read  <= 1'b0;
            idex_mem_write <= 1'b0;
            idex_reg_write <= 1'b0;
            idex_is_csr    <= 1'b0;
            idex_is_mult   <= 1'b0;
            idex_is_div    <= 1'b0;
        end
        else begin
            // Datapath registers
            idex_pc            <= ifid_pc;
            idex_instr         <= ifid_instr;
            idex_rs1_val       <= id_rs1_val;
            idex_rs2_val       <= id_rs2_val;
            idex_imm            <= immediate;
            idex_rd             <= rd;
            idex_rs1            <= rs1;
            idex_rs2            <= rs2;
            idex_alu_ctrl       <= c_alu_ctrl;
            idex_alu_a_sel      <= c_alu_a_sel;
            idex_alu_b_sel      <= c_alu_b_sel;
            idex_access_size    <= c_access_size;
            idex_load_unsigned  <= c_load_unsigned;
            idex_wb_sel         <= c_wb_sel;
            idex_branch_type    <= branch_type;
            idex_jump_type      <= jump_type;
            idex_m_type         <= m_type;

            // Valid and side-effect controls
            idex_valid     <= ifid_valid;
            idex_mem_read  <= ifid_valid && (load_type != 3'b000);
            idex_mem_write <= ifid_valid && (store_type != 2'b00);
            idex_reg_write <= ifid_valid && writes_rd && !illegal;
            idex_is_csr    <= ifid_valid && is_csr;
            idex_is_mult   <= ifid_valid && is_mult;
            idex_is_div    <= ifid_valid && is_div;
        end
    end

    // EX: ALU, multiplier, CSR, branch/jump resolution
    // Layer 1: forwarding into EX 
    // Value held by the EX/MEM instruction: JAL/JALR produce pc+4, not the ALU
    // result. (A load's EX/MEM value is its address; the dependent instruction
    // directly behind a load is handled by the Layer 2 stall instead.)
    logic [31:0] exmem_fwd_val, fwd_a, fwd_b;
    logic [1:0]  fwd_a_sel, fwd_b_sel;

    assign exmem_fwd_val = (exmem_wb_sel == 3'b010) ? exmem_pc_plus4 : exmem_alu_result;

    Forwarding_unit forwarding_inst (
        .ex_rs1        (idex_rs1),
        .ex_rs2        (idex_rs2),
        .ex_rs1_val    (idex_rs1_val),
        .ex_rs2_val    (idex_rs2_val),
        .exmem_rd      (exmem_rd),
        .exmem_reg_write(exmem_reg_write),
        .exmem_is_load (exmem_mem_read),
        .exmem_result  (exmem_fwd_val),
        .memwb_rd      (memwb_rd),
        .memwb_reg_write(reg_write_enable),
        .memwb_result  (writeback_data),
        .rs1_data      (fwd_a),
        .rs2_data      (fwd_b),
        .fwd_a_sel     (fwd_a_sel),
        .fwd_b_sel     (fwd_b_sel)
    );

    logic [31:0] alu_a, alu_b, alu_result, mult_result, ex_result;
    /* verilator lint_off UNUSEDSIGNAL */
    logic        alu_zero;

    always_comb begin
        case (idex_alu_a_sel)
            2'b10:   alu_a = fwd_a;
            2'b01:   alu_a = idex_pc;
            default: alu_a = 32'd0;
        endcase
        alu_b = (idex_alu_b_sel == 2'b01) ? idex_imm : fwd_b;
    end

    alu alu_inst (
        .a(alu_a), .b(alu_b),
        .alu_ctrl(idex_alu_ctrl),
        .result(alu_result),
        .zero(alu_zero)
    );

    m_extension m_extension_inst (
        .operand_a(fwd_a),
        .operand_b(fwd_b),
        .operation(idex_m_type),
        .result(mult_result)
    );

    // Divider: instantiated, never started until Layer 4 adds the EX stall.
    logic        div_start, div_done, div_ready;
    logic [31:0] div_result;
    // AI suggested bug fix cuz I couldn't figure this out :(
    logic div_pending;
    // A finished divide must not be re-issued while EX is frozen by another
    // stall (mem fetch / fill): keep the result and block restart until EX moves on.
    logic        div_done_hold;
    logic [31:0] div_result_hold;
    assign div_start = idex_valid && idex_is_div && div_ready && !div_pending && !div_done_hold;
    always_ff @(posedge clk)
    if (reset)            div_pending <= 0;
    else if (div_start)   div_pending <= 1;
    else if (div_done)    div_pending <= 0;
    always_ff @(posedge clk) begin
        if (reset) begin
            div_done_hold   <= 1'b0;
            div_result_hold <= 32'd0;
        end
        else if (!idex_hold) begin           // EX advances -> the div leaves EX
            div_done_hold <= 1'b0;
        end
        else if (div_done) begin             // done but frozen: remember result
            div_done_hold   <= 1'b1;
            div_result_hold <= div_result;
        end
    end
    wire div_stall = idex_valid && idex_is_div && !div_done_hold && (!div_pending || !div_done);

    m_division m_division_inst (
        .clk(clk), .reset_n(~reset),
        .start(div_start),
        .dividend(fwd_a), .divisor(fwd_b),
        .operation(idex_m_type),
        .busy(), .ready(div_ready), .done(div_done),
        .result(div_result)
    );

    // Layer 4: freeze the EX stage while a divide is in flight. Freeze on
    // !div_done (not busy) so the `done` cycle is released and the result can
    // advance into EX/MEM. Gated by idex_valid so an empty slot never stalls.

    // ---- branch / jump resolution (no forwarding yet) ----
    logic        branch_taken;
    logic [31:0] branch_target, jalr_target;

    branch_control branch_control_inst (
        .branch_type(idex_branch_type),
        .operand_a(fwd_a),
        .operand_b(fwd_b),
        .branch_taken(branch_taken)
    );

    assign branch_target = idex_pc + idex_imm;                          // branches and JAL
    assign jalr_target   = (fwd_a + idex_imm) & 32'hFFFF_FFFE;   // clear bit 0
    logic [31:0] ex_target;
    assign ex_target     = (idex_jump_type == 2'b10) ? jalr_target : branch_target;

    // Hazard unit (combinational: stall / flush / redirect)
    Hazard_unit hazard_inst (
        .ex_valid          (idex_valid),
        .ex_is_load        (idex_mem_read),
        .ex_reg_write      (idex_reg_write),
        .ex_rd             (idex_rd),
        .id_valid          (ifid_valid),
        .id_rs1            (rs1),
        .id_rs2            (rs2),
        .id_uses_rs1       (uses_rs1),
        .id_uses_rs2       (uses_rs2),
        .div_busy          (div_stall),  // Layer 4: freeze EX while dividing
        .mem_busy          (mem_stall_busy || if_fill_busy),  // Layer 6: also freeze for SDRAM fetch fills
        .fetch_busy        (1'b0),      // front-end injects bubbles, never stalls
        .pc_hold           (pc_hold),
        .ifid_hold         (ifid_hold),
        .idex_hold         (idex_hold),
        .idex_bubble       (idex_bubble),
        .exmem_hold        (exmem_hold),
        .ex_branch_taken   (branch_taken),
        .ex_jump           (idex_valid && (idex_jump_type != 2'b00)),
        .ex_redirect_target(ex_target),
        .ifid_flush        (ifid_flush),
        .idex_flush        (idex_flush),
        .pc_redirect       (pc_redirect),
        .redirect_target   (redirect_target)
    );


    // ---- CSR: read in EX (old value goes down the pipe), write at EX ----
    logic [11:0] csr_addr;
    logic        csr_addr_valid, csr_addr_read_only;
    logic [31:0] csr_read_data, csr_write_data, csr_source_value;
    logic        csr_write_requested, csr_write_enable_int;
    logic [31:0] mtvec, mepc;

    assign csr_addr = idex_instr[31:20];

    always_comb begin
        csr_source_value = idex_instr[14] ? {27'd0, idex_instr[19:15]} : fwd_a;
        csr_write_data      = csr_read_data;
        csr_write_requested = 1'b0;
        case (idex_instr[14:12])
            3'b001, 3'b101: begin
                csr_write_data = csr_source_value;
                csr_write_requested = 1'b1;
            end
            3'b010, 3'b110: begin
                csr_write_data = csr_read_data | csr_source_value;
                csr_write_requested = (idex_instr[19:15] != 5'd0);
            end
            3'b011, 3'b111: begin
                csr_write_data = csr_read_data & ~csr_source_value;
                csr_write_requested = (idex_instr[19:15] != 5'd0);
            end
            default: ;
        endcase
    end

    assign csr_write_enable_int = idex_valid && idex_is_csr && csr_write_requested &&
                                  csr_addr_valid && !csr_addr_read_only;

    // Layer 5: trap_enter / mret_execute / cause / value come from the WB-stage
    // exception path. Tied off for now.
    machine_csrs #(.RESET_MTVEC(RESET_MTVEC)) csr_bank_inst (
        .clk(clk), .reset(reset),
        .csr_addr(csr_addr),
        .csr_write_enable(csr_write_enable_int),
        .csr_write_data(csr_write_data),
        .csr_read_data(csr_read_data),
        .csr_addr_valid(csr_addr_valid),
        .trap_enter(1'b0),
        .trap_pc(idex_pc),
        .trap_cause(32'd0),
        .trap_value(32'd0),
        .mret_execute(1'b0),
        .mtvec_out(mtvec),
        .mepc_out(mepc),
        .csr_addr_read_only(csr_addr_read_only)
    );

    assign ex_result =
        idex_is_div  ? (div_done_hold ? div_result_hold : div_result) :
        idex_is_csr  ? csr_read_data :
        idex_is_mult ? mult_result :
                    alu_result;

    always_ff @(posedge clk) begin
        if (reset) begin
            exmem_valid     <= 1'b0;
            exmem_mem_read  <= 1'b0;
            exmem_mem_write <= 1'b0;
            exmem_reg_write <= 1'b0;
        end
        else if (exmem_hold && (mem_stall_busy || if_fill_busy)) begin
            // freeze-in-place: a MEM-stage SDRAM access / fetch fill is pending.
            // Must take priority over div_stall: a DIV in EX while EX/MEM waits
            // on SDRAM must NOT bubble EX/MEM, or the pending load/store is lost.
        end
        else begin
            // While the divider owns EX (div_stall) the EX result is not ready,
            // so EX/MEM takes a bubble and MEM/WB is allowed to drain instead
            // of re-retiring a stuck instruction every cycle. The real DIV
            // result is captured on the div_done cycle (div_stall drops to 0).
            exmem_alu_result    <= ex_result;
            exmem_rs2_val       <= fwd_b;
            exmem_pc_plus4      <= idex_pc + 32'd4;
            exmem_rd            <= idex_rd;
            exmem_access_size   <= idex_access_size;
            exmem_load_unsigned <= idex_load_unsigned;
            exmem_wb_sel        <= idex_wb_sel;
            exmem_valid         <= idex_valid && !div_stall;
            exmem_mem_read      <= idex_valid && !div_stall && idex_mem_read;
            exmem_mem_write     <= idex_valid && !div_stall && idex_mem_write;
            exmem_reg_write     <= idex_valid && !div_stall && idex_reg_write;
        end
    end

    // MEM: data address decode, BRAM, SDRAM, MMIO
    logic [31:0] memory_address;
    logic        sdram_address_sel, mmio_sel;
    logic        bram_read_enable, bram_write_enable;
    logic [31:0] ram_read_data, sdram_rdata, memory_read_data;

    assign memory_address    = exmem_alu_result;
    assign sdram_address_sel = (memory_address >= 32'h0000_1000) &&
                               (memory_address <= 32'h0080_0FFF);
    assign mmio_sel          = (memory_address[31:28] == 4'h1);
    assign bram_read_enable  = exmem_mem_read  && !mmio_sel && !sdram_address_sel;
    assign bram_write_enable = exmem_mem_write && !mmio_sel && !sdram_address_sel;

    // Option A: second read-only word port for instruction fetch.
    memory_subword #(.INIT_FILE(INIT_FILE)) memory_inst (
        .clk(clk),
        // data port
        .address(memory_address),
        .write_data_in(exmem_rs2_val),
        .read_enable(bram_read_enable),
        .write_enable(bram_write_enable),
        .access_size(exmem_access_size),
        .load_unsigned(exmem_load_unsigned),
        .read_data_out(ram_read_data),
        // NEW instruction-fetch port (you must add this to memory_subword)
        .fetch_address(pc_out),
        .fetch_data_out(bram_fetch_data)
    );

    // MMIO side effects (fire from MEM, gated by valid via mem_write)
    assign uart_wr_en   = exmem_mem_write && mmio_sel && (memory_address == UART_DATA_ADDR);
    assign uart_wr_data = exmem_rs2_val[7:0];

    logic video_fb_base_wr, video_control_wr, video_base_valid;
    assign video_base_valid = (video_fb_base >= 32'h0000_1000) &&
                              (video_fb_base <= 32'h007E_BE80) &&
                              (video_fb_base[1:0] == 2'b00);
    assign video_fb_base_wr = exmem_mem_write && mmio_sel && (memory_address == VIDEO_FB_BASE_ADDR);
    assign video_control_wr = exmem_mem_write && mmio_sel && (memory_address == VIDEO_CONTROL_ADDR);

    always_ff @(posedge clk) begin
        if (reset) begin
            video_fb_base <= 32'd0;
            video_enable  <= 1'b0;
        end else begin
            if (video_fb_base_wr) video_fb_base <= exmem_rs2_val;
            if (video_control_wr) video_enable  <= exmem_rs2_val[0];
        end
    end

    // registered read selects: the data arrives one cycle later, in WB 
    logic stat_sel_q, video_status_sel_q, gpio_input_sel_q, mmio_sel_q, sdram_sel_q;
    always_ff @(posedge clk) begin
        if (reset) begin
            stat_sel_q <= 1'b0; video_status_sel_q <= 1'b0;
            gpio_input_sel_q <= 1'b0; mmio_sel_q <= 1'b0; sdram_sel_q <= 1'b0;
        end else if (exmem_mem_read) begin
            stat_sel_q         <= (memory_address == UART_STAT_ADDR);
            video_status_sel_q <= (memory_address == VIDEO_STATUS_ADDR);
            gpio_input_sel_q   <= (memory_address == GPIO_INPUT_ADDR);
            mmio_sel_q         <= mmio_sel;
            sdram_sel_q        <= sdram_address_sel;
        end
    end

    always_comb begin
        if (stat_sel_q)              memory_read_data = {31'b0, uart_busy};
        else if (video_status_sel_q) memory_read_data = {29'b0, video_display_valid,
                                                         video_base_valid, video_enable};
        else if (gpio_input_sel_q)   memory_read_data = {31'b0, gpio_input};
        else if (mmio_sel_q)         memory_read_data = 32'd0;
        else if (sdram_sel_q)        memory_read_data = sdram_rdata;
        else                         memory_read_data = ram_read_data;
    end

    // SDRAM adapter (instruction-fetch line fills + MEM-stage accesses)

    // The adapter has one request port: a MEM-stage access (Mem_stall) owns it
    // whenever a cache line fill is not in progress; a fetch fill (if_fill_sel)
    // owns it during IF_REQ / IF_WAIT. The two can never be active together:
    // Mem_stall's mem_access is gated by !if_fill_busy, and if_fill_start is
    // gated by !mem_stall_busy.
    wire        adapter_req      = if_fill_sel ? if_in_req  : sdram_req_int;
    wire        adapter_we       = if_fill_sel ? 1'b0       : exmem_mem_write;
    wire [31:0] adapter_addr     = if_fill_sel ? if_fill_addr : memory_address;
    wire [1:0]  adapter_size     = if_fill_sel ? 2'b10      : exmem_access_size;
    wire        adapter_unsigned = if_fill_sel ? 1'b1       : exmem_load_unsigned;

    sdram_adapter #(
        .SDRAM_BASE(32'h0000_1000),
        .WORD_WRITES(SDRAM_WORD_WRITES)
    ) sdram_adapter_inst (
        .clk(clk), .reset(reset),
        .req(adapter_req), 
        .req_ready(sdram_req_ready),
        .we(adapter_we),
        .addr(adapter_addr),
        .wdata(exmem_rs2_val),
        .access_size(adapter_size),
        .load_unsigned(adapter_unsigned),
        .rdata(sdram_rdata),
        .done(sdram_done),
        .mem_req(sdram_mem_req), .mem_ready(sdram_mem_ready),
        .mem_we(sdram_mem_we), .mem_addr(sdram_mem_addr),
        .mem_wdata(sdram_mem_wdata), .mem_done(sdram_mem_done),
        .mem_rdata(sdram_mem_rdata),
        .mem_wdata32(sdram_mem_wdata32), .mem_wmask(sdram_mem_wmask)
    );

    // MEM/WB is held (not flushed) while the MEM stage is frozen on an SDRAM
    // access or a fetch line fill: the instruction sitting in WB must stay
    // available for EX forwarding. Its load data is re-sampled on the first
    // freeze cycle (while the live MEM read data is still the WB word's), and
    // that sample is used for the rest of the freeze.
    wire pipe_mem_freeze = mem_stall_busy || if_fill_busy;
    logic freeze_q;
    logic [31:0] memwb_load_sample;
    always_ff @(posedge clk) begin
        if (reset) begin
            freeze_q           <= 1'b0;
            memwb_load_sample  <= 32'd0;
        end
        else begin
            freeze_q <= pipe_mem_freeze;
            if (!freeze_q) memwb_load_sample <= memory_read_data;
        end
    end
    wire [31:0] wb_load_data = freeze_q ? memwb_load_sample : memory_read_data;

    always_ff @(posedge clk) begin
        if (reset) begin
            memwb_valid     <= 1'b0;
            memwb_reg_write <= 1'b0;
            memwb_rd        <= 5'd0;
            memwb_wb_sel    <= 3'd0;
            memwb_alu_result <= 32'd0;
            memwb_pc_plus4  <= 32'd0;
        end
        else if (!pipe_mem_freeze) begin
            memwb_alu_result <= exmem_alu_result;
            memwb_pc_plus4   <= exmem_pc_plus4;
            memwb_rd         <= exmem_rd;
            memwb_wb_sel     <= exmem_wb_sel;
            memwb_valid      <= exmem_valid && mem_capture;
            memwb_reg_write  <= exmem_valid && mem_capture && exmem_reg_write;
        end
    end

    // WB
    logic [31:0] wb_result_pre;
    logic [4:0]  wb_addr_unused;
    assign wb_result_pre = (memwb_wb_sel == 3'b010) ? memwb_pc_plus4 : memwb_alu_result;

    WB_unit wb_inst (
        .valid_in         (memwb_valid),
        .rd_in            (memwb_rd),
        .writes_rd_in     (memwb_reg_write),
        .result_in        (wb_result_pre),
        .load_data_in     (wb_load_data),
        .wb_sel           (memwb_wb_sel == 3'b001),
        .reg_write_enable (reg_write_enable),
        .reg_write_addr   (wb_addr_unused),
        .reg_write_data   (writeback_data)
    );

    // Debug: last value written to a nonzero register (retirement tap)
    always_ff @(posedge clk) begin
        if (reset)
            result <= 32'd0;
        else if (reg_write_enable && memwb_rd != 5'd0)
            result <= writeback_data;
    end

    // Memstall implementation

    wire  mem_access_mem = exmem_valid && (exmem_mem_read || exmem_mem_write);

    Mem_stall mem_stall_inst (
        .clk(clk), .reset(reset),
        .mem_access (mem_access_mem && !if_fill_busy),  // yield the port to a fetch fill
        .is_sdram   (sdram_address_sel),
        .req_ready  (if_fill_sel ? 1'b0 : sdram_req_ready),   // adapter's req_ready
        .done       (if_fill_sel ? 1'b0 : sdram_done),        // adapter's done
        .mem_busy   (mem_stall_busy),
        .sdram_req  (sdram_req_int),
        .capture    (mem_capture)
    );
    
    // Unused until later layers
    /* verilator lint_off UNUSEDSIGNAL */
    logic unused_ok;
    assign unused_ok = &{1'b0, is_ecall, is_ebreak, is_mret, mtvec, mepc,
                     sdram_req_ready, sdram_done, memwb_valid, FAST_FETCH,
                     pc_hold, wb_addr_unused, fwd_a_sel, fwd_b_sel};

    // added this so verilator stop complaining, it was getting a lil annoying.

endmodule
