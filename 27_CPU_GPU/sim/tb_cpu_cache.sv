// ---------------------------------------------------------------------------
//  tb_cpu_cache -- randomised check of cpu_mem_adapter's cache
//
//  DUT: cpu_mem_adapter on its own. The SDRAM side is a behavioural model of
//  the sdram_ctrl contract (req held until ack, rvalid once per burst word,
//  random latency, ack with or one cycle after the last word, byte-masked
//  writes). The CPU side behaves like 19_CPU: req held until req_ready, the
//  address changes right after acceptance (randomised here), and a store is
//  one request carrying its byte-lane mask (byte, half or word).
//
//  Because the cache is write-through, the SDRAM model's memory is always the
//  correct answer: every load must return exactly the model's word.
//
//  Covered: hits, misses, evictions (heavy aliasing at the cache size),
//  byte / half / word store hits and misses on every byte lane (each must be
//  exactly one SDRAM write), load-after-store, uncached framebuffer loads and
//  stores, MMIO (a store must reach the register window one byte lane at a
//  time, in order), and flush after an outside writer changed SDRAM behind
//  the cache's back.
//
//  The fetch port is hammered the whole time by a second process that puts
//  random addresses on fetch_addr (sometimes held, sometimes changed every
//  cycle), also while loads, stores and line fills are in progress. Whenever
//  fetch_hit is high, fetch_rdata must be the model's word for fetch_addr.
//
//  Run with sim/run_cache_sim.sh.
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_cpu_cache;
    localparam int CACHE_LINES = 1024;
    localparam int BUF_WORDS   = 4;
    localparam int OPS         = 200000;

    logic clk = 1'b0, rst = 1'b1, flush = 1'b0;
    always #5 clk = ~clk;

    // CPU side
    logic        req = 1'b0, we = 1'b0;
    logic [22:0] addr = '0;
    logic [31:0] wdata = '0;
    logic [3:0]  wmask = '0;
    logic        req_ready, done;
    logic [31:0] rdata;

    // fetch port
    logic [22:0] fetch_addr = '0;
    logic        fetch_hit;
    logic [31:0] fetch_rdata;

    // SDRAM side
    logic        mem_req, mem_we, mem_ack, mem_rvalid;
    logic [20:0] mem_addr;
    logic [31:0] mem_wdata, mem_rdata;
    logic [3:0]  mem_wmask;
    logic [8:0]  mem_len;

    // MMIO side
    logic        mmio_req, mmio_we, mmio_done;
    logic [11:0] mmio_addr;
    logic [7:0]  mmio_wdata;
    logic [31:0] mmio_rdata;

    cpu_mem_adapter #(.BUF_WORDS(BUF_WORDS), .CACHE_LINES(CACHE_LINES)) dut (
        .clk, .rst, .flush,
        .fetch_addr, .fetch_hit, .fetch_rdata,
        .req, .req_ready, .we, .addr, .wdata, .wmask, .done, .rdata,
        .mem_req, .mem_we, .mem_addr, .mem_wdata, .mem_wmask, .mem_len,
        .mem_ack, .mem_rvalid, .mem_rdata,
        .mmio_req, .mmio_we, .mmio_addr, .mmio_wdata, .mmio_done, .mmio_rdata
    );

    // ---------------- SDRAM model ----------------
    logic [31:0] mem [int];
    function automatic logic [31:0] rd_word(int a);
        if (mem.exists(a)) return mem[a];
        return 32'(a) * 32'h9E37_79B1 ^ 32'h5A5A_1234;   // deterministic contents
    endfunction

    int sdram_reads = 0, sdram_bursts = 0, sdram_writes = 0;

    initial begin
        mem_ack = 0; mem_rvalid = 0; mem_rdata = '0;
        forever begin
            @(posedge clk);
            if (mem_req) begin
                automatic int lat = $urandom_range(1, 6);
                automatic int a   = int'(mem_addr);
                automatic int n   = int'(mem_len);
                automatic bit late_ack = $urandom_range(0, 1);
                if (a[7:0] + n > 256) begin $display("FAIL burst crosses a row"); $finish; end
                repeat (lat) @(posedge clk);
                if (mem_we) begin
                    automatic logic [31:0] w = rd_word(a);
                    for (int b = 0; b < 4; b++) if (mem_wmask[b]) w[8*b +: 8] = mem_wdata[8*b +: 8];
                    mem[a] = w;
                    sdram_writes++;
                    #1 mem_ack = 1;
                    @(posedge clk); #1 mem_ack = 0;
                end else begin
                    if (n > 1) sdram_bursts++; else sdram_reads++;
                    for (int i = 0; i < n; i++) begin
                        #1 mem_rvalid = 1; mem_rdata = rd_word(a + i);
                        mem_ack = (i == n - 1) && !late_ack;
                        @(posedge clk);
                    end
                    #1 mem_rvalid = 0; mem_rdata = 32'hDEAD_BEEF;
                    if (late_ack) begin mem_ack = 1; @(posedge clk); end
                    #1 mem_ack = 0;
                end
            end
        end
    end

    // ---------------- MMIO model ----------------
    // Same shape as cpu_gpu_mmio: a request is taken when idle and done is
    // high in the next cycle. Every byte write taken is logged so the test
    // can check which lanes of a store arrived, and in what order.
    logic [11:0] mmio_log_addr [$];
    logic [7:0]  mmio_log_data [$];
    logic        mmio_busy = 1'b0;
    assign mmio_done = mmio_busy;
    always_ff @(posedge clk) begin
        mmio_busy <= mmio_req && !mmio_busy;
        if (mmio_req && !mmio_busy) begin
            mmio_rdata <= {20'hABCDE, mmio_addr};
            if (mmio_we) begin
                mmio_log_addr.push_back(mmio_addr);
                mmio_log_data.push_back(mmio_wdata);
            end
        end
    end

    // ---------------- CPU driver ----------------
    int errors = 0;
    task automatic access(input bit w, input logic [22:0] a, input logic [31:0] d,
                          input logic [3:0] m, output logic [31:0] got);
        @(negedge clk);
        req = 1; we = w; addr = a; wdata = d; wmask = m;
        do @(posedge clk); while (!req_ready);
        #1 req = 0; we = $urandom; addr = 23'($urandom);                 // port changes
        wdata = $urandom; wmask = 4'($urandom);
        do @(posedge clk); while (!done);
        #1 got = rdata;
    endtask

    // A store the way 19_CPU presents it (sdram_adapter, WORD_WRITES = 1):
    // size 0 = byte, 1 = half, 2 = word. The address is aligned to the size,
    // the data is moved into its byte lanes and the mask names those lanes.
    int byte_stores = 0, half_stores = 0, word_stores = 0, store_errors = 0;
    task automatic store(input int size, input logic [22:0] a, input logic [31:0] value);
        logic [31:0] got, old_word, expect_word;
        logic [3:0]  m;
        logic [31:0] d;
        int          writes_before, log_before, lanes;
        bit          is_mmio;
        case (size)
            0: begin m = 4'b0001 << a[1:0];                 byte_stores++; end
            1: begin a[0] = 1'b0;    m = 4'b0011 << a[1:0]; half_stores++; end
            default: begin a[1:0] = 2'b00; m = 4'b1111;     word_stores++; end
        endcase
        d = value << (8 * a[1:0]);
        is_mmio = (a[22:12] == 11'h7FF);

        old_word = rd_word(int'(a[22:2]));
        expect_word = old_word;
        for (int b = 0; b < 4; b++) if (m[b]) expect_word[8*b +: 8] = d[8*b +: 8];
        writes_before = sdram_writes;
        log_before    = mmio_log_addr.size();

        access(1, a, d, m, got);

        if (is_mmio) begin
            // one byte write per lane of the store, lowest lane first, and
            // nothing written to SDRAM
            lanes = $countones(m);
            if (mmio_log_addr.size() != log_before + lanes || sdram_writes != writes_before) begin
                store_errors++;
                $display("FAIL mmio store %h mask %b: %0d byte writes, %0d sdram writes",
                         a, m, mmio_log_addr.size() - log_before, sdram_writes - writes_before);
            end else begin
                for (int k = 0; k < lanes; k++) begin
                    automatic int lane = int'(a[1:0]) + k;
                    if (mmio_log_addr[log_before + k] !== {a[11:2], 2'(lane)} ||
                        mmio_log_data[log_before + k] !== d[8*lane +: 8]) begin
                        store_errors++;
                        $display("FAIL mmio store %h mask %b lane %0d: got addr %h data %h",
                                 a, m, lane, mmio_log_addr[log_before + k], mmio_log_data[log_before + k]);
                    end
                end
            end
        end else begin
            // exactly one SDRAM write, and only the store's lanes changed
            if (sdram_writes != writes_before + 1) begin
                store_errors++;
                $display("FAIL store %h mask %b took %0d sdram writes", a, m, sdram_writes - writes_before);
            end
            if (rd_word(int'(a[22:2])) !== expect_word) begin
                store_errors++;
                $display("FAIL store %h mask %b data %h: sdram has %h, expected %h (was %h)",
                         a, m, d, rd_word(int'(a[22:2])), expect_word, old_word);
            end
        end
    endtask

    localparam logic [22:0] RAM_LO = 23'h07_F000;
    localparam logic [22:0] MMIO   = 23'h7F_F000;

    // Mostly addresses that collide in the cache: a 4 KiB window plus copies
    // of it at multiples of the cache size (16 KiB), and some far away.
    function automatic logic [22:0] pick_addr();
        int r = $urandom_range(0, 99);
        if (r < 70) return RAM_LO + 23'($urandom_range(0, 3) * CACHE_LINES * BUF_WORDS * 4)
                                  + 23'($urandom_range(0, 511));
        if (r < 85) return RAM_LO + 23'($urandom_range(0, 23'h10_0000));
        if (r < 95) return 23'h00_1000 + 23'($urandom_range(0, 4095));   // framebuffer: uncached
        return MMIO + 23'($urandom_range(0, 4095));
    endfunction

    int loads = 0, stores = 0, mmios = 0;

    // ---------------- fetch port driver + checker ----------------
    int  fetch_hits = 0, fetch_errors = 0;
    bit  outside_write = 0;        // SDRAM is being changed behind the cache
    always @(negedge clk) begin
        if ($urandom_range(0, 2) != 0) begin        // 1 in 3: keep the address
            fetch_addr = pick_addr();
            fetch_addr[1:0] = 2'b00;
        end
    end
    always @(posedge clk) begin
        if (!rst && fetch_hit && !outside_write) begin
            fetch_hits++;
            if (fetch_rdata !== rd_word(int'(fetch_addr[22:2]))) begin
                fetch_errors++;
                if (fetch_errors < 10)
                    $display("FAIL fetch %h: got %h expected %h", fetch_addr, fetch_rdata,
                             rd_word(int'(fetch_addr[22:2])));
            end
            if (!((fetch_addr >= RAM_LO) && (fetch_addr <= 23'h7F_EFFF))) begin
                fetch_errors++;
                $display("FAIL fetch hit outside RAM at %h", fetch_addr);
            end
        end
    end

    initial begin
        logic [31:0] got, exp;
        logic [22:0] a;
        repeat (5) @(posedge clk);
        rst = 0;

        for (int i = 0; i < OPS; i++) begin
            a = pick_addr();
            if (a[22:12] == MMIO[22:12]) begin
                if ($urandom_range(0, 1)) begin
                    store($urandom_range(0, 2), a, $urandom);
                end else begin
                    access(0, a, $urandom, 4'($urandom), got);
                    if (got !== {20'hABCDE, a[11:0]}) begin
                        errors++;
                        $display("FAIL mmio read %h: got %h", a, got);
                    end
                end
                mmios++;
            end else if ($urandom_range(0, 2) == 0) begin
                store($urandom_range(0, 2), a, $urandom);
                stores++;
            end else begin
                a[1:0] = 2'b00;
                access(0, a, $urandom, 4'($urandom), got);
                exp = rd_word(int'(a[22:2]));
                if (got !== exp) begin
                    errors++;
                    if (errors < 10) $display("FAIL load %h: got %h expected %h", a, got, exp);
                end
                loads++;
            end

            // Every 20000 ops: an outside writer changes SDRAM, then flush.
            if (i % 20000 == 19999) begin
                outside_write = 1;
                foreach (mem[k]) mem[k] = mem[k] ^ 32'hFFFF_0000;
                for (int k = int'(RAM_LO[22:2]); k < int'(RAM_LO[22:2]) + 4096; k++)
                    if (!mem.exists(k)) mem[k] = rd_word(k) ^ 32'hFFFF_0000;
                @(negedge clk); flush = 1; @(negedge clk); flush = 0;
                @(negedge clk); outside_write = 0;
            end
        end

        $display("ops: %0d loads, %0d stores, %0d mmio; sdram: %0d line fills, %0d single reads, %0d writes",
                 loads, stores, mmios, sdram_bursts, sdram_reads, sdram_writes);
        $display("stores: %0d byte, %0d half, %0d word (incl. register window), %0d wrong",
                 byte_stores, half_stores, word_stores, store_errors);
        $display("fetch port: %0d hits checked, %0d wrong", fetch_hits, fetch_errors);
        if (errors == 0 && store_errors == 0 && fetch_errors == 0 && fetch_hits > 1000)
            $display("PASS tb_cpu_cache: %0d loads and %0d fetch hits all matched SDRAM", loads, fetch_hits);
        else
            $display("FAIL tb_cpu_cache: %0d load mismatches, %0d store errors, %0d fetch mismatches, %0d fetch hits",
                     errors, store_errors, fetch_errors, fetch_hits);
        $finish;
    end
endmodule
