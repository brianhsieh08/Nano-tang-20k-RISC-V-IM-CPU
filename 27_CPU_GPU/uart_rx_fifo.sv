// ============================================================================
//  uart_rx_fifo -- UART receiver with a receive queue
// ----------------------------------------------------------------------------
//  WHY THIS FILE EXISTS
//  uart_rx.sv holds exactly one received byte. That is enough for the program
//  loader (which takes every byte the clock after it arrives) and for an
//  occasional key press, but not for a host that streams data while the CPU is
//  busy: at 115200 baud a byte arrives every 87 us, and a CPU that spends a few
//  milliseconds drawing a frame would lose nearly all of a packet.
//
//  This module puts a DEPTH-byte queue behind uart_rx. Bytes are queued the
//  clock after they are received, whether or not anybody is reading, and are
//  handed out in arrival order.
//
//  SAME CONSUMER INTERFACE AS uart_rx.sv
//    data    the oldest unread byte (stable while valid)
//    valid   data is a real, unread byte
//    pop     one-clock pulse: consume data. May be driven combinationally from
//            valid ("take it if it is there"), which is what program_loader.sv
//            and cpu_gpu_mmio.sv do; data is used in that same clock.
//    overrun sticky: a byte arrived while the queue was full and was dropped.
//            The bytes already queued are never disturbed. Cleared by reset.
//    level   unread bytes, including the one on `data` (0 .. DEPTH + 1)
//  After a pop, valid is low for two clocks while the next byte is fetched
//  from the queue's memory; consumers already tolerate valid = 0.
//
//  A single key press therefore behaves exactly as before: it appears on
//  data/valid two clocks later than with the bare receiver, is read once, and
//  is gone.
//
//  The queue is an ordinary synchronous-read memory, so DEPTH = 512 fits one
//  block RAM.
// ============================================================================

module uart_rx_fifo #(
    parameter integer CLK_HZ = 63_000_000,   // must match the clock this runs on
    parameter integer BAUD   = 115_200,
    parameter integer DEPTH  = 512           // queued bytes, a power of two
) (
    input  logic        clk,
    input  logic        rst,       // active high
    input  logic        rx,        // raw pin, idle high

    output logic [7:0]  data,
    output logic        valid,
    input  logic        pop,
    output logic        overrun,
    output logic [15:0] level
);
    localparam int AW = $clog2(DEPTH);

    // ------------------------------------------------------------------
    // Bare receiver. Its one-byte register is emptied the clock after it fills,
    // so its own overrun flag can never be set.
    // ------------------------------------------------------------------
    logic [7:0] rx_byte;
    logic       rx_have;
    /* verilator lint_off UNUSEDSIGNAL */
    logic       rx_overrun_unused;
    /* verilator lint_on UNUSEDSIGNAL */

    uart_rx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_rx (
        .clk, .rst, .rx,
        .data(rx_byte), .valid(rx_have), .pop(rx_have), .overrun(rx_overrun_unused)
    );

    // ------------------------------------------------------------------
    // Queue memory (synchronous read) and pointers
    // ------------------------------------------------------------------
    logic [7:0]  mem [0:DEPTH-1];
    logic [7:0]  mem_q;
    logic [AW:0] wr_ptr, rd_ptr;           // one extra bit tells full from empty
    logic [AW:0] queued;
    logic        full, push;

    assign queued = wr_ptr - rd_ptr;
    assign full   = queued == (AW + 1)'(DEPTH);
    assign push   = rx_have && !full;

    // ------------------------------------------------------------------
    // Output register: `data` holds the oldest byte. When it is empty (or is
    // being popped) and the queue is not, fetch the next one: one clock to read
    // the memory, one to move it into `data`.
    // ------------------------------------------------------------------
    logic fetching;                        // mem_q will hold the next byte in the next clock
    logic fetch;
    assign fetch = !fetching && (!valid || pop) && queued != '0;

    always_ff @(posedge clk) begin
        if (push) mem[wr_ptr[AW-1:0]] <= rx_byte;
        mem_q <= mem[rd_ptr[AW-1:0]];
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            wr_ptr   <= '0;
            rd_ptr   <= '0;
            valid    <= 1'b0;
            fetching <= 1'b0;
            overrun  <= 1'b0;
            data     <= 8'd0;
        end else begin
            if (push)            wr_ptr  <= wr_ptr + 1'b1;
            if (rx_have && full) overrun <= 1'b1;

            if (valid && pop) valid <= 1'b0;

            fetching <= fetch;
            if (fetch) rd_ptr <= rd_ptr + 1'b1;
            if (fetching) begin
                data  <= mem_q;
                valid <= 1'b1;
            end
        end
    end

    assign level = 16'(queued) + 16'(fetching) + 16'(valid);
endmodule
