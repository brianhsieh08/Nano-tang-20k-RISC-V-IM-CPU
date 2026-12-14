
module Fetch_controller #(
    parameter bit FAST_FETCH = 1'b0
) (
    input logic clk,
    input logic reset,

    // IF interface
    input  logic        request_valid,
    output logic        request_ready,
    input  logic [31:0] request_address,

    output logic        fetch_valid,
    input  logic        fetch_ready,
    output logic [31:0] fetch_instruction,
    output logic [31:0] fetch_response_address,

    // BRAM interface
    output logic [31:0] bram_address,
    input  logic [31:0] bram_read_data,

    // Instruction-cache fetch port of cpu_mem_adapter
    output logic [22:0] fetch_addr,
    input  logic        fetch_hit,
    input  logic [31:0] fetch_rdata,

    // Normal CPU memory port of cpu_mem_adapter
    output logic        mem_req,
    input  logic        mem_req_ready,
    output logic [22:0] mem_address,
    input  logic        mem_done,
    input  logic [31:0] mem_rdata
);

    localparam logic [2:0] IDLE          = 3'b000;
    localparam logic [2:0] BRAM_FETCH    = 3'b001;
    localparam logic [2:0] CACHE_LOOKUP  = 3'b010;
    localparam logic [2:0] SDRAM_REQUEST = 3'b011;
    localparam logic [2:0] SDRAM_WAIT    = 3'b100;
    localparam logic [2:0] RESPONSE      = 3'b101;

    logic [2:0] state;
    logic [2:0] next_state;

    logic [31:0] saved_address;
    logic [31:0] instruction_buffer;

    // CPU address range handled by cpu_mem_adapter
    wire is_memory_address =
        (request_address >= 32'h0000_1000) &&
        (request_address <= 32'h0080_0FFF);

    // Only this region is eligible for instruction-cache hits.
    wire is_cacheable_address =
        (request_address >= 32'h0008_0000) &&
        (request_address <= 32'h007F_FFFF);

    // Convert absolute CPU address into adapter-relative byte offset.
    wire [22:0] saved_offset =
        saved_address[22:0] - 23'h001000;

    always_comb begin

        // Defaults
        next_state = state;

        request_ready = 1'b0;

        fetch_valid = 1'b0;
        fetch_instruction = instruction_buffer;
        fetch_response_address = saved_address;

        bram_address = saved_address;

        fetch_addr = 23'd0;

        mem_req = 1'b0;
        mem_address = saved_address[22:0];

        case (state)

            IDLE: begin
                request_ready = 1'b1;

                // Present the incoming address to the cache one
                // cycle BEFORE entering CACHE_LOOKUP.
                //
                // cpu_mem_adapter samples this address on the
                // same edge that accepts our instruction request.
                if (FAST_FETCH &&
                    request_valid &&
                    is_memory_address &&
                    is_cacheable_address) begin

                    fetch_addr =
                        request_address[22:0] - 23'h001000;
                end

                if (request_valid) begin
                    if (is_memory_address) begin
                        if (FAST_FETCH && is_cacheable_address)
                            next_state = CACHE_LOOKUP;
                        else
                            next_state = SDRAM_REQUEST;
                    end
                    else begin
                        next_state = BRAM_FETCH;
                    end
                end
            end

            BRAM_FETCH: begin
                // BRAM address is held at saved_address.
                next_state = RESPONSE;
            end

            CACHE_LOOKUP: begin
                // Keep the cache lookup address stable.
                fetch_addr = saved_offset;

                if (fetch_hit)
                    next_state = RESPONSE;
                else
                    next_state = SDRAM_REQUEST;
            end

            SDRAM_REQUEST: begin
                // cpu_mem_adapter accepts this request when ready.
                mem_req = 1'b1;
                mem_address = saved_address[22:0];

                if (mem_req_ready)
                    next_state = SDRAM_WAIT;
            end

            SDRAM_WAIT: begin
                mem_address = saved_address[22:0];

                if (mem_done)
                    next_state = RESPONSE;
            end

            RESPONSE: begin
                fetch_valid = 1'b1;

                if (fetch_ready)
                    next_state = IDLE;
            end

            default: begin
                next_state = IDLE;
            end

        endcase
    end

    always_ff @(posedge clk) begin
        if (reset) begin
            state <= IDLE;
            saved_address <= 32'd0;
            instruction_buffer <= 32'h0000_0013;
        end
        else begin
            state <= next_state;

            // Accept and save the incoming instruction address.
            if (request_valid && request_ready)
                saved_address <= request_address;

            // Capture BRAM instruction.
            if (state == BRAM_FETCH)
                instruction_buffer <= bram_read_data;

            // Capture cache hit.
            if (state == CACHE_LOOKUP && fetch_hit)
                instruction_buffer <= fetch_rdata;

            // Capture instruction returned by cpu_mem_adapter.
            if (state == SDRAM_WAIT && mem_done)
                instruction_buffer <= mem_rdata;
        end
    end

endmodule
