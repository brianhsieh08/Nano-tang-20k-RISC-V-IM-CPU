module Mem_stall (
    input  logic        clk, reset,
    input  logic        mem_access,   // exmem_valid && (mem_read||mem_write)
    input  logic        is_sdram,     // sdram_address_sel
    input  logic        req_ready,    // adapter: can accept now
    input  logic        done,         // adapter: this access finished (1-cycle)
    output logic        mem_busy,     // freeze pipeline (→ Hazard.mem_busy)
    output logic        sdram_req,    // hold high until accepted
    output logic        capture       // 1 when MEM result is valid this cycle
);

localparam logic [1:0] IDLE          = 2'b00;
localparam logic [1:0] REQ    = 2'b01;
localparam logic [1:0] WAIT  = 2'b10;

logic [1:0] state;
logic [1:0] next_state;
logic start;


always_comb begin
    next_state = state;
    start = mem_access && is_sdram;
    sdram_req = (state == REQ) || (state == IDLE && start);
    mem_busy  = (state == REQ) || (state == WAIT && !done) || (state == IDLE && start);
    capture   = !mem_busy;
    

    case (state) 
    
        IDLE: begin
            if (start && req_ready) begin
                next_state = WAIT;
            end
            else if (mem_access && is_sdram) begin
                next_state = REQ;
            end
            else begin 
                next_state = IDLE;
            end
        end

        REQ: begin
            if (req_ready) begin
                next_state = WAIT;
            end

        end

        WAIT: begin
            if (done) begin
                next_state = IDLE;
            end
        end

        default: begin
                next_state = IDLE;
            end
    endcase

end



always_ff @(posedge clk) begin
        if (reset) begin
            state <= IDLE;
        end
        else begin
            state <= next_state;
        end

end




endmodule