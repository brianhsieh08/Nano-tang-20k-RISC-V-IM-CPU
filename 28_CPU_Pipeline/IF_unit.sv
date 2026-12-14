
module IF_unit (
    input  logic        clk,
    input  logic        reset,

    // Pipeline control
    input  logic        if_stall,
    input  logic        pc_redirect,
    input  logic [31:0] pc_redirect_target,

    // Fetch controller response
    input logic        fetch_valid,
    output logic       fetch_ready,
    input logic [31:0] fetch_instruction,
    input logic [31:0] fetch_response_address,

    // Fetch address
    output logic [22:0] fetch_address,

    // IF/ID outputs
    output logic [31:0] if_pc,
    output logic [31:0] ifid_pc,
    output logic [31:0] ifid_instruction,
    output logic        ifid_valid
);

    // ================================================================
    // 1. Fetch Handshake
    // ================================================================

    logic fetch_fire;

    assign fetch_ready = !if_stall && !pc_redirect;
    assign fetch_fire  = fetch_valid && fetch_ready;


    // ================================================================
    // 2. Program Counter
    // ================================================================

    logic [31:0] next_pc;

    assign next_pc = pc_redirect
                   ? pc_redirect_target
                   : if_pc + 32'd4;

    pc pc_inst (
        .clk       (clk),
        .reset     (reset),
        .pc_enable (pc_redirect || fetch_fire),
        .next_pc   (next_pc),
        .pc_out    (if_pc)
    );


    // ================================================================
    // 3. Instruction Fetch Address
    // ================================================================

    assign fetch_address = 23'(if_pc - 32'h0000_1000);


    // ================================================================
    // 4. IF/ID Pipeline Registers
    // ================================================================

    always_ff @(posedge clk) begin
        if (reset) begin
            ifid_valid       <= 1'b0;
            ifid_pc          <= 32'd0;
            ifid_instruction <= 32'h0000_0013; // RISC-V NOP
        end
        else if (pc_redirect) begin
            // Flush the instruction from the old path.
            ifid_valid       <= 1'b0;
            ifid_instruction <= 32'h0000_0013;
        end
        else if (!if_stall) begin
            // A new instruction enters IF/ID only when fetch completes.
            ifid_valid <= fetch_valid;

            if (fetch_fire) begin
                ifid_valid       <= 1'b1;
                ifid_pc <= fetch_response_address;
                ifid_instruction <= fetch_instruction;
            end
            else begin
                ifid_valid       <= 1'b0;
                ifid_instruction <= 32'h0000_0013;
            end
        end
        // When stalled, hold all IF/ID registers.
    end

endmodule
