module EX_unit (
    // Instruction information
    input logic        valid_in,
    input logic [31:0] instr,
    input logic [4:0]  rd,
    input logic [31:0] pc,

    // Register operands and immediate
    input logic [31:0] rs1_data,
    input logic [31:0] rs2_data,
    input logic [31:0] imm,

    // Decoder outputs
    input logic [3:0] alu_op,
    input logic       is_alu_reg,
    input logic       is_alu_imm,
    input logic [2:0] load_type,
    input logic [1:0] store_type,
    input logic [2:0] branch_type,
    input logic [1:0] jump_type,
    input logic       is_lui,
    input logic       is_auipc,
    input logic       is_mult,
    input logic       is_div,
    input logic [2:0] m_type,
    input logic       is_csr,

    // CSR interface
    input logic [31:0] csr_rdata,

    // Execution outputs
    output logic        valid_out,
    output logic [4:0]  rd_out,
    output logic [31:0] rd_result,

    // Memory operation outputs
    output logic [31:0] mem_address,
    output logic [31:0] store_data,
    output logic [2:0]  load_type_out,
    output logic [1:0]  store_type_out,

    // Branch and jump outputs
    output logic        branch_taken,
    output logic [31:0] branch_target,

    // CSR outputs
    output logic        csr_write_enable,
    output logic [11:0] csr_address,
    output logic [31:0] csr_write_data
);

// Internal ALU signals
logic [31:0] alu_a;
logic [31:0] alu_b;
logic [3:0]  alu_ctrl;
logic [31:0] alu_result;
logic        alu_zero;

alu alu_inst (
    .a(alu_a),
    .b(alu_b),
    .alu_ctrl(alu_op),
    .result(alu_result),
    .zero(alu_zero)
);

always_comb begin
    // Defaults
    alu_a = 32'b0;
    alu_b = 32'b0;
    alu_ctrl = alu_op;

    rd_result = 32'b0;

    mem_address = 32'b0;
    store_data = rs2_data;

    branch_taken = 1'b0;
    branch_target = 32'b0;

    // R-type ALU instructions
    if (valid_in && is_alu_reg) begin
        alu_a = rs1_data;
        alu_b = rs2_data;
        alu_ctrl = alu_op;
        rd_result = alu_result;
    end

    // I-type ALU instructions
    else if (valid_in && is_alu_imm) begin
        alu_a = rs1_data;
        alu_b = imm;
        alu_ctrl = alu_op;
        rd_result = alu_result;
    end

    // Loads and stores
    else if (valid_in &&
             ((load_type != 3'b000) || (store_type != 2'b00))) begin
        alu_a = rs1_data;
        alu_b = imm;
        alu_ctrl = 4'd0; // ADD

        mem_address = alu_result;
    end

    // Conditional branches
    else if (valid_in && branch_type != 3'b000) begin
        alu_a = rs1_data;
        alu_b = rs2_data;
        branch_target = pc + imm;

        case (branch_type)
            3'b001: branch_taken = (rs1_data == rs2_data);                   // BEQ
            3'b010: branch_taken = (rs1_data != rs2_data);                   // BNE
            3'b011: branch_taken = ($signed(rs1_data) < $signed(rs2_data));  // BLT
            3'b100: branch_taken = ($signed(rs1_data) >= $signed(rs2_data)); // BGE
            3'b101: branch_taken = (rs1_data < rs2_data);                    // BLTU
            3'b110: branch_taken = (rs1_data >= rs2_data);                   // BGEU
            default: branch_taken = 1'b0;
        endcase
    end

    // JAL and JALR
    else if (valid_in && jump_type != 2'b00) begin
        alu_ctrl = 4'd0; // ADD
        alu_b = imm;

        if (jump_type == 2'b01) begin
            alu_a = pc; // JAL
            branch_target = pc + imm;
        end
        else begin
            alu_a = rs1_data; // JALR
            branch_target = (rs1_data + imm) & 32'hFFFFFFFE;
        end

        rd_result = pc + 32'd4;
        branch_taken = 1'b1;
    end

    // LUI
    else if (valid_in && is_lui) begin
        rd_result = imm;
    end

    // AUIPC
    else if (valid_in && is_auipc) begin
        alu_a = pc;
        alu_b = imm;
        alu_ctrl = 4'd0; // ADD
        rd_result = alu_result;
    end

    // M extension and CSR are handled by their respective execution paths.
end


endmodule
