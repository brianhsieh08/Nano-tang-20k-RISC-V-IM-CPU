module ID_unit (
    input logic [31:0] instr,
    input logic [31:0] pc_in,
    input logic        valid_in

    output logic [31:0] instr_out,
    output logic [31:0] pc_out,
    output logic        valid_out,

    // Immediate
    output logic [31:0] imm,

    // Decoder outputs
    output logic [4:0] rd, rs1, rs2,
    output logic [3:0] alu_op,
    output logic [2:0] imm_type,
    output logic is_alu_reg, is_alu_imm,
    output logic [2:0] load_type,
    output logic [1:0] store_type,
    output logic [2:0] branch_type,
    output logic [1:0] jump_type,
    output logic is_lui, is_auipc,
    output logic writes_rd, illegal,
    output logic is_ecall, is_ebreak,
    output logic is_csr, is_mret,
    output logic is_mult, is_div,
    output logic [2:0] m_type
);

// Pass-through signals
assign instr_out = instr;
assign pc_out    = pc_in;
assign valid_out = valid_in;


// Decoder
decoder decoder_inst (
    .instr(instr),

    // Register addresses
    .rd(rd),
    .rs1(rs1),
    .rs2(rs2),

    // Decoded operation and immediate format
    .alu_op(alu_op),
    .imm_type(imm_type),

    // Instruction classification
    .is_alu_reg(is_alu_reg),
    .is_alu_imm(is_alu_imm),
    .load_type(load_type),
    .store_type(store_type),
    .branch_type(branch_type),
    .jump_type(jump_type),
    .is_lui(is_lui),
    .is_auipc(is_auipc),

    // Additional decode information
    .writes_rd(writes_rd),
    .illegal(illegal),

    // Environmental instructions
    .is_ecall(is_ecall),
    .is_ebreak(is_ebreak),

    // CSR instructions
    .is_csr(is_csr),
    .is_mret(is_mret),

    // M extension
    .is_mult(is_mult),
    .is_div(is_div),
    .m_type(m_type)
);


// Immediate generator
imm_gen imm_gen_inst (
    .instr(instr),
    .imm_type(imm_type),
    .imm(imm)
);

endmodule
