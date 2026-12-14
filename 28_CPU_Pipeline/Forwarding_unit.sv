
// Forwarding_unit: RAW bypass into the EX operands.
//
// Compares the source registers of the instruction currently in EX against
// the two younger producers still in flight (EX/MEM and MEM/WB) and replaces
// the stale ID/EX operand latch with the newest in-flight value.
//
//   * Priority: EX/MEM (most recent) beats MEM/WB.
//   * A load sitting in EX/MEM is NOT forwarded -- its EX result is the
//     effective address, not the loaded data. That case must instead be
//     resolved by the load-use stall in Hazard_unit; after the stall the
//     data arrives through the MEM/WB path.
//   * x0 (rd == 0) is never forwarded.

module Forwarding_unit (
    //  instruction currently in EX 
    input  logic [4:0]  ex_rs1,
    input  logic [4:0]  ex_rs2,
    input  logic [31:0] ex_rs1_val,       // ID/EX operand latch, foward here when necessary.
    input  logic [31:0] ex_rs2_val,

    // producer in EX/MEM 
    input  logic [4:0]  exmem_rd,
    input  logic        exmem_reg_write,
    input  logic        exmem_is_load,    // suppress forward (result is address)
    input  logic [31:0] exmem_result,

    // producer in MEM/WB (resolved WB value) 
    input  logic [4:0]  memwb_rd,
    input  logic        memwb_reg_write,
    input  logic [31:0] memwb_result,

    // final operands consumed by EX 
    output logic [31:0] rs1_data,
    output logic [31:0] rs2_data,

    // which source won (00 = latch, 01 = MEM/WB, 10 = EX/MEM) 
    output logic [1:0]  fwd_a_sel,
    output logic [1:0]  fwd_b_sel
);

    // Select generation
    always_comb begin
        // rs1
        if (exmem_reg_write && !exmem_is_load &&
            (exmem_rd != 5'd0) && (exmem_rd == ex_rs1))
            fwd_a_sel = 2'b10;
        else if (memwb_reg_write && (memwb_rd != 5'd0) && (memwb_rd == ex_rs1))
            fwd_a_sel = 2'b01;
        else
            fwd_a_sel = 2'b00;

        // rs2
        if (exmem_reg_write && !exmem_is_load &&
            (exmem_rd != 5'd0) && (exmem_rd == ex_rs2))
            fwd_b_sel = 2'b10;
        else if (memwb_reg_write && (memwb_rd != 5'd0) && (memwb_rd == ex_rs2))
            fwd_b_sel = 2'b01;
        else
            fwd_b_sel = 2'b00;
    end

    // Operand mux
    always_comb begin
        unique case (fwd_a_sel)
            2'b10:   rs1_data = exmem_result;
            2'b01:   rs1_data = memwb_result;
            default: rs1_data = ex_rs1_val;
        endcase

        unique case (fwd_b_sel)
            2'b10:   rs2_data = exmem_result;
            2'b01:   rs2_data = memwb_result;
            default: rs2_data = ex_rs2_val;
        endcase
    end

endmodule
