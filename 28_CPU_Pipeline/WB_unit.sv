module WB_unit (
    // from the MEM/WB pipeline register 
    input  logic        valid_in,        // MEM/WB valid
    input  logic [4:0]  rd_in,           // destination register
    input  logic        writes_rd_in,    // instruction writes rd
    input  logic [31:0] result_in,       // EX result passed through MEM
                                         //   (ALU / mult / div / LUI / AUIPC /
                                         //    CSR old value / jump PC+4)
    input  logic [31:0] load_data_in,    // load data from MEM
    input  logic        wb_sel,          // 0 = result_in, 1 = load_data_in

    // to register file + forwarding unit
    output logic        reg_write_enable,
    output logic [4:0]  reg_write_addr,
    output logic [31:0] reg_write_data
);

always_comb begin
    reg_write_enable = valid_in && writes_rd_in && (rd_in != 5'd0);
    reg_write_addr   = rd_in;
    reg_write_data   = wb_sel ? load_data_in : result_in;
end


endmodule 


