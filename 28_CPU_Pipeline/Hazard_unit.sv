module Hazard_unit (
    // instruction in EX (potential producer)
    input  logic        ex_valid,      // EX slot holds a real instruction
    input  logic        ex_is_load,    // EX instruction is a load (mem_read)
    input  logic        ex_reg_write,  // and it writes its rd
    input  logic [4:0]  ex_rd,
    // instruction in ID (potential consumer) 
    input  logic        id_valid,      // ID slot holds a real instruction
    input  logic [4:0]  id_rs1,
    input  logic [4:0]  id_rs2,
    input  logic        id_uses_rs1,   // instruction actually reads rs1
    input  logic        id_uses_rs2,   // instruction actually reads rs2
    // structural stall sources (freeze-in-place)
    input  logic        div_busy,      // divider mid-operation (multi-cycle EX)
    input  logic        mem_busy,      // MEM unit waiting on mem_done
    input  logic        fetch_busy,    // front-end has no valid instr this cycle
    // pipeline-register control
    output logic        pc_hold,
    output logic        ifid_hold,
    output logic        idex_hold,     // freeze (hold) ID/EX
    output logic        idex_bubble,   // insert bubble into ID/EX
    output logic        exmem_hold,    // freeze EX/MEM


    // for flush
    // control-transfer sources (redirect) 
    input  logic        ex_branch_taken,    // B-type, condition true
    input  logic        ex_jump,            // JAL or JALR
    input  logic [31:0] ex_redirect_target, // target computed in EX
    // flush / redirect outputs 
    output logic        ifid_flush,         // kill instruction in ID
    output logic        idex_flush,         // kill instruction entering EX
    output logic        pc_redirect,        // PC <- target instead of +4
    output logic [31:0] redirect_target

);

wire load_use = ex_valid && ex_is_load && ex_reg_write && (ex_rd != 5'd0) &&
                id_valid &&
                ((id_uses_rs1 && (id_rs1 == ex_rd)) ||
                 (id_uses_rs2 && (id_rs2 == ex_rd)));

wire freeze   = div_busy || mem_busy || fetch_busy;

assign pc_hold    = load_use || freeze;
assign ifid_hold  = load_use || freeze;
assign idex_hold  = freeze;        // freeze holds the blocked op
assign idex_bubble = load_use;     // load-use injects the hole
assign exmem_hold = freeze;        // load-use lets EX/MEM advance



wire redirect = ex_valid && (ex_branch_taken | ex_jump);   // later: | trap_request

assign ifid_flush      = redirect;
assign idex_flush      = redirect;
assign pc_redirect     = redirect;
assign redirect_target = ex_redirect_target;               // later: mux w/ trap vector



endmodule
