module MEM_unit (

    input logic clk,
    input logic reset,

    // Inputs from EX
    input logic        valid_in,
    input logic [4:0]  rd_in,
    input logic [31:0] rd_result_in,
    input logic [31:0] pc_plus4_in,
    input logic        writes_rd_in,

    input logic [2:0]  load_type,
    input logic [1:0]  store_type,
    input logic [31:0] mem_address_in,
    input logic [31:0] store_data_in,

    // Memory interface
    output logic        mem_req,
    input  logic        mem_req_ready,
    output logic        mem_write,
    output logic [31:0] mem_address,
    output logic [31:0] mem_wdata,
    output logic [1:0]  mem_access_size,
    output logic        mem_load_unsigned,
    input  logic        mem_done,
    input  logic [31:0] mem_rdata,

    // Outputs to WB
    output logic        valid_out,
    output logic [4:0]  rd_out,
    output logic [31:0] rd_result_out,
    output logic        writes_rd_out
);

typedef enum logic [1:0] {
    IDLE,
    MEMORY,
    MEMORY_WAIT
} mem_state_t;

mem_state_t state, next_state;


always_comb begin

    next_state = state;

    mem_req = 1'b0;
    mem_write = 1'b0;
    mem_address = 32'b0;
    mem_wdata = 32'b0;
    mem_access_size = 2'b00;
    mem_load_unsigned = 1'b0;

    // Idle state pass right thru initialization
    valid_out = 1'b0;
    rd_out = 5'b0;
    rd_result_out = 32'b0;
    writes_rd_out = 1'b0;

    case (state)
        IDLE: begin
            if (valid_in) begin
                if ((load_type != 3'b000) || (store_type != 2'b00))
                    next_state = MEMORY;
                else begin
                    next_state = IDLE;

                    valid_out = valid_in;
                    rd_out = rd_in;
                    rd_result_out = rd_result_in;
                    writes_rd_out = writes_rd_in;
                end
            end
            else begin
                next_state = IDLE;
            end
        end

        MEMORY: begin

            mem_address = mem_address_in;
            mem_wdata = store_data_in;
            
            // LOAD: LB, LH, LW, LBU, LHU
            if (load_type != 3'b000) begin

                mem_write = 1'b0;

                case (load_type)
                    3'b001: begin       // LB
                        mem_access_size = 2'b00;
                        mem_load_unsigned = 1'b0;
                    end

                    3'b010: begin       // LH
                        mem_access_size = 2'b01;
                        mem_load_unsigned = 1'b0;
                    end

                    3'b011: begin       // LW
                        mem_access_size = 2'b10;
                        mem_load_unsigned = 1'b0;
                    end

                    3'b100: begin       // LBU
                        mem_access_size = 2'b00;
                        mem_load_unsigned = 1'b1;
                    end

                    3'b101: begin       // LHU
                        mem_access_size = 2'b01;
                        mem_load_unsigned = 1'b1;
                    end

                    default: begin
                        mem_req = 1'b0;
                    end
                endcase

                if (load_type >= 3'b001 && load_type <= 3'b101) begin
                    mem_req = 1'b1;

                    if (mem_req_ready)
                        next_state = MEMORY_WAIT;
                    else
                        next_state = MEMORY;
                end
            end

            // STORE: SB, SH, SW
            else if (store_type != 2'b00) begin

                mem_write = 1'b1;

                case (store_type)
                    2'b01: mem_access_size = 2'b00; // SB
                    2'b10: mem_access_size = 2'b01; // SH
                    2'b11: mem_access_size = 2'b10; // SW

                    default: begin
                        mem_req = 1'b0;
                    end
                endcase

                if (store_type >= 2'b01 && store_type <= 2'b11) begin
                    mem_req = 1'b1;

                    if (mem_req_ready)
                        next_state = MEMORY_WAIT;
                    else
                        next_state = MEMORY;
                end
            end

            else begin
                next_state = IDLE;
            end
        end

        // both wait for register and also determine if it is laod or right, cuz only load needs register writeback, store doesn't
        MEMORY_WAIT: begin
            if (mem_done) begin
                valid_out = 1'b1;
                rd_out = rd_in;

                if (load_type != 3'b000) begin
                    rd_result_out = mem_rdata;
                    writes_rd_out = 1'b1;
                end
                else begin
                    rd_result_out = 32'b0;
                    writes_rd_out = 1'b0;
                end
                next_state = IDLE;
            end
            else begin
                next_state = MEMORY_WAIT;
            end
        end

        default: begin
            next_state = IDLE;
        end

    endcase
    

end

always_ff @(posedge clk or posedge reset) begin
    if (reset)
        state <= IDLE;
    else
        state <= next_state;
end



endmodule
