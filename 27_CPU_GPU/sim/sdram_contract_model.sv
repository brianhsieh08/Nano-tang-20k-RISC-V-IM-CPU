// ---------------------------------------------------------------------------
//  sdram_contract_model -- stand-in for the SDRAM chip, fixed latency
//
//  Same contract as the model inside tb_cpu_gpu_path.sv (copied here so
//  tb_bottleneck.sv can be elaborated on its own).  One request at a time:
//  the client holds req/we/addr/len until ack, data words come back with
//  rvalid, writes advance with wnext.  LAT is the number of cycles from the
//  accepted request to the first data word.
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

module sdram_contract_model #(
    parameter int LAT = 6            // cycles from req to the first data word
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        req,
    input  logic        we,
    input  logic [20:0] addr,
    input  logic [31:0] wdata,
    input  logic [3:0]  wmask,
    input  logic [8:0]  len,
    output logic        ack,
    output logic        rvalid,
    output logic        wnext,
    output logic [31:0] rdata
);
    logic [31:0] mem [0:(1 << 21) - 1];

    typedef enum logic [2:0] {
        M_IDLE, M_WAIT, M_RD, M_RACK, M_WR, M_WACK
    } mstate_t;

    mstate_t     st;
    logic [20:0] la;
    logic [31:0] lwdata;
    logic [3:0]  lwmask;
    logic [8:0]  ln;
    logic        lwe;
    logic [8:0]  k;
    logic [15:0] t;

    assign rvalid = (st == M_RD);
    assign wnext  = (st == M_WR);
    assign ack    = (st == M_RACK) || (st == M_WACK);
    assign rdata  = mem[la + k];

    always_ff @(posedge clk) begin
        if (rst) begin
            st <= M_IDLE;
            t  <= 16'd0;
        end else begin
            case (st)
                M_IDLE: if (req) begin
                    la     <= addr;
                    ln     <= len;
                    lwe    <= we;
                    lwdata <= wdata;
                    lwmask <= wmask;
                    k      <= 9'd0;
                    t      <= 16'(LAT);
                    st     <= M_WAIT;
                end
                M_WAIT: if (t == 16'd0) st <= lwe ? M_WR : M_RD;
                        else            t  <= t - 16'd1;
                M_RD: begin
                    if (k + 9'd1 == ln) st <= M_RACK;
                    else                k  <= k + 9'd1;
                end
                M_RACK: st <= M_IDLE;
                M_WR: begin
                    for (int b = 0; b < 4; b++)
                        if (lwmask[b])
                            mem[la + k][8 * b +: 8] <= lwdata[8 * b +: 8];
                    if (k + 9'd1 == ln) st <= M_WACK;
                    else                k  <= k + 9'd1;
                end
                M_WACK: st <= M_IDLE;
                default: st <= M_IDLE;
            endcase
        end
    end
endmodule
