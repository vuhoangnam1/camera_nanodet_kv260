`timescale 1ns / 1ps

module nnd_seq (
    input  wire          clk,
    input  wire          rstn,
    input  wire          start,
    input  wire [31:0]   desc_addr,
    input  wire [15:0]   desc_count,
    output reg           busy,
    output reg           done,
    output reg  [15:0]   layer,
    output reg  [31:0]   cycles,
    // doc descriptor
    output wire          rd_req_valid,
    input  wire          rd_req_ready,
    output wire [31:0]   rd_req_addr,
    output wire [8:0]    rd_req_len,
    input  wire          rd_valid,
    input  wire [127:0]  rd_data,
    output wire          fetching,          // 1: cong doc dang thuoc ve sequencer
    input  wire          wr_idle,
    // dieu khien engine
    output reg  [1:0]    op,
    output reg           pw_start,
    output reg           dw_start,
    output reg           ew_start,
    input  wire          pw_done,
    input  wire          dw_done,
    input  wire          ew_done,
    // noi dung descriptor (32 tu 32 bit)
    output reg  [1023:0] d
);
    localparam S_IDLE = 3'd0, S_REQ = 3'd1, S_RECV = 3'd2, S_EXEC = 3'd3,
               S_WAIT = 3'd4, S_WWR = 3'd5;
    reg  [2:0]  st;
    reg  [2:0]  bc;
    reg  [31:0] a;
    assign rd_req_valid = (st == S_REQ);
    assign rd_req_addr  = a;
    assign rd_req_len   = 9'd8;
    assign fetching     = (st == S_REQ) || (st == S_RECV);

    always @(posedge clk) begin
        if (!rstn) begin
            st <= S_IDLE; busy <= 1'b0; done <= 1'b0; layer <= 0; cycles <= 0;
            bc <= 0; a <= 0; op <= 0; pw_start <= 0; dw_start <= 0; ew_start <= 0; d <= 0;
        end else begin
            pw_start <= 1'b0; dw_start <= 1'b0; ew_start <= 1'b0;
            if (busy) cycles <= cycles + 1'b1;
            case (st)
                S_IDLE: if (start) begin
                    done <= 1'b0; layer <= 0; cycles <= 0;
                    a <= desc_addr;
                    if (desc_count == 0) begin
                        done <= 1'b1;
                    end else begin
                        busy <= 1'b1;
                        st <= S_REQ;
                    end
                end
                S_REQ: if (rd_req_ready) begin bc <= 0; st <= S_RECV; end
                S_RECV: if (rd_valid) begin
                    d[128*bc +: 128] <= rd_data;
                    bc <= bc + 1'b1;
                    if (bc == 3'd7) st <= S_EXEC;
                end
                S_EXEC: begin
                    op <= d[1:0];
                    case (d[1:0])
                        2'd0:    pw_start <= 1'b1;
                        2'd1:    dw_start <= 1'b1;
                        default: ew_start <= 1'b1;
                    endcase
                    st <= S_WAIT;
                end
                S_WAIT: if ((op == 2'd0 && pw_done) || (op == 2'd1 && dw_done) || (op[1] && ew_done))
                    st <= S_WWR;
                S_WWR: if (wr_idle) begin
                    if (layer + 1'b1 == desc_count) begin
                        busy <= 1'b0; done <= 1'b1; st <= S_IDLE;
                    end else begin
                        layer <= layer + 1'b1;
                        a <= a + 32'd128;
                        st <= S_REQ;
                    end
                end
                default: st <= S_IDLE;
            endcase
        end
    end
endmodule
