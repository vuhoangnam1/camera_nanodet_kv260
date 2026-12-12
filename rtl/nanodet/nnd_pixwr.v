`timescale 1ns / 1ps

module nnd_pixwr #(
    parameter VBW = 10                 // so bit dia chi bo dem gia tri
)(
    input  wire           clk,
    input  wire           rstn,
    // tham so lop (giu nguyen trong suot lop)
    input  wire [15:0]    off,
    input  wire [1:0]     step,
    input  wire [15:0]    cnum,
    // cong viec: 1 diem anh
    input  wire           job_valid,
    output wire           job_ready,
    input  wire [31:0]    job_addr,
    input  wire [VBW-1:0] job_vbase,
    output reg            rel,              // xung: da doc xong bo dem cua job
    // cong doc bo dem gia tri (du lieu tre 1 chu ky)
    output wire           rd_en,
    output wire [VBW-1:0] rd_addr0,
    output wire [VBW-1:0] rd_addr1,
    input  wire [127:0]   rd_data0,
    input  wire [127:0]   rd_data1,
    // ra bo AXI ghi
    output wire           aw_valid,
    input  wire           aw_ready,
    output wire [31:0]    aw_addr,
    output wire [8:0]     aw_len,
    output wire           w_valid,
    input  wire           w_ready,
    output wire [127:0]   w_data,
    output wire [15:0]    w_strb,
    output wire           busy
);
    localparam S_IDLE = 2'd0, S_AW = 2'd1, S_DATA = 2'd2;
    reg  [1:0]     st;
    reg  [31:0]    a_addr;
    reg  [VBW-1:0] vbase;
    reg  [11:0]    w_cur, w_last;

    wire [16:0] last_byte = {1'b0, off} + ((step == 2'd2) ? {cnum, 1'b0} : {1'b0, cnum}) - {15'd0, step};
    wire [11:0] wfirst_c  = off[15:4];
    wire [11:0] wlast_c   = last_byte[15:4];

    assign job_ready = (st == S_IDLE);
    assign aw_valid  = (st == S_AW);
    assign aw_len    = (w_last - w_cur + 12'd1);
    assign aw_addr   = a_addr + {16'd0, w_cur, 4'd0};

    // o0 = kenh cua byte dau tien trong tu w_cur
    wire signed [17:0] o0_s1 = $signed({2'b00, w_cur, 4'b0000}) - $signed({2'b00, off});
    wire signed [17:0] o0_s2 = $signed({3'b000, w_cur, 3'b000}) - $signed({3'b000, off[15:1]});
    wire signed [17:0] o0    = (step == 2'd2) ? o0_s2 : o0_s1;
    wire signed [17:0] g0    = o0 >>> 4;
    wire               g0neg = g0[17];

    // FIFO dau ra
    wire [143:0] f_out;
    wire         f_empty, f_full;
    wire [2:0]   f_cnt;
    reg          s1v;
    reg  signed [17:0] s1_o0;
    reg          s1_neg;
    wire         can_issue = (st == S_DATA) && ({1'b0, f_cnt} + {3'b0, s1v} <= 4'd2);
    assign rd_en    = can_issue;
    assign rd_addr0 = vbase + g0[VBW-1:0];
    assign rd_addr1 = vbase + g0[VBW-1:0] + 1'b1;

    always @(posedge clk) begin
        if (!rstn) begin
            st <= S_IDLE; rel <= 1'b0; s1v <= 1'b0;
            w_cur <= 0; w_last <= 0; a_addr <= 0; vbase <= 0;
            s1_o0 <= 0; s1_neg <= 1'b0;
        end else begin
            rel <= 1'b0;
            s1v <= can_issue;
            s1_o0 <= o0;
            s1_neg <= g0neg;
            case (st)
                S_IDLE: if (job_valid) begin
                    a_addr <= job_addr;
                    vbase  <= job_vbase;
                    w_cur  <= wfirst_c;
                    w_last <= wlast_c;
                    st     <= S_AW;
                end
                S_AW: if (aw_ready) st <= S_DATA;
                S_DATA: if (can_issue) begin
                    if (w_cur == w_last) begin
                        st  <= S_IDLE;
                        rel <= 1'b1;
                    end else
                        w_cur <= w_cur + 1'b1;
                end
                default: st <= S_IDLE;
            endcase
        end
    end

    // tao beat tu du lieu doc ve
    wire [127:0] lo = s1_neg ? 128'd0 : rd_data0;
    wire [255:0] cat = {rd_data1, lo};
    wire [3:0]   shb = s1_o0[3:0];
    wire [127:0] T   = cat >> {shb, 3'b000};
    reg  [127:0] bdata;
    reg  [15:0]  bstrb;
    integer b;
    reg signed [17:0] oi;
    always @(*) begin
        bdata = 128'd0;
        bstrb = 16'd0;
        oi    = 18'sd0;              // bien tam (tranh suy ra latch)
        for (b = 0; b < 16; b = b + 1) begin
            if (step == 2'd2) begin
                if ((b & 1) == off[0]) begin
                    oi = s1_o0 + (b >> 1);
                    bdata[8*b +: 8] = T[8*(b >> 1) +: 8];
                    bstrb[b] = (oi >= 0) && (oi < $signed({2'b00, cnum}));
                end
            end else begin
                oi = s1_o0 + b;
                bdata[8*b +: 8] = T[8*b +: 8];
                bstrb[b] = (oi >= 0) && (oi < $signed({2'b00, cnum}));
            end
        end
    end

    nnd_fifo #(.DW(144), .AW(2)) u_f (
        .clk(clk), .rstn(rstn),
        .wr_en(s1v), .wr_data({bstrb, bdata}), .full(f_full),
        .rd_en(w_ready & ~f_empty), .rd_data(f_out), .empty(f_empty), .count(f_cnt)
    );
    assign w_valid = ~f_empty;
    assign w_data  = f_out[127:0];
    assign w_strb  = f_out[143:128];
    assign busy    = (st != S_IDLE) | ~f_empty | s1v;
endmodule
