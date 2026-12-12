`timescale 1ns / 1ps

module nnd_ew (
    input  wire         clk,
    input  wire         rstn,
    input  wire         start,
    output reg          done,
    input  wire [15:0]  cnum,
    input  wire [15:0]  in_w,
    input  wire [15:0]  out_w,
    input  wire [15:0]  out_h,
    input  wire         up,
    input  wire         has_b,
    input  wire [31:0]  a_base,
    input  wire [3:0]   a_lg,
    input  wire [15:0]  a_off,
    input  wire [31:0]  b_base,
    input  wire [3:0]   b_lg,
    input  wire [15:0]  b_off,
    input  wire [31:0]  o_base,
    input  wire [3:0]   o_lg,
    input  wire [15:0]  o_off,
    input  wire [1:0]   o_step,
    input  wire [4:0]   sh_a,
    input  wire [4:0]   sh_b,
    input  wire [4:0]   sh_o,
    input  wire         relu,
    input  wire         leaky,
    output wire         rd_req_valid,
    input  wire         rd_req_ready,
    output wire [31:0]  rd_req_addr,
    output wire [8:0]   rd_req_len,
    input  wire         rd_valid,
    output wire         rd_ready,
    input  wire [127:0] rd_data,
    output wire         aw_valid,
    input  wire         aw_ready,
    output wire [31:0]  aw_addr,
    output wire [8:0]   aw_len,
    output wire         w_valid,
    input  wire         w_ready,
    output wire [127:0] w_data,
    output wire [15:0]  w_strb
);
    localparam P_IDLE = 2'd0, P_RUN = 2'd1, P_DRAIN = 2'd2, P_FIN = 2'd3;
    reg  [1:0]  ph;
    reg  [5:0]  ng;
    reg  [31:0] npix;

    // phat yeu cau doc
    reg  [15:0] ry, rx;
    reg         rq_b;            // 0: doc A, 1: doc B
    reg  [31:0] rq_cnt;          // so diem da phat
    reg  [31:0] a_idx, b_idx;
    always @(*) begin
        a_idx = up ? ({16'd0, ry[15:1]} * in_w + {16'd0, rx[15:1]}) : (ry * out_w + rx);
        b_idx = ry * out_w + rx;
    end
    assign rd_req_valid = (ph == P_RUN) && (rq_cnt < npix);
    assign rd_req_addr  = rq_b ? (b_base + (b_idx << b_lg) + {16'd0, b_off[15:4], 4'd0})
                               : (a_base + (a_idx << a_lg) + {16'd0, a_off[15:4], 4'd0});
    assign rd_req_len   = {3'd0, ng};

    // nhan du lieu
    reg         dph;             // 0: dang nhan A, 1: dang nhan B
    reg  [5:0]  dg;
    reg         dslot;
    reg  [31:0] dpix;
    reg  [1:0]  vb_busy, vb_full, vb_wr;
    reg  [31:0] jaddr [0:1];
    wire        first_beat = !dph && (dg == 0);
    wire        slot_ok    = !first_beat || !vb_busy[dslot];
    assign rd_ready = (ph == P_RUN) && slot_ok;
    wire        beat = rd_valid && rd_ready;
    wire        compute_beat = beat && (has_b ? dph : 1'b1);
    wire [127:0] a_rd;
    nnd_ram_lut #(.DW(128), .AW(5)) u_a (.clk(clk), .we(beat && !dph && has_b), .waddr(dg[4:0]),
                                        .wdata(rd_data), .raddr(dg[4:0]), .rdata(a_rd));
    wire [127:0] av = has_b ? a_rd : rd_data;
    wire [127:0] bv = has_b ? rd_data : 128'd0;

    // pipeline tinh
    reg         e1v, e2v, e1l, e2l;
    reg  [5:0]  e1g, e2g;
    reg         e1s, e2s;
    reg  signed [35:0] e1val [0:15];
    reg  [127:0] e2y;
    wire [7:0]  rq_y [0:15];
    genvar gk;
    generate
        for (gk = 0; gk < 16; gk = gk + 1) begin : g_rq
            nnd_requant u_rq (.v(e1val[gk]), .sh(sh_o), .relu(relu), .leaky(leaky), .y(rq_y[gk]));
        end
    endgenerate

    wire        vr_en;
    wire [5:0]  vr_a0, vr_a1;
    wire [127:0] vr_d0, vr_d1;
    nnd_ram_sdp #(.DW(128), .AW(6)) u_vb0 (.clk(clk), .we(e2v), .waddr({e2s, e2g[4:0]}), .wdata(e2y),
                                          .re(vr_en), .raddr(vr_a0), .rdata(vr_d0));
    nnd_ram_sdp #(.DW(128), .AW(6)) u_vb1 (.clk(clk), .we(e2v), .waddr({e2s, e2g[4:0]}), .wdata(e2y),
                                          .re(vr_en), .raddr(vr_a1), .rdata(vr_d1));

    reg         w_slot, w_job_slot;
    wire        job_ready, rel, pw_busy;
    wire        job_valid = vb_full[w_slot] && !vb_wr[w_slot];
    nnd_pixwr #(.VBW(6)) u_wr (
        .clk(clk), .rstn(rstn), .off(o_off), .step(o_step), .cnum(cnum),
        .job_valid(job_valid), .job_ready(job_ready), .job_addr(jaddr[w_slot]), .job_vbase({w_slot, 5'd0}),
        .rel(rel),
        .rd_en(vr_en), .rd_addr0(vr_a0), .rd_addr1(vr_a1), .rd_data0(vr_d0), .rd_data1(vr_d1),
        .aw_valid(aw_valid), .aw_ready(aw_ready), .aw_addr(aw_addr), .aw_len(aw_len),
        .w_valid(w_valid), .w_ready(w_ready), .w_data(w_data), .w_strb(w_strb), .busy(pw_busy));

    integer t;
    always @(posedge clk) begin
        if (!rstn) begin
            ph <= P_IDLE; done <= 1'b0; ng <= 0; npix <= 0;
            ry <= 0; rx <= 0; rq_b <= 0; rq_cnt <= 0;
            dph <= 0; dg <= 0; dslot <= 0; dpix <= 0;
            vb_busy <= 0; vb_full <= 0; vb_wr <= 0;
            e1v <= 0; e2v <= 0; e1l <= 0; e2l <= 0;
            w_slot <= 0; w_job_slot <= 0;
        end else begin
            done <= 1'b0;
            case (ph)
                P_IDLE: if (start) begin
                    ng <= cnum[9:4] + (cnum[3:0] != 0);
                    npix <= out_w * out_h;
                    ry <= 0; rx <= 0; rq_b <= 0; rq_cnt <= 0;
                    dph <= 0; dg <= 0; dslot <= 0; dpix <= 0;
                    vb_busy <= 0; vb_full <= 0; vb_wr <= 0; w_slot <= 0;
                    ph <= P_RUN;
                end
                P_RUN: begin
                    if (rd_req_valid && rd_req_ready) begin
                        if (has_b && !rq_b) rq_b <= 1'b1;
                        else begin
                            rq_b <= 1'b0;
                            rq_cnt <= rq_cnt + 1'b1;
                            if (rx + 1'b1 == out_w) begin rx <= 0; ry <= ry + 1'b1; end
                            else rx <= rx + 1'b1;
                        end
                    end
                    if (dpix == npix) ph <= P_DRAIN;
                end
                P_DRAIN: if (!e1v && !e2v && vb_busy == 2'b00 && !pw_busy) ph <= P_FIN;
                P_FIN: begin done <= 1'b1; ph <= P_IDLE; end
                default: ph <= P_IDLE;
            endcase

            // nhan beat
            if (beat) begin
                if (first_beat) begin
                    vb_busy[dslot] <= 1'b1;
                    jaddr[dslot] <= o_base + (dpix << o_lg);
                end
                if (dg == ng - 1'b1) begin
                    dg <= 0;
                    if (has_b && !dph) dph <= 1'b1;
                    else begin
                        dph <= 1'b0;
                        dslot <= ~dslot;
                        dpix <= dpix + 1'b1;
                    end
                end else dg <= dg + 1'b1;
            end
            // tinh
            e1v <= compute_beat;
            e1l <= compute_beat && (dg == ng - 1'b1);
            e1g <= dg; e1s <= dslot;
            for (t = 0; t < 16; t = t + 1)
                e1val[t] <= ($signed({{28{av[8*t+7]}}, av[8*t +: 8]}) <<< sh_a)
                          + ($signed({{28{bv[8*t+7]}}, bv[8*t +: 8]}) <<< sh_b);
            e2v <= e1v; e2l <= e1l; e2g <= e1g; e2s <= e1s;
            for (t = 0; t < 16; t = t + 1) e2y[8*t +: 8] <= rq_y[t];
            if (e2v && e2l) vb_full[e2s] <= 1'b1;
            // bo ghi
            if (job_valid && job_ready) begin
                vb_wr[w_slot] <= 1'b1;
                w_job_slot <= w_slot;
                w_slot <= ~w_slot;
            end
            if (rel) begin
                vb_wr[w_job_slot] <= 1'b0;
                vb_full[w_job_slot] <= 1'b0;
                vb_busy[w_job_slot] <= 1'b0;
            end
        end
    end
endmodule
