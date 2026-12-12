`timescale 1ns / 1ps

module nnd_dw (
    input  wire         clk,
    input  wire         rstn,
    input  wire         start,
    output reg          done,
    input  wire [15:0]  cnum,
    input  wire [15:0]  in_w,
    input  wire [15:0]  in_h,
    input  wire [15:0]  out_w,
    input  wire [15:0]  out_h,
    input  wire [3:0]   ksz,
    input  wire [1:0]   strd,
    input  wire         maxmode,
    input  wire [31:0]  a_base,
    input  wire [3:0]   a_lg,
    input  wire [15:0]  a_off,
    input  wire [31:0]  o_base,
    input  wire [3:0]   o_lg,
    input  wire [15:0]  o_off,
    input  wire [1:0]   o_step,
    input  wire [31:0]  w_base,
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
    localparam P_IDLE = 3'd0, P_BIAS = 3'd1, P_WGT = 3'd2, P_ROWS = 3'd3,
               P_LOAD = 3'd4, P_COMP = 3'd5, P_DRAIN = 3'd6, P_FIN = 3'd7;
    reg  [2:0]  ph;
    reg  [5:0]  ng;
    reg  [2:0]  pad;
    reg  [3:0]  kk;          // K
    reg  [1:0]  ss;          // buoc

    // doc tuyen tinh tham so
    reg         lr_start;
    reg  [31:0] lr_addr;
    reg  [19:0] lr_n;
    wire        lr_busy, lr_req_valid;
    wire [31:0] lr_req_addr;
    wire [8:0]  lr_req_len;
    wire        in_param = (ph == P_BIAS) || (ph == P_WGT);
    nnd_linrd u_lr (.clk(clk), .rstn(rstn), .start(lr_start), .addr(lr_addr), .nbeats(lr_n),
                   .busy(lr_busy), .req_valid(lr_req_valid), .req_ready(rd_req_ready & in_param),
                   .req_addr(lr_req_addr), .req_len(lr_req_len));
    reg  [19:0] pcnt;
    reg  [5:0]  bg;
    reg  [2:0]  bj;
    wire        bwe = (ph == P_BIAS) && rd_valid;
    reg  [4:0]  b_raddr;
    wire [127:0] sh_rd, b0_rd, b1_rd, b2_rd, b3_rd;
    nnd_ram_lut #(.DW(128), .AW(5)) u_sh (.clk(clk), .we(bwe && bj == 0), .waddr(bg[4:0]), .wdata(rd_data), .raddr(b_raddr), .rdata(sh_rd));
    nnd_ram_lut #(.DW(128), .AW(5)) u_b0 (.clk(clk), .we(bwe && bj == 1), .waddr(bg[4:0]), .wdata(rd_data), .raddr(b_raddr), .rdata(b0_rd));
    nnd_ram_lut #(.DW(128), .AW(5)) u_b1 (.clk(clk), .we(bwe && bj == 2), .waddr(bg[4:0]), .wdata(rd_data), .raddr(b_raddr), .rdata(b1_rd));
    nnd_ram_lut #(.DW(128), .AW(5)) u_b2 (.clk(clk), .we(bwe && bj == 3), .waddr(bg[4:0]), .wdata(rd_data), .raddr(b_raddr), .rdata(b2_rd));
    nnd_ram_lut #(.DW(128), .AW(5)) u_b3 (.clk(clk), .we(bwe && bj == 4), .waddr(bg[4:0]), .wdata(rd_data), .raddr(b_raddr), .rdata(b3_rd));

    // trong so: bank r (dong kernel), dia chi g*5 + c
    reg  [2:0]  wr_r, wr_c;
    reg  [7:0]  wr_gb;       // g*5
    wire        wwe = (ph == P_WGT) && rd_valid;
    reg  [7:0]  w_raddr;
    wire [127:0] wk_rd [0:4];
    genvar gr;
    generate
        for (gr = 0; gr < 5; gr = gr + 1) begin : g_wk
            nnd_ram_lut #(.DW(128), .AW(8)) u_wk (.clk(clk), .we(wwe && wr_r == gr), .waddr(wr_gb + wr_c),
                                                 .wdata(rd_data), .raddr(w_raddr), .rdata(wk_rd[gr]));
        end
    endgenerate

    // bo dem dong
    reg  [15:0] tag [0:5];
    reg  [5:0]  tag_v;
    reg  [2:0]  ld_bank;
    reg  [15:0] ld_row;
    reg  [15:0] ld_x;            // diem anh dang phat yeu cau
    reg  [10:0] ld_cnt;          // beat da nhan
    reg  [10:0] ld_tot;          // W*G
    reg  [31:0] ld_pix;          // iy*W + x
    wire        ld_beat = (ph == P_LOAD) && rd_valid;
    reg  [9:0]  rb_raddr;
    wire [127:0] rb_rd [0:5];
    genvar gb;
    generate
        for (gb = 0; gb < 6; gb = gb + 1) begin : g_rb
            nnd_ram_sdp #(.DW(128), .AW(10)) u_rb (.clk(clk), .we(ld_beat && ld_bank == gb), .waddr(ld_cnt[9:0]),
                                                  .wdata(rd_data), .re(1'b1), .raddr(rb_raddr), .rdata(rb_rd[gb]));
        end
    endgenerate

    wire [31:0] ld_addr = a_base + (ld_pix << a_lg) + {16'd0, a_off[15:4], 4'd0};
    assign rd_req_valid = in_param ? lr_req_valid : ((ph == P_LOAD) && (ld_x < in_w));
    assign rd_req_addr  = in_param ? lr_req_addr : ld_addr;
    assign rd_req_len   = in_param ? lr_req_len : {3'd0, ng};
    assign rd_ready     = 1'b1;

    // vong lap dong / cot
    reg  [15:0] oy, ox;
    reg  signed [17:0] iy0;          // oy*s - pad
    reg  [2:0]  bank0;               // (iy0 + 6) mod 6
    reg  [2:0]  kr;                  // dong dang kiem tra khi nap
    reg  [4:0]  rowv;                // dong kr hop le (0<=iy<H)
    reg  [2:0]  rsel [0:4];          // bank cua dong kr
    wire [15:0] cur_row = iy0[15:0] + {13'd0, kr};                       // chi so dong iy0 + kr (16 bit)
    wire [3:0]  bsum    = {1'b0, bank0} + {1'b0, kr};
    wire [2:0]  cur_bank = (bsum >= 4'd6) ? (bsum - 4'd6) : bsum[2:0];
    wire signed [17:0] cur_iy = iy0 + $signed({15'd0, kr});
    // phat tinh toan
    reg         c_act;
    reg  [5:0]  c_g;
    reg  [2:0]  c_k;
    reg  signed [17:0] ix0;          // ox*s - pad
    reg  [1:0]  vb_busy, vb_full;
    reg         c_vb;                // khe bo dem gia tri cua diem dang phat
    reg  [31:0] opix;                // chi so diem ra dang phat (oy*Wo + ox)
    reg  [31:0] jaddr [0:1];
    wire signed [17:0] ix = ix0 + $signed({15'd0, c_k});
    wire        colv = (ix >= 0) && (ix < $signed({2'b00, in_w}));
    wire [15:0] ixu  = ix[15:0];
    wire        c_last_k = (c_k == kk - 1'b1);
    wire        c_last_g = (c_g == ng - 1'b1);

    // pipeline
    reg         v1, v2, v3, v4, v5;
    reg         f1, f2, f3, f4;
    reg         l1, l2, l3, l4, l5;
    reg         pl1, pl2, pl3, pl4, pl5; // diem cuoi (nhom cuoi, cot cuoi)
    reg         cv1;
    reg  [5:0]  g1, g2, g3, g4, g5;
    reg         s1, s2, s3, s4, s5;      // khe bo dem gia tri
    reg  signed [7:0] mt;
    reg  [127:0] wq [0:4];
    reg  [127:0] xr [0:4];
    reg  [127:0] wr2 [0:4];
    reg  signed [15:0] pr [0:79];
    reg  signed [7:0]  mx2 [0:15];
    reg  signed [7:0]  mx3 [0:15];
    reg  signed [20:0] sm3 [0:15];
    reg  signed [31:0] acc [0:15];
    reg  signed [7:0]  macc [0:15];
    integer i, r;

    // xa
    reg         e1v, e2v, e1pl, e2pl;
    reg  [5:0]  e1g, e2g;
    reg         e1s, e2s;
    reg  [127:0] e1sh;
    reg  signed [35:0] e1val [0:15];
    reg  [127:0] e1mx;
    reg  [127:0] e2y;
    wire [7:0]  rq_y [0:15];
    genvar gk;
    generate
        for (gk = 0; gk < 16; gk = gk + 1) begin : g_rq
            nnd_requant u_rq (.v(e1val[gk]), .sh(e1sh[8*gk +: 5]), .relu(relu), .leaky(leaky), .y(rq_y[gk]));
        end
    endgenerate
    wire [511:0] bias_w = {b3_rd, b2_rd, b1_rd, b0_rd};
    wire snap = v5 & l5;                 // tich luy da xong (diem, nhom) -> chot

    // bo dem gia tri (2 ban sao cho 2 cong doc), dia chi {khe, g}
    wire        vr_en;
    wire [5:0]  vr_a0, vr_a1;
    wire [127:0] vr_d0, vr_d1;
    nnd_ram_sdp #(.DW(128), .AW(6)) u_vb0 (.clk(clk), .we(e2v), .waddr({e2s, e2g[4:0]}), .wdata(e2y),
                                          .re(vr_en), .raddr(vr_a0), .rdata(vr_d0));
    nnd_ram_sdp #(.DW(128), .AW(6)) u_vb1 (.clk(clk), .we(e2v), .waddr({e2s, e2g[4:0]}), .wdata(e2y),
                                          .re(vr_en), .raddr(vr_a1), .rdata(vr_d1));

    // ghi
    reg         w_slot;
    reg         w_job_slot;
    wire        job_ready, rel, pw_busy;
    reg  [1:0]  vb_busy_wr;              // khe dang duoc bo ghi doc
    wire        job_valid = vb_full[w_slot] && !vb_busy_wr[w_slot];
    nnd_pixwr #(.VBW(6)) u_wr (
        .clk(clk), .rstn(rstn), .off(o_off), .step(o_step), .cnum(cnum),
        .job_valid(job_valid), .job_ready(job_ready), .job_addr(jaddr[w_slot]), .job_vbase({w_slot, 5'd0}),
        .rel(rel),
        .rd_en(vr_en), .rd_addr0(vr_a0), .rd_addr1(vr_a1), .rd_data0(vr_d0), .rd_data1(vr_d1),
        .aw_valid(aw_valid), .aw_ready(aw_ready), .aw_addr(aw_addr), .aw_len(aw_len),
        .w_valid(w_valid), .w_ready(w_ready), .w_data(w_data), .w_strb(w_strb), .busy(pw_busy));

    // du lieu cho pipeline
    always @(posedge clk) begin
        // s1: doc bo dem dong + trong so
        for (r = 0; r < 5; r = r + 1) wq[r] <= wk_rd[r];
        // s2: chon dong theo bank, che bien
        for (r = 0; r < 5; r = r + 1) begin
            if (r < kk && rowv[r] && cv1)
                xr[r] <= rb_rd[rsel[r]];
            else
                xr[r] <= maxmode ? {16{8'h80}} : 128'd0;
            wr2[r] <= (r < kk) ? wq[r] : 128'd0;
        end
        // s3: nhan / max theo dong
        for (r = 0; r < 5; r = r + 1)
            for (i = 0; i < 16; i = i + 1)
                pr[r*16+i] <= $signed(xr[r][8*i +: 8]) * $signed(wr2[r][8*i +: 8]);
        for (i = 0; i < 16; i = i + 1) begin
            mt = $signed(xr[0][8*i +: 8]);
            for (r = 1; r < 5; r = r + 1)
                if ($signed(xr[r][8*i +: 8]) > mt) mt = $signed(xr[r][8*i +: 8]);
            mx2[i] <= mt;
        end
        // s4: cong cac dong
        for (i = 0; i < 16; i = i + 1) begin
            sm3[i] <= pr[i] + pr[16+i] + pr[32+i] + pr[48+i] + pr[64+i];
            mx3[i] <= mx2[i];
        end
        // s5: tich luy theo cot
        if (v4) begin
            for (i = 0; i < 16; i = i + 1) begin
                acc[i]  <= f4 ? {{11{sm3[i][20]}}, sm3[i]} : acc[i] + {{11{sm3[i][20]}}, sm3[i]};
                macc[i] <= (f4 || mx3[i] > macc[i]) ? mx3[i] : macc[i];
            end
        end
    end

    // dieu khien
    integer t;
    always @(posedge clk) begin
        if (!rstn) begin
            ph <= P_IDLE; done <= 1'b0; lr_start <= 1'b0;
            ng <= 0; pad <= 0; kk <= 0; ss <= 0;
            pcnt <= 0; bg <= 0; bj <= 0; wr_r <= 0; wr_c <= 0; wr_gb <= 0;
            tag_v <= 0; ld_bank <= 0; ld_row <= 0; ld_x <= 0; ld_cnt <= 0; ld_tot <= 0; ld_pix <= 0;
            oy <= 0; ox <= 0; iy0 <= 0; bank0 <= 0; kr <= 0; rowv <= 0;
            c_act <= 1'b0; c_g <= 0; c_k <= 0; ix0 <= 0;
            vb_busy <= 0; vb_full <= 0; vb_busy_wr <= 0; c_vb <= 0; opix <= 0;
            v1 <= 0; v2 <= 0; v3 <= 0; v4 <= 0; v5 <= 0;
            e1v <= 0; e2v <= 0; e1pl <= 0; e2pl <= 0;
            w_slot <= 0; w_job_slot <= 0;
        end else begin
            done <= 1'b0;
            lr_start <= 1'b0;
            v1 <= 1'b0;
            case (ph)
                P_IDLE: if (start) begin
                    ng  <= cnum[9:4] + (cnum[3:0] != 0);
                    kk  <= ksz;
                    ss  <= strd;
                    pad <= ksz[3:1];
                    tag_v <= 0;
                    oy <= 0;
                    iy0 <= -$signed({15'd0, ksz[3:1]});
                    bank0 <= 3'd6 - {1'b0, ksz[2:1]};       // (-pad + 6) mod 6
                    vb_busy <= 0; vb_full <= 0; vb_busy_wr <= 0; c_vb <= 0; opix <= 0;
                    w_slot <= 0;
                    if (maxmode) begin
                        kr <= 0; ph <= P_ROWS;
                    end else begin
                        lr_addr <= w_base;
                        lr_n <= ({14'd0, cnum[9:4] + (cnum[3:0] != 0)}) * 20'd5;
                        lr_start <= 1'b1;
                        pcnt <= 0; bg <= 0; bj <= 0;
                        ph <= P_BIAS;
                    end
                end
                P_BIAS: if (rd_valid) begin
                    if (bj == 3'd4) begin bj <= 0; bg <= bg + 1'b1; end
                    else bj <= bj + 1'b1;
                    if (pcnt + 1'b1 == lr_n) begin
                        pcnt <= 0;
                        lr_addr <= w_base + {lr_n[15:0], 4'd0};
                        lr_n <= {14'd0, ng} * {16'd0, kk} * {16'd0, kk};
                        lr_start <= 1'b1;
                        wr_r <= 0; wr_c <= 0; wr_gb <= 0;
                        ph <= P_WGT;
                    end else pcnt <= pcnt + 1'b1;
                end
                P_WGT: if (rd_valid) begin
                    // thu tu beat: g, r, c
                    if (wr_c == kk - 1'b1) begin
                        wr_c <= 0;
                        if (wr_r == kk - 1'b1) begin wr_r <= 0; wr_gb <= wr_gb + 8'd5; end
                        else wr_r <= wr_r + 1'b1;
                    end else wr_c <= wr_c + 1'b1;
                    if (pcnt + 1'b1 == lr_n) begin
                        kr <= 0;
                        ph <= P_ROWS;
                    end else pcnt <= pcnt + 1'b1;
                end
                // kiem tra / nap cac dong can cho dong ra oy
                P_ROWS: begin
                    if (kr == kk) begin
                        // chuan bi tinh dong ra
                        ox <= 0;
                        ix0 <= -$signed({15'd0, pad});
                        c_g <= 0; c_k <= 0;
                        ph <= P_COMP;
                    end else begin
                        // dong iy = iy0 + kr nam o bank (bank0 + kr) mod 6
                        rsel[kr] <= cur_bank;
                        if (cur_iy >= 0 && cur_iy < $signed({2'b00, in_h})) begin
                            rowv[kr] <= 1'b1;
                            if (tag_v[cur_bank] && tag[cur_bank] == cur_row) begin
                                kr <= kr + 1'b1;
                            end else begin
                                ld_bank <= cur_bank;
                                ld_row  <= cur_row;
                                ld_x    <= 0;
                                ld_cnt  <= 0;
                                ld_tot  <= in_w[10:0] * {5'd0, ng};
                                ld_pix  <= {16'd0, cur_row} * {16'd0, in_w};
                                ph <= P_LOAD;
                            end
                        end else begin
                            rowv[kr] <= 1'b0;
                            kr <= kr + 1'b1;
                        end
                    end
                end
                P_LOAD: begin
                    if (rd_req_valid && rd_req_ready) begin
                        ld_x <= ld_x + 1'b1;
                        ld_pix <= ld_pix + 1'b1;
                    end
                    if (ld_beat) begin
                        ld_cnt <= ld_cnt + 1'b1;
                        if (ld_cnt + 1'b1 == ld_tot) begin
                            tag[ld_bank] <= ld_row;
                            tag_v[ld_bank] <= 1'b1;
                            kr <= kr + 1'b1;
                            ph <= P_ROWS;
                        end
                    end
                end
                P_COMP: begin
                    // phat 1 (diem, nhom, cot) moi chu ky
                    if (!c_act) begin
                        if (!vb_busy[c_vb]) begin
                            c_act <= 1'b1;
                            vb_busy[c_vb] <= 1'b1;
                            jaddr[c_vb] <= o_base + (opix << o_lg);
                        end
                    end else begin
                        v1 <= 1'b1;
                        f1 <= (c_k == 0); l1 <= c_last_k; pl1 <= c_last_k && c_last_g;
                        cv1 <= colv; g1 <= c_g; s1 <= c_vb;
                        if (c_last_k) begin
                            c_k <= 0;
                            if (c_last_g) begin
                                c_g <= 0;
                                c_vb <= ~c_vb;
                                opix <= opix + 1'b1;
                                // diem ke tiep cung dong
                                if (ox + 1'b1 != out_w && !vb_busy[~c_vb]) begin
                                    vb_busy[~c_vb] <= 1'b1;
                                    jaddr[~c_vb] <= o_base + ((opix + 1'b1) << o_lg);
                                end else c_act <= 1'b0;
                                if (ox + 1'b1 == out_w) begin
                                    // het dong ra
                                    oy <= oy + 1'b1;
                                    iy0 <= iy0 + $signed({16'd0, ss});
                                    bank0 <= (({1'b0, bank0} + {2'b0, ss}) >= 4'd6) ? (bank0 + ss - 3'd6) : (bank0 + ss);
                                    kr <= 0;
                                    ph <= (oy + 1'b1 == out_h) ? P_DRAIN : P_ROWS;
                                end else begin
                                    ox <= ox + 1'b1;
                                    ix0 <= ix0 + $signed({16'd0, ss});
                                end
                            end else c_g <= c_g + 1'b1;
                        end else c_k <= c_k + 1'b1;
                    end
                end
                P_DRAIN: begin
                    if (!v1 && !v2 && !v3 && !v4 && !v5 && !e1v && !e2v && vb_busy == 2'b00 && !pw_busy)
                        ph <= P_FIN;
                end
                P_FIN: begin
                    done <= 1'b1;
                    ph <= P_IDLE;
                end
                default: ph <= P_IDLE;
            endcase

            // pipeline co
            v2 <= v1; f2 <= f1; l2 <= l1; pl2 <= pl1; g2 <= g1; s2 <= s1;
            v3 <= v2; f3 <= f2; l3 <= l2; pl3 <= pl2; g3 <= g2; s3 <= s2;
            v4 <= v3; f4 <= f3; l4 <= l3; pl4 <= pl3; g4 <= g3; s4 <= s3;
            v5 <= v4; l5 <= l4; pl5 <= pl4; g5 <= g4; s5 <= s4;
            // chot + xa
            e1v <= snap; e1pl <= snap & pl5; e1g <= g5; e1s <= s5;
            if (snap) begin
                e1sh <= sh_rd;
                for (t = 0; t < 16; t = t + 1) begin
                    e1val[t] <= {{4{acc[t][31]}}, acc[t]} + {{4{bias_w[32*t+31]}}, bias_w[32*t +: 32]};
                    e1mx[8*t +: 8] <= macc[t];
                end
            end
            e2v <= e1v; e2pl <= e1pl; e2g <= e1g; e2s <= e1s;
            for (t = 0; t < 16; t = t + 1)
                e2y[8*t +: 8] <= maxmode ? e1mx[8*t +: 8] : rq_y[t];
            if (e2v && e2pl) vb_full[e2s] <= 1'b1;
            // bo ghi
            if (job_valid && job_ready) begin
                vb_busy_wr[w_slot] <= 1'b1;
                w_job_slot <= w_slot;
                w_slot <= ~w_slot;
            end
            if (rel) begin
                vb_busy_wr[w_job_slot] <= 1'b0;
                vb_full[w_job_slot] <= 1'b0;
                vb_busy[w_job_slot] <= 1'b0;
            end
        end
    end

    always @(*) begin
        b_raddr  = g5[4:0];
        w_raddr  = c_g * 8'd5 + c_k;
        rb_raddr = ixu[9:0] * ng + c_g;
    end
endmodule
