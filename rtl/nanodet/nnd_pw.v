`timescale 1ns / 1ps

module nnd_pw #(
    parameter NP = 16                 // so diem anh trong 1 o (tile)
)(
    input  wire         clk,
    input  wire         rstn,
    input  wire         start,
    output reg          done,
    // tham so lop
    input  wire [15:0]  cin,
    input  wire [15:0]  cout,
    input  wire [31:0]  npix,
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
    // doc
    output wire         rd_req_valid,
    input  wire         rd_req_ready,
    output wire [31:0]  rd_req_addr,
    output wire [8:0]   rd_req_len,
    input  wire         rd_valid,
    output wire         rd_ready,
    input  wire [127:0] rd_data,
    // ghi
    output wire         aw_valid,
    input  wire         aw_ready,
    output wire [31:0]  aw_addr,
    output wire [8:0]   aw_len,
    output wire         w_valid,
    input  wire         w_ready,
    output wire [127:0] w_data,
    output wire [15:0]  w_strb
);
    localparam PB  = (NP <= 16) ? 4 : 5;     // so bit chi so diem anh trong o
    localparam OBW = 1 + PB + 5;             // dia chi bo dem dau ra {ob, j, g}

    // tham so dan xuat
    reg  [5:0]  ng;          // so nhom 16 kenh ra
    reg  [5:0]  nwi;         // so beat / diem anh doc vao
    reg  [31:0] ntiles;
    reg  [15:0] cin_m1;
    wire [15:0] cin_rnd = {12'd0, a_off[3:0]} + cin + 16'd15;

    // trang thai chinh
    localparam P_IDLE = 3'd0, P_BIAS = 3'd1, P_WGT = 3'd2, P_RUN = 3'd3, P_FIN = 3'd4;
    reg  [2:0]  ph;

    // doc tuyen tinh (bias, trong so)
    reg         lr_start;
    reg  [31:0] lr_addr;
    reg  [19:0] lr_n;
    wire        lr_busy, lr_req_valid;
    wire [31:0] lr_req_addr;
    wire [8:0]  lr_req_len;
    nnd_linrd u_lr (.clk(clk), .rstn(rstn), .start(lr_start), .addr(lr_addr), .nbeats(lr_n),
                   .busy(lr_busy), .req_valid(lr_req_valid), .req_ready(rd_req_ready & (ph != P_RUN)),
                   .req_addr(lr_req_addr), .req_len(lr_req_len));
    reg  [19:0] pcnt;        // dem beat tham so da nhan
    reg  [5:0]  bg;          // nhom dang nap bias
    reg  [2:0]  bj;          // beat trong nhom (0..4)

    // bo nho bias / so bit dich: 5 tu 128 bit moi nhom
    wire        bwe = (ph == P_BIAS) && rd_valid;
    wire [127:0] sh_rd, b0_rd, b1_rd, b2_rd, b3_rd;
    reg  [4:0]  b_raddr;
    nnd_ram_lut #(.DW(128), .AW(5)) u_sh (.clk(clk), .we(bwe && bj == 0), .waddr(bg[4:0]), .wdata(rd_data), .raddr(b_raddr), .rdata(sh_rd));
    nnd_ram_lut #(.DW(128), .AW(5)) u_b0 (.clk(clk), .we(bwe && bj == 1), .waddr(bg[4:0]), .wdata(rd_data), .raddr(b_raddr), .rdata(b0_rd));
    nnd_ram_lut #(.DW(128), .AW(5)) u_b1 (.clk(clk), .we(bwe && bj == 2), .waddr(bg[4:0]), .wdata(rd_data), .raddr(b_raddr), .rdata(b1_rd));
    nnd_ram_lut #(.DW(128), .AW(5)) u_b2 (.clk(clk), .we(bwe && bj == 3), .waddr(bg[4:0]), .wdata(rd_data), .raddr(b_raddr), .rdata(b2_rd));
    nnd_ram_lut #(.DW(128), .AW(5)) u_b3 (.clk(clk), .we(bwe && bj == 4), .waddr(bg[4:0]), .wdata(rd_data), .raddr(b_raddr), .rdata(b3_rd));

    // bo nho trong so: dia chi g*Cin + c, byte k = w[16g+k][c]
    wire        wwe = (ph == P_WGT) && rd_valid;
    reg  [11:0] w_waddr;
    reg  [11:0] w_raddr;
    wire        w_re;
    reg  [11:0] c_wa;        // dia chi trong so dang phat (= g*Cin + c)
    wire [127:0] w_rd;
    nnd_ram_sdp #(.DW(128), .AW(12)) u_w (.clk(clk), .we(wwe), .waddr(w_waddr), .wdata(rd_data),
                                         .re(w_re), .raddr(w_raddr), .rdata(w_rd));

    // nap o (tile)
    reg  [31:0] rq_t;        // o dang phat yeu cau
    reg  [PB:0] rq_j;        // diem anh trong o
    reg  [31:0] dt_t;        // o dang nhan du lieu
    reg  [PB:0] dt_j;
    reg  [5:0]  dt_w;
    reg  [31:0] ct;          // o dang tinh
    reg  [1:0]  tb_full;
    wire [31:0] rq_pix = {rq_t[31-PB:0], {PB{1'b0}}} + {{(31-PB){1'b0}}, rq_j};
    wire [31:0] rq_left = npix - {rq_t[31-PB:0], {PB{1'b0}}};
    wire [PB:0] rq_npx = (rq_left >= NP) ? NP[PB:0] : rq_left[PB:0];
    wire [31:0] dt_left = npix - {dt_t[31-PB:0], {PB{1'b0}}};
    wire [PB:0] dt_npx = (dt_left >= NP) ? NP[PB:0] : dt_left[PB:0];
    wire        rq_ok = (ph == P_RUN) && (rq_t < ntiles) && (rq_t <= ct + 1);
    wire [31:0] tile_rd_addr = a_base + (rq_pix << a_lg) + {16'd0, a_off[15:4], 4'd0};

    assign rd_req_valid = (ph == P_RUN) ? rq_ok : lr_req_valid;
    assign rd_req_addr  = (ph == P_RUN) ? tile_rd_addr : lr_req_addr;
    assign rd_req_len   = (ph == P_RUN) ? {3'd0, nwi} : lr_req_len;
    assign rd_ready     = 1'b1;
    wire   tile_beat    = (ph == P_RUN) && rd_valid;

    // bo dem o: NP RAM nho, moi RAM 64 tu (2 o x 32 tu) x 128 bit
    reg  [5:0]  t_raddr;
    wire [127:0] t_rd [0:NP-1];
    genvar gj;
    generate
        for (gj = 0; gj < NP; gj = gj + 1) begin : g_tb
            nnd_ram_lut #(.DW(128), .AW(6)) u_t (
                .clk(clk), .we(tile_beat && dt_j == gj), .waddr({dt_t[0], dt_w[4:0]}), .wdata(rd_data),
                .raddr(t_raddr), .rdata(t_rd[gj]));
        end
    endgenerate

    // tinh
    reg  [1:0]  ob_busy, ob_full;
    reg         c_act;           // dang phat cho o ct
    reg  [5:0]  c_g;
    reg  [15:0] c_c;
    wire        c_last_c = (c_c == cin_m1);
    wire        c_last_g = (c_g == ng - 1'b1);
    wire        c_can_start = (ph == P_RUN) && !c_act && (ct < ntiles) && tb_full[ct[0]]
                              && !ob_busy[ct[0]] && !ob_full[ct[0]];
    wire [15:0] cb = {12'd0, a_off[3:0]} + c_c;
    // pipeline: s1 (doc RAM), s2 (chon byte), s3 (nhan), s4 (tich luy)
    reg         v1, v2, v3, v4, v5;
    wire        snap;
    reg         f1, f2, f3;                  // first
    reg         l1, l2, l3, l4;              // last (cua nhom)
    reg         lt1, lt2, lt3, lt4, lt5;     // last cua o
    reg  [5:0]  g1, g2, g3, g4, g5;
    reg         o1, o2, o3, o4, o5;          // chi so bo dem dau ra
    reg  [3:0]  bs1;
    reg  [127:0] tq [0:NP-1];
    reg  [7:0]  xs [0:NP-1];
    reg  [7:0]  ws [0:15];
    reg  signed [15:0] pr [0:NP*16-1];
    reg  signed [31:0] acc [0:NP*16-1];
    integer i, k;

    always @(posedge clk) begin
        // s1: doc bo dem o + trong so
        for (i = 0; i < NP; i = i + 1) tq[i] <= t_rd[i];
        // s2: chon byte kenh
        for (i = 0; i < NP; i = i + 1) xs[i] <= tq[i][8*bs1 +: 8];
        for (k = 0; k < 16; k = k + 1) ws[k] <= w_rd[8*k +: 8];
        // s3: nhan
        for (i = 0; i < NP; i = i + 1)
            for (k = 0; k < 16; k = k + 1)
                pr[i*16+k] <= $signed(xs[i]) * $signed(ws[k]);
        // s4: tich luy (tich hop le o chu ky co v3)
        if (v3) begin
            for (i = 0; i < NP*16; i = i + 1)
                acc[i] <= f3 ? {{16{pr[i][15]}}, pr[i]} : acc[i] + {{16{pr[i][15]}}, pr[i]};
        end
    end

    // xa (luong tu lai)
    assign snap = v4 & l4;              // tich luy da xong nhom -> chot
    reg  signed [31:0] shadow [0:NP*16-1];
    reg         d_act;
    reg  [PB:0] d_j;
    reg  [5:0]  d_g;
    // tam dung phat kenh cuoi khi khoi xa chua ranh
    wire [PB+1:0] drain_rem = d_act ? ({1'b0, NP[PB:0]} - {1'b0, d_j}) : {(PB+2){1'b0}};
    wire        c_stall = c_last_c && (l1 || l2 || l3 || snap || (drain_rem > 4));
    reg         d_ob, d_lt;
    reg  [127:0] d_sh;
    reg  [511:0] d_b;
    reg         e1v, e2v;
    reg  [PB-1:0] e1j, e2j;
    reg  [5:0]  e1g, e2g;
    reg         e1o, e2o, e1lt, e2lt;
    reg  signed [35:0] e1v_val [0:15];
    wire [7:0]  rq_y [0:15];
    reg  [127:0] e2y;
    genvar gk;
    generate
        for (gk = 0; gk < 16; gk = gk + 1) begin : g_rq
            nnd_requant u_rq (.v(e1v_val[gk]), .sh(d_sh[8*gk +: 5]), .relu(relu), .leaky(leaky), .y(rq_y[gk]));
        end
    endgenerate

    // bo dem dau ra: 2 ban sao, dia chi {ob, j, g}
    wire        obw = e2v;
    wire [OBW-1:0] ob_waddr = {e2o, e2j, e2g[4:0]};
    wire        pw_rd_en;
    wire [OBW-1:0] pw_rd_a0, pw_rd_a1;
    wire [127:0] pw_rd_d0, pw_rd_d1;
    nnd_ram_sdp #(.DW(128), .AW(OBW)) u_ob0 (.clk(clk), .we(obw), .waddr(ob_waddr), .wdata(e2y),
                                           .re(pw_rd_en), .raddr(pw_rd_a0), .rdata(pw_rd_d0));
    nnd_ram_sdp #(.DW(128), .AW(OBW)) u_ob1 (.clk(clk), .we(obw), .waddr(ob_waddr), .wdata(e2y),
                                           .re(pw_rd_en), .raddr(pw_rd_a1), .rdata(pw_rd_d1));

    // ghi
    reg  [31:0] wt;              // o dang ghi
    reg  [PB:0] wj;
    reg         wjob_act;
    wire [31:0] wt_left = npix - {wt[31-PB:0], {PB{1'b0}}};
    wire [PB:0] wt_npx = (wt_left >= NP) ? NP[PB:0] : wt_left[PB:0];
    wire [31:0] wpix = {wt[31-PB:0], {PB{1'b0}}} + {{(31-PB){1'b0}}, wj};
    wire        job_ready, rel, pw_busy;
    wire        job_valid = (ph == P_RUN) && (wt < ntiles) && ob_full[wt[0]] && (wj < wt_npx);
    nnd_pixwr #(.VBW(OBW)) u_wr (
        .clk(clk), .rstn(rstn), .off(o_off), .step(o_step), .cnum(cout),
        .job_valid(job_valid), .job_ready(job_ready),
        .job_addr(o_base + (wpix << o_lg)), .job_vbase({wt[0], wj[PB-1:0], 5'd0}),
        .rel(rel),
        .rd_en(pw_rd_en), .rd_addr0(pw_rd_a0), .rd_addr1(pw_rd_a1), .rd_data0(pw_rd_d0), .rd_data1(pw_rd_d1),
        .aw_valid(aw_valid), .aw_ready(aw_ready), .aw_addr(aw_addr), .aw_len(aw_len),
        .w_valid(w_valid), .w_ready(w_ready), .w_data(w_data), .w_strb(w_strb), .busy(pw_busy));

    // dieu khien
    always @(posedge clk) begin
        if (!rstn) begin
            ph <= P_IDLE; done <= 1'b0; lr_start <= 1'b0;
            ng <= 0; nwi <= 0; ntiles <= 0; cin_m1 <= 0;
            pcnt <= 0; bg <= 0; bj <= 0; w_waddr <= 0;
            rq_t <= 0; rq_j <= 0; dt_t <= 0; dt_j <= 0; dt_w <= 0;
            ct <= 0; tb_full <= 0; ob_busy <= 0; ob_full <= 0;
            c_act <= 1'b0; c_g <= 0; c_c <= 0;
            v1 <= 0; v2 <= 0; v3 <= 0; v4 <= 0; v5 <= 0;
            d_act <= 1'b0; e1v <= 1'b0; e2v <= 1'b0;
            wt <= 0; wj <= 0; c_wa <= 0;
        end else begin
            done <= 1'b0;
            lr_start <= 1'b0;
            case (ph)
                P_IDLE: if (start) begin
                    ng      <= cout[9:4] + (cout[3:0] != 0);
                    nwi     <= cin_rnd[9:4];
                    ntiles  <= (npix + NP - 1) >> PB;
                    cin_m1  <= cin - 1'b1;
                    lr_addr <= w_base;
                    lr_n    <= ({14'd0, cout[9:4] + (cout[3:0] != 0)}) * 20'd5;
                    lr_start <= 1'b1;
                    pcnt <= 0; bg <= 0; bj <= 0;
                    ph <= P_BIAS;
                end
                P_BIAS: if (rd_valid) begin
                    if (bj == 3'd4) begin bj <= 0; bg <= bg + 1'b1; end
                    else bj <= bj + 1'b1;
                    if (pcnt + 1'b1 == lr_n) begin
                        pcnt <= 0;
                        w_waddr <= 0;
                        lr_addr <= w_base + {lr_n[15:0], 4'd0};
                        lr_n <= {14'd0, ng} * {4'd0, cin};
                        lr_start <= 1'b1;
                        ph <= P_WGT;
                    end else pcnt <= pcnt + 1'b1;
                end
                P_WGT: if (rd_valid) begin
                    w_waddr <= w_waddr + 1'b1;
                    if (pcnt + 1'b1 == lr_n) begin
                        ph <= P_RUN;
                        rq_t <= 0; rq_j <= 0; dt_t <= 0; dt_j <= 0; dt_w <= 0;
                        ct <= 0; tb_full <= 0; ob_busy <= 0; ob_full <= 0;
                        c_act <= 1'b0; wt <= 0; wj <= 0;
                    end else pcnt <= pcnt + 1'b1;
                end
                P_RUN: begin
                    // phat yeu cau doc o
                    if (rq_ok && rd_req_ready) begin
                        if (rq_j + 1'b1 == rq_npx) begin rq_j <= 0; rq_t <= rq_t + 1'b1; end
                        else rq_j <= rq_j + 1'b1;
                    end
                    // nhan du lieu o
                    if (tile_beat) begin
                        if (dt_w + 1'b1 == nwi) begin
                            dt_w <= 0;
                            if (dt_j + 1'b1 == dt_npx) begin
                                dt_j <= 0; dt_t <= dt_t + 1'b1;
                                tb_full[dt_t[0]] <= 1'b1;
                            end else dt_j <= dt_j + 1'b1;
                        end else dt_w <= dt_w + 1'b1;
                    end
                    // ket thuc khi da ghi xong moi o
                    if (wt == ntiles && !pw_busy && !c_act && !d_act && !v1 && !v2 && !v3 && !v4) begin
                        ph <= P_FIN;
                    end
                end
                P_FIN: begin
                    done <= 1'b1;
                    ph <= P_IDLE;
                end
                default: ph <= P_IDLE;
            endcase

            // phat MAC
            v1 <= 1'b0;
            if (c_can_start) begin
                c_act <= 1'b1; c_g <= 0; c_c <= 0; c_wa <= 0;
                ob_busy[ct[0]] <= 1'b1;
            end else if (c_act && !c_stall) begin
                // chu ky phat: dia chi doc cho (c_g, c_c)
                v1 <= 1'b1; f1 <= (c_c == 0); l1 <= c_last_c; lt1 <= c_last_c && c_last_g;
                g1 <= c_g; o1 <= ct[0]; bs1 <= cb[3:0];
                c_wa <= c_wa + 1'b1;
                if (c_last_c) begin
                    c_c <= 0;
                    if (c_last_g) begin
                        c_act <= 1'b0;
                        tb_full[ct[0]] <= 1'b0;
                        ct <= ct + 1'b1;
                    end else c_g <= c_g + 1'b1;
                end else c_c <= c_c + 1'b1;
            end
            // dia chi RAM cho chu ky phat (to hop -> dang ky tai s1)
            v2 <= v1; f2 <= f1; l2 <= l1; lt2 <= lt1; g2 <= g1; o2 <= o1;
            v3 <= v2; f3 <= f2; l3 <= l2; lt3 <= lt2; g3 <= g2; o3 <= o2;
            v4 <= v3; l4 <= l3; lt4 <= lt3; g4 <= g3; o4 <= o3;
            v5 <= 1'b0;

            // chot tich luy & xa
            if (snap) begin
                for (i = 0; i < NP*16; i = i + 1) shadow[i] <= acc[i];
                d_act <= 1'b1; d_j <= 0; d_g <= g4; d_ob <= o4; d_lt <= lt4;
            end else if (d_act) begin
                if (d_j == NP - 1) d_act <= 1'b0;
                d_j <= d_j + 1'b1;
            end
            if (snap) begin
                d_sh <= sh_rd;
                d_b  <= {b3_rd, b2_rd, b1_rd, b0_rd};
            end
            e1v <= d_act;
            e1j <= d_j[PB-1:0]; e1g <= d_g; e1o <= d_ob; e1lt <= d_act && d_lt && (d_j == NP - 1);
            for (k = 0; k < 16; k = k + 1)
                e1v_val[k] <= {{4{shadow[d_j[PB-1:0]*16+k][31]}}, shadow[d_j[PB-1:0]*16+k]}
                              + {{4{d_b[32*k+31]}}, d_b[32*k +: 32]};
            e2v <= e1v; e2j <= e1j; e2g <= e1g; e2o <= e1o; e2lt <= e1lt;
            for (k = 0; k < 16; k = k + 1) e2y[8*k +: 8] <= rq_y[k];
            if (e2lt) begin
                ob_busy[e2o] <= 1'b0;
                ob_full[e2o] <= 1'b1;
            end

            // ghi
            if (job_valid && job_ready) wj <= wj + 1'b1;
            if (rel && (wj == wt_npx)) begin
                ob_full[wt[0]] <= 1'b0;
                wt <= wt + 1'b1;
                wj <= 0;
            end
        end
    end

    // dia chi doc RAM o / trong so / bias (to hop tu bo dem phat)
    always @(*) begin
        t_raddr = {ct[0], cb[8:4]};
        w_raddr = c_wa;
        b_raddr = g4[4:0];
    end
    assign w_re = c_act & ~c_stall;
endmodule
