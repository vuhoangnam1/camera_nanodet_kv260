`timescale 1ns / 1ps

module alarm_engine (
    input  wire         clk,
    input  wire         rstn,
    input  wire         go,              // xung: xu ly 1 khung
    input  wire         relearn,         // xung: bat dau hoc lai nen + tham chieu
    input  wire [5:0]   ndet,
    output wire [4:0]   det_idx,         // chi so doi tuong dang doc (to hop)
    input  wire [31:0]  det_box,         // {y2, x2, y1, x1}
    input  wire [31:0]  det_info,        // [7:0] khoa, [14:8] ma nhan, [15] yeu
    output wire [12:0]  frm_raddr,       // tu 32 bit cua anh thu nho (0..4799)
    input  wire [31:0]  frm_rdata,       // tre 1 chu ky
    input  wire [6:0]   dbg_row,         // doc ban do o doi (AXI, go loi)
    output wire [159:0] dbg_bits,
    input  wire [3:0]   level,
    input  wire [7:0]   learn_frames,
    input  wire [7:0]   ref_min_hits,
    input  wire [3:0]   k_on,
    input  wire [3:0]   k_off,
    input  wire [3:0]   miss_on,
    input  wire [4:0]   iou_ref16,
    input  wire [4:0]   iou_trk16,
    input  wire [7:0]   bg_thr,
    input  wire [3:0]   bg_nmin,
    input  wire         bg_persist,
    input  wire [3:0]   ovl_sh,
    input  wire [7:0]   lbl_wait,
    input  wire [6:0]   unk_code,
    output reg          busy,
    output reg          frame_done,
    output reg          learning,
    output reg          armed,
    output reg          warning,
    output reg  [6:0]   label,
    output reg  [15:0]  area,
    output wire [15:0]  thr_cells,
    output reg  [7:0]   learn_seq,
    output reg  [15:0]  frame_cnt,
    output reg  [5:0]   n_ref,
    output reg  [5:0]   n_trk
);
    localparam N = 32;
    localparam NCELL = 19200;
    assign thr_cells = (level == 4'd0) ? 16'd1 : ({12'd0, level} * 16'd1920);

    // bang tham chieu R va bang theo doi T
    reg        rv [0:N-1];  reg [7:0] rc [0:N-1];  reg [31:0] rb [0:N-1];  reg [6:0] rl [0:N-1];
    reg        rsoft [0:N-1];   // vat nen khong on dinh
    reg [7:0]  rh [0:N-1];  reg [3:0] rm [0:N-1];  reg       rs [0:N-1];   // so lan gap, so khung vang, da gap
    reg        tv [0:N-1];  reg [7:0] tc [0:N-1];  reg [31:0] tb [0:N-1];  reg [6:0] tl [0:N-1];
    reg [3:0]  th [0:N-1];  reg [3:0] tm [0:N-1];  reg       tu [0:N-1];   // so lan gap, so khung vang, da cap nhat

    // don vi IoU (3 tang thanh ghi)
    reg  [31:0] ia, ib;
    reg  [4:0]  it;
    reg  [8:0]  s1_iw, s1_ih, s1_wa, s1_ha, s1_wb, s1_hb;
    reg  [4:0]  s1_t;
    reg  [17:0] s2_inter, s2_aa, s2_ab;
    reg  [4:0]  s2_t;
    wire [7:0]  ax1 = ia[7:0], ay1 = ia[15:8], ax2 = ia[23:16], ay2 = ia[31:24];
    wire [7:0]  bx1 = ib[7:0], by1 = ib[15:8], bx2 = ib[23:16], by2 = ib[31:24];
    wire [7:0]  ix1 = (ax1 > bx1) ? ax1 : bx1;
    wire [7:0]  iy1 = (ay1 > by1) ? ay1 : by1;
    wire [7:0]  ix2 = (ax2 < bx2) ? ax2 : bx2;
    wire [7:0]  iy2 = (ay2 < by2) ? ay2 : by2;
    always @(posedge clk) begin
        s1_iw <= (ix2 >= ix1) ? ({1'b0, ix2} - {1'b0, ix1} + 9'd1) : 9'd0;
        s1_ih <= (iy2 >= iy1) ? ({1'b0, iy2} - {1'b0, iy1} + 9'd1) : 9'd0;
        s1_wa <= {1'b0, ax2} - {1'b0, ax1} + 9'd1;
        s1_ha <= {1'b0, ay2} - {1'b0, ay1} + 9'd1;
        s1_wb <= {1'b0, bx2} - {1'b0, bx1} + 9'd1;
        s1_hb <= {1'b0, by2} - {1'b0, by1} + 9'd1;
        s1_t  <= it;
        s2_inter <= s1_iw * s1_ih;
        s2_aa    <= s1_wa * s1_ha;
        s2_ab    <= s1_wb * s1_hb;
        s2_t     <= s1_t;
    end
    // IoU >= t/16  <=>  16*giao >= t*(A + B - giao)
    wire [18:0] uni    = {1'b0, s2_aa} + {1'b0, s2_ab} - {1'b0, s2_inter};
    wire [23:0] lhs    = {2'b0, s2_inter, 4'b0};
    wire [23:0] rhs    = {5'd0, uni} * {19'd0, s2_t};
    wire        iou_ok = (lhs >= rhs) && (s2_inter != 18'd0);

    // dem bit 160
    function [7:0] pop160;
        input [159:0] v;
        integer q;
        begin
            pop160 = 8'd0;
            for (q = 0; q < 160; q = q + 1) pop160 = pop160 + {7'd0, v[q]};
        end
    endfunction

    // ban do o doi 160 x 120 (LUTRAM)
    (* ram_style = "distributed" *) reg [159:0] bm [0:127];
    assign dbg_bits = bm[dbg_row];

    reg  [14:0] cc;                 // o dang phat dia chi (0..19199)
    // nen: 12 bit (8.4) + 1 bit "tho" khung truoc (BRAM)
    (* ram_style = "block" *) reg [12:0] bgm [0:NCELL-1];
    reg  [12:0] bg_rd;
    reg         bg_we;
    reg  [14:0] bg_wa;
    reg  [12:0] bg_wd;
    always @(posedge clk) begin
        if (bg_we) bgm[bg_wa] <= bg_wd;
        bg_rd <= bgm[cc];               // dia chi = o dang phat (to hop) -> du lieu o chu ky sau
    end

    // may trang thai
    localparam S_IDLE = 5'd0,  S_LDET = 5'd1,  S_LC0 = 5'd2,  S_LC1 = 5'd3,  S_LC2 = 5'd4,  S_LC3 = 5'd5,
               S_LEND = 5'd6,  S_BG = 5'd7,    S_NDET = 5'd8, S_RC0 = 5'd9,  S_RC1 = 5'd10, S_RC2 = 5'd11,
               S_RC3 = 5'd12,  S_TC0 = 5'd13,  S_TC1 = 5'd14, S_TC2 = 5'd15, S_TC3 = 5'd16, S_REFP = 5'd17,
               S_TRKP = 5'd18, S_OVL = 5'd19,  S_OVLE = 5'd20, S_FIN = 5'd21, S_BGF = 5'd22, S_OVLD = 5'd23,
               S_BGF2 = 5'd24, S_BGF3 = 5'd25;
    reg  [4:0]  st;
    reg         ret_trk;            // S_OVL quay ve S_TRKP (1) hay S_REFP (0)
    reg  [5:0]  di;
    reg  [4:0]  ti;
    reg  [31:0] dbox;
    reg  [7:0]  dcls;
    reg  [6:0]  dlab;
    reg         dweak;
    reg         matched, have_free;
    reg  [4:0]  free_i;
    reg  [7:0]  lcnt;
    reg  [6:0]  best, best_last;
    reg         warn_prev;
    reg         rl_pend;
    reg  [7:0]  wcnt;
    integer k;
    assign det_idx = di[4:0];

    // dieu kien cua phan tu ti (dung chung)
    wire [4:0] rm_n = {1'b0, rm[ti]} + 5'd1;
    wire [4:0] tm_n = {1'b0, tm[ti]} + 5'd1;
    wire       ref_missing = rv[ti] && !rsoft[ti] && !rs[ti] && (rm_n >= {1'b0, miss_on});
    wire       trk_alive   = tv[ti] && (tu[ti] || (tm_n < {1'b0, k_off}));
    wire       trk_show    = trk_alive && (th[ti] >= k_on);
    wire       new_warn    = (area >= thr_cells);

    // duong ong tru nen
    reg  [7:0]  cx;                 // cot cua cc
    reg  [6:0]  cy;                 // dong cua cc
    reg         p_v;                // tang doc: du lieu hop le o chu ky nay
    reg  [14:0] p_c;
    reg  [1:0]  p_b;                // byte trong tu
    reg  [7:0]  p_x;
    reg  [6:0]  p_y;
    assign frm_raddr = cc[14:2];
    wire [7:0]  pix  = frm_rdata[8 * p_b +: 8];
    wire [11:0] pix16 = {pix, 4'b0};
    wire [11:0] bgv  = bg_rd[11:0];
    wire        bgp  = bg_rd[12];
    wire signed [13:0] dlt = $signed({2'b0, pix16}) - $signed({2'b0, bgv});
    wire [12:0] adlt = dlt[13] ? -dlt[12:0] : dlt[12:0];
    wire        raw  = (adlt > {1'b0, bg_thr, 4'b0});
    wire        chg  = bg_persist ? (raw & bgp) : raw;
    wire signed [13:0] upd = $signed({2'b0, bgv}) + (dlt >>> 2);
    reg  [159:0] racc;              // dong dang gom
    reg  [159:0] rnew, w0, w1, frow;
    reg  [6:0]   ry_new, fy;
    reg          row_rdy, f_v;
    reg  [16:0]  acc_area;
    // loc 3x3 (to hop) cho dong giua w1, tren w0, duoi rnew_in
    reg  [159:0] filt_in_below;
    reg  [159:0] filt_out;
    reg  [1:0]   vcol [0:159];
    reg  [3:0]   ssum;
    integer x;
    always @(*) begin
        for (x = 0; x < 160; x = x + 1)
            vcol[x] = {1'b0, w0[x]} + {1'b0, w1[x]} + {1'b0, filt_in_below[x]};
        for (x = 0; x < 160; x = x + 1) begin
            ssum = {2'b0, vcol[x]} + ((x > 0) ? {2'b0, vcol[x - 1]} : 4'd0) + ((x < 159) ? {2'b0, vcol[x + 1]} : 4'd0);
            filt_out[x] = w1[x] && (ssum >= bg_nmin);
        end
    end

    // chong lan hop - vung doi
    reg  [6:0]   ry, ry2;
    reg  [7:0]   rx1, rx2;
    reg  [6:0]   cand_code;
    wire [159:0] ones = {160{1'b1}};
    wire [159:0] mask = (ones << rx1) & (ones >> (8'd159 - rx2));
    reg  [159:0] mrow;
    reg          m_v;
    reg  [15:0]  ovl;
    wire [8:0]   bw = {1'b0, rx2} - {1'b0, rx1} + 9'd1;
    wire [7:0]   bh = {1'b0, ry2} - {1'b0, ry} + 8'd1;     // dung khi bat dau (ry = y1)
    reg  [16:0]  bcells;
    wire [31:0]  ovl_sc = {16'd0, ovl} << ovl_sh;

    always @(posedge clk) begin
        if (!rstn) begin
            st <= S_IDLE; busy <= 1'b0; frame_done <= 1'b0; learning <= 1'b0; armed <= 1'b0;
            warning <= 1'b0; label <= 7'd0; area <= 16'd0; learn_seq <= 8'd0; frame_cnt <= 16'd0;
            n_ref <= 6'd0; n_trk <= 6'd0; warn_prev <= 1'b0; lcnt <= 8'd0; rl_pend <= 1'b0;
            best <= 7'd0; best_last <= 7'd0; di <= 6'd0; ti <= 5'd0; ry <= 7'd0; wcnt <= 8'd0;
            bg_we <= 1'b0; p_v <= 1'b0; row_rdy <= 1'b0; f_v <= 1'b0; m_v <= 1'b0;
            for (k = 0; k < N; k = k + 1) begin
                rv[k] <= 1'b0; tv[k] <= 1'b0; rs[k] <= 1'b0; tu[k] <= 1'b0; rsoft[k] <= 1'b0;
                rh[k] <= 8'd0; rm[k] <= 4'd0; th[k] <= 4'd0; tm[k] <= 4'd0;
            end
        end else begin
            if (relearn) rl_pend <= 1'b1;
            bg_we <= 1'b0;
            // tang 2 duong ong tru nen
            if (p_v) begin
                bg_we <= 1'b1; bg_wa <= p_c;
                if (learning) begin
                    // hoc nen: khung dau lay anh, sau do trung binh truot 1/4
                    bg_wd <= {1'b0, (lcnt == 8'd0) ? pix16 : upd[11:0]};
                end else begin
                    bg_wd <= {raw, bgv};
                end
                if (p_x == 8'd159) begin
                    rnew <= {chg & ~learning, racc[158:0]};
                    ry_new <= p_y; row_rdy <= 1'b1;
                end else begin
                    racc[p_x] <= chg & ~learning;
                end
            end
            // dong vua du -> loc 3x3 cho dong truoc no
            f_v <= 1'b0;
            if (row_rdy) begin
                row_rdy <= 1'b0;
                if (ry_new != 7'd0) begin
                    frow <= filt_out; fy <= ry_new - 7'd1; f_v <= 1'b1;
                end
                w0 <= w1; w1 <= rnew;
            end
            if (f_v) begin
                bm[fy] <= frow;
                acc_area <= acc_area + {9'd0, pop160(frow)};
            end
            // dem o chong lan (tang 2)
            if (m_v) ovl <= ovl + {8'd0, pop160(mrow)};
            m_v <= 1'b0;

            case (st)
                S_IDLE: begin
                    if (rl_pend || relearn) begin
                        // bat dau hoc lai nen + tham chieu
                        rl_pend <= 1'b0;
                        learning <= 1'b1; lcnt <= 8'd0; learn_seq <= learn_seq + 1'b1;
                        warning <= 1'b0; warn_prev <= 1'b0; label <= 7'd0; area <= 16'd0;
                        for (k = 0; k < N; k = k + 1) begin rv[k] <= 1'b0; tv[k] <= 1'b0; end
                    end else if (go) begin
                        busy <= 1'b1; frame_done <= 1'b0; frame_cnt <= frame_cnt + 1'b1;
                        di <= 6'd0;
                        if (learning || armed) begin
                            if (learning) for (k = 0; k < N; k = k + 1) rs[k] <= 1'b0;
                            cc <= 15'd0; cx <= 8'd0; cy <= 7'd0; acc_area <= 17'd0;
                            w0 <= 160'd0; w1 <= 160'd0;
                            st <= S_BG;
                        end else st <= S_FIN;
                    end else if (armed && !learning) begin
                        // doi nguong giua 2 khung -> cap nhat ngay
                        warning <= new_warn;
                        warn_prev <= new_warn;
                        if (new_warn) begin
                            if (!warn_prev) begin
                                wcnt <= 8'd1;
                                label <= (best_last != 7'd0) ? best_last : ((lbl_wait <= 8'd1) ? unk_code : 7'd0);
                            end
                        end else label <= 7'd0;
                    end
                end
                // tru nen: 1 o / chu ky
                S_BG: begin
                    p_v <= 1'b1; p_c <= cc; p_b <= cc[1:0]; p_x <= cx; p_y <= cy;
                    if (cc == NCELL - 1) st <= S_BGF;
                    cc <= cc + 15'd1;
                    if (cx == 8'd159) begin cx <= 8'd0; cy <= cy + 7'd1; end
                    else cx <= cx + 8'd1;
                end
                S_BGF: begin            // xa duong ong: o cuoi -> row_rdy -> f_v
                    p_v <= 1'b0;
                    if (!p_v && !row_rdy && !f_v) st <= S_BGF2;
                end
                S_BGF2: begin           // dong 119: duoi = 0
                    frow <= filt_out; fy <= 7'd119; f_v <= 1'b1;
                    st <= S_BGF3;
                end
                S_BGF3: begin
                    if (!f_v) begin
                        if (learning) begin
                            area <= 16'd0;
                            st <= S_LDET;
                        end else begin
                            area <= acc_area[15:0];
                            for (k = 0; k < N; k = k + 1) begin rs[k] <= 1'b0; tu[k] <= 1'b0; end
                            best <= 7'd0;
                            st <= S_NDET;
                        end
                    end
                end
                // hoc tham chieu
                S_LDET: begin
                    if (di == ndet) st <= S_LEND;
                    else begin
                        dbox <= det_box; dcls <= det_info[7:0]; dlab <= det_info[14:8]; dweak <= det_info[15];
                        ti <= 5'd0; have_free <= 1'b0; st <= S_LC0;
                    end
                end
                S_LC0: begin ia <= dbox; ib <= rb[ti]; it <= iou_ref16; st <= S_LC1; end
                S_LC1: st <= S_LC2;
                S_LC2: st <= S_LC3;
                S_LC3: begin
                    if (rv[ti] && !rs[ti] && rc[ti] == dcls && iou_ok) begin
                        rs[ti] <= 1'b1; rb[ti] <= dbox;
                        if (rh[ti] != 8'hFF) rh[ti] <= rh[ti] + 1'b1;
                        di <= di + 1'b1; st <= S_LDET;
                    end else begin
                        if (!rv[ti] && !have_free) begin have_free <= 1'b1; free_i <= ti; end
                        if (ti == N - 1) begin
                            // khi hoc: doi tuong yeu cung tao tham chieu
                            if (have_free) begin
                                rv[free_i] <= 1'b1; rc[free_i] <= dcls; rb[free_i] <= dbox; rl[free_i] <= dlab;
                                rh[free_i] <= 8'd1; rs[free_i] <= 1'b1;
                            end else if (!rv[ti]) begin
                                rv[ti] <= 1'b1; rc[ti] <= dcls; rb[ti] <= dbox; rl[ti] <= dlab;
                                rh[ti] <= 8'd1; rs[ti] <= 1'b1;
                            end
                            di <= di + 1'b1; st <= S_LDET;
                        end else begin
                            ti <= ti + 1'b1; st <= S_LC0;
                        end
                    end
                end
                S_LEND: begin
                    if (lcnt + 8'd1 >= learn_frames) begin
                        for (k = 0; k < N; k = k + 1) begin
                            rsoft[k] <= (rh[k] < ref_min_hits);   // khong xoa: van dung de bo qua
                            rm[k] <= 4'd0; tv[k] <= 1'b0;
                        end
                        learning <= 1'b0; armed <= 1'b1; lcnt <= 8'd0;
                    end else lcnt <= lcnt + 8'd1;
                    area <= 16'd0; best <= 7'd0;
                    st <= S_FIN;
                end
                // khung binh thuong
                S_NDET: begin
                    if (di == ndet) begin ti <= 5'd0; st <= S_REFP; end
                    else begin
                        dbox <= det_box; dcls <= det_info[7:0]; dlab <= det_info[14:8]; dweak <= det_info[15];
                        ti <= 5'd0; matched <= 1'b0; st <= S_RC0;
                    end
                end
                // doi chieu voi bang tham chieu
                S_RC0: begin ia <= dbox; ib <= rb[ti]; it <= iou_ref16; st <= S_RC1; end
                S_RC1: st <= S_RC2;
                S_RC2: st <= S_RC3;
                S_RC3: begin
                    if (rv[ti] && rc[ti] == dcls && iou_ok) begin
                        rs[ti] <= 1'b1; matched <= 1'b1;
                    end
                    if (ti == N - 1) begin
                        if (matched || (rv[ti] && rc[ti] == dcls && iou_ok)) begin
                            di <= di + 1'b1; st <= S_NDET;                // thuoc nen
                        end else begin
                            ti <= 5'd0; have_free <= 1'b0; st <= S_TC0;   // vat la -> theo doi
                        end
                    end else begin
                        ti <= ti + 1'b1; st <= S_RC0;
                    end
                end
                // doi chieu voi bang theo doi
                S_TC0: begin ia <= dbox; ib <= tb[ti]; it <= iou_trk16; st <= S_TC1; end
                S_TC1: st <= S_TC2;
                S_TC2: st <= S_TC3;
                S_TC3: begin
                    if (tv[ti] && !tu[ti] && tc[ti] == dcls && iou_ok) begin
                        tb[ti] <= dbox; tl[ti] <= dlab; tu[ti] <= 1'b1; tm[ti] <= 4'd0;
                        // manh: +1; yeu: giu song, chua xac nhan thi dem lai
                        if (!dweak) begin
                            if (th[ti] != 4'hF) th[ti] <= th[ti] + 4'd1;
                        end else if (th[ti] < k_on) th[ti] <= 4'd0;
                        di <= di + 1'b1; st <= S_NDET;
                    end else begin
                        if (!tv[ti] && !have_free) begin have_free <= 1'b1; free_i <= ti; end
                        if (ti == N - 1) begin
                            // doi tuong yeu khong tao vat moi
                            if (!dweak && have_free) begin
                                tv[free_i] <= 1'b1; tc[free_i] <= dcls; tl[free_i] <= dlab; tb[free_i] <= dbox;
                                th[free_i] <= 4'd1; tm[free_i] <= 4'd0; tu[free_i] <= 1'b1;
                            end else if (!dweak && !tv[ti]) begin
                                tv[ti] <= 1'b1; tc[ti] <= dcls; tl[ti] <= dlab; tb[ti] <= dbox;
                                th[ti] <= 4'd1; tm[ti] <= 4'd0; tu[ti] <= 1'b1;
                            end
                            di <= di + 1'b1; st <= S_NDET;
                        end else begin
                            ti <= ti + 1'b1; st <= S_TC0;
                        end
                    end
                end
                // vat nen on dinh bi mat / bi doi cho -> ung vien
                S_REFP: begin
                    if (rv[ti]) begin
                        if (rs[ti]) rm[ti] <= 4'd0;
                        else if (rm[ti] != 4'hF) rm[ti] <= rm[ti] + 4'd1;
                    end
                    if (ref_missing) begin
                        rx1 <= rb[ti][7:0]; ry <= rb[ti][14:8]; rx2 <= rb[ti][23:16]; ry2 <= rb[ti][30:24];
                        cand_code <= rl[ti]; ret_trk <= 1'b0; st <= S_OVLD;
                    end else if (ti == N - 1) begin
                        ti <= 5'd0; st <= S_TRKP;
                    end else ti <= ti + 1'b1;
                end
                // vat moi da xac nhan -> ung vien
                S_TRKP: begin
                    if (tv[ti] && !tu[ti]) begin
                        if (tm_n >= {1'b0, k_off}) tv[ti] <= 1'b0;
                        else tm[ti] <= tm[ti] + 4'd1;
                    end
                    if (trk_show) begin
                        rx1 <= tb[ti][7:0]; ry <= tb[ti][14:8]; rx2 <= tb[ti][23:16]; ry2 <= tb[ti][30:24];
                        cand_code <= tl[ti]; ret_trk <= 1'b1; st <= S_OVLD;
                    end else if (ti == N - 1) begin
                        st <= S_FIN;
                    end else ti <= ti + 1'b1;
                end
                // dem so o doi trong hop ung vien, moi chu ky 1 dong
                S_OVLD: begin
                    bcells <= {8'd0, bw} * {9'd0, bh};
                    ovl <= 16'd0;
                    st <= S_OVL;
                end
                S_OVL: begin
                    mrow <= bm[ry] & mask; m_v <= 1'b1;
                    if (ry >= ry2) st <= S_OVLE;
                    else ry <= ry + 7'd1;
                end
                S_OVLE: begin
                    if (!m_v) begin     // dong cuoi da cong xong
                        if (ovl != 16'd0 && ovl_sc >= {15'd0, bcells} && cand_code != 7'd0 &&
                            (best == 7'd0 || cand_code < best))
                            best <= cand_code;
                        if (ti == N - 1) begin
                            if (ret_trk) st <= S_FIN;
                            else begin ti <= 5'd0; st <= S_TRKP; end
                        end else begin
                            ti <= ti + 1'b1;
                            st <= ret_trk ? S_TRKP : S_REFP;
                        end
                    end
                end
                S_FIN: begin
                    if (armed && !learning) begin
                        warning   <= new_warn;
                        warn_prev <= new_warn;
                        if (new_warn) begin
                            if (!warn_prev) begin
                                wcnt <= 8'd1;
                                label <= (best != 7'd0) ? best : ((lbl_wait <= 8'd1) ? unk_code : 7'd0);
                            end else if (best != 7'd0 && (label == 7'd0 || best < label)) begin
                                label <= best;               // co ten / ten uu tien cao hon
                            end else if (label == 7'd0) begin
                                if (wcnt + 8'd1 >= lbl_wait) label <= unk_code;
                                if (wcnt != 8'hFF) wcnt <= wcnt + 8'd1;
                            end
                        end else label <= 7'd0;
                    end else begin
                        warning <= 1'b0; warn_prev <= 1'b0; label <= 7'd0;
                    end
                    best_last <= best;
                    busy <= 1'b0; frame_done <= 1'b1;
                    st <= S_IDLE;
                end
                default: st <= S_IDLE;
            endcase
            n_ref <= cnt_r;
            n_trk <= cnt_t;
        end
    end

    // dong duoi cua bo loc: dong vua du (row_rdy) hoac 0 (dong cuoi)
    always @(*) filt_in_below = (st == S_BGF2) ? 160'd0 : rnew;

    reg [5:0] cnt_r, cnt_t;
    integer m;
    always @(*) begin
        cnt_r = 6'd0; cnt_t = 6'd0;
        for (m = 0; m < N; m = m + 1) begin
            cnt_r = cnt_r + {5'd0, rv[m]};
            cnt_t = cnt_t + {5'd0, tv[m]};
        end
    end
endmodule
