`timescale 1ns / 1ps

module alarm_core_top #(
    parameter CLK_HZ        = 100000000,
    parameter DEB_MS        = 20,
    parameter HOLD_MS       = 1500,
    parameter LEARN_SHOW_MS = 2000,
    parameter BLINK_HZ      = 4
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi, ASSOCIATED_RESET aresetn" *)
    input  wire        aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        aresetn,
    input  wire [15:0] s_axi_awaddr,
    input  wire [2:0]  s_axi_awprot,
    input  wire        s_axi_awvalid,
    output wire        s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output wire        s_axi_wready,
    output wire [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire [15:0] s_axi_araddr,
    input  wire [2:0]  s_axi_arprot,
    input  wire        s_axi_arvalid,
    output wire        s_axi_arready,
    output reg  [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,
    input  wire        key_inc,
    input  wire        key_dec,
    output reg         led_out
);
    wire clk = aclk, rstn = aresetn;

    // nut nhan
    wire [3:0] level;
    wire       btn_relearn, inc_p, dec_p, combo;
    alarm_button #(.CLK_HZ(CLK_HZ), .DEB_MS(DEB_MS), .HOLD_MS(HOLD_MS)) u_btn (
        .clk(clk), .rstn(rstn), .key_inc_n(key_inc), .key_dec_n(key_dec),
        .level(level), .relearn(btn_relearn), .inc_pressed(inc_p), .dec_pressed(dec_p), .combo(combo));

    // ghi thanh ghi / bo nho
    reg         r_go, r_relearn;
    reg  [5:0]  r_ndet;
    reg  [31:0] r_cfg0, r_cfg1, r_cfg2, r_cfg3;
    wire wr_go = s_axi_awvalid & s_axi_wvalid & ~s_axi_bvalid;
    assign s_axi_awready = wr_go;
    assign s_axi_wready  = wr_go;
    assign s_axi_bresp   = 2'b00;
    wire det_we_e = wr_go && s_axi_awaddr[15:8] == 8'h01 && !s_axi_awaddr[2];
    wire det_we_o = wr_go && s_axi_awaddr[15:8] == 8'h01 &&  s_axi_awaddr[2];
    wire [4:0] det_waddr = s_axi_awaddr[7:3];
    wire [4:0] det_raddr;
    wire [31:0] det_box, det_info;
    alarm_ram #(.DW(32), .AW(5)) u_dbox (.clk(clk), .we(det_we_e), .waddr(det_waddr), .wdata(s_axi_wdata),
                                          .raddr(det_raddr), .rdata(det_box));
    alarm_ram #(.DW(32), .AW(5)) u_dinf (.clk(clk), .we(det_we_o), .waddr(det_waddr), .wdata(s_axi_wdata),
                                          .raddr(det_raddr), .rdata(det_info));

    // anh xam thu nho 160x120 (BRAM, doc tre 1 chu ky)
    wire [12:0] frm_waddr = s_axi_awaddr[14:2];
    wire        frm_we    = wr_go && s_axi_awaddr[15] && (frm_waddr < 13'd4800);
    wire [12:0] frm_raddr;
    reg  [31:0] frm_rdata;
    (* ram_style = "block" *) reg [31:0] frm [0:4799];
    always @(posedge clk) begin
        if (frm_we) frm[frm_waddr] <= s_axi_wdata;
        frm_rdata <= frm[frm_raddr];
    end

    always @(posedge clk) begin
        if (!rstn) begin
            s_axi_bvalid <= 1'b0; r_go <= 1'b0; r_relearn <= 1'b0; r_ndet <= 6'd0;
            r_cfg0 <= {4'd0, 4'd4, 4'd3, 4'd3, 8'd14, 8'd16};          // miss_on 4, k_off 3, k_on 3, min_hits 14, learn 16
            r_cfg1 <= {19'd0, 5'd5, 3'd0, 5'd8};                      // iou_trk 5/16, iou_ref 8/16
            r_cfg2 <= {8'd6, 4'd0, 4'd3, 3'd0, 1'b1, 4'd3, 8'd20};    // lbl_wait 6, ovl_sh 3, persist, nmin 3, thr 20
            r_cfg3 <= {25'd0, 7'd127};                                // unk_code 127
        end else begin
            r_go <= 1'b0; r_relearn <= 1'b0;
            if (wr_go) begin
                s_axi_bvalid <= 1'b1;
                if (s_axi_awaddr[15:8] == 8'h00) case (s_axi_awaddr[7:2])
                    6'd1: begin r_go <= s_axi_wdata[0]; r_relearn <= s_axi_wdata[1]; end
                    6'd4: r_ndet <= (s_axi_wdata[5:0] > 6'd32) ? 6'd32 : s_axi_wdata[5:0];
                    6'd5: r_cfg0 <= s_axi_wdata;
                    6'd6: r_cfg1 <= s_axi_wdata;
                    6'd8: r_cfg2 <= s_axi_wdata;
                    6'd9: r_cfg3 <= s_axi_wdata;
                    default: ;
                endcase
            end else if (s_axi_bready) s_axi_bvalid <= 1'b0;
        end
    end

    // khoi quyet dinh
    wire        busy, frame_done, learning, armed, warning;
    wire [6:0]  label;
    wire [15:0] area, thr_cells, frame_cnt;
    wire [7:0]  learn_seq;
    wire [5:0]  n_ref, n_trk;
    wire [6:0]  dbg_row = s_axi_araddr[11:5];
    wire [159:0] dbg_bits;
    alarm_engine u_eng (
        .clk(clk), .rstn(rstn), .go(r_go), .relearn(r_relearn | btn_relearn), .ndet(r_ndet),
        .det_idx(det_raddr), .det_box(det_box), .det_info(det_info),
        .frm_raddr(frm_raddr), .frm_rdata(frm_rdata), .dbg_row(dbg_row), .dbg_bits(dbg_bits),
        .level(level),
        .learn_frames(r_cfg0[7:0]), .ref_min_hits(r_cfg0[15:8]), .k_on(r_cfg0[19:16]),
        .k_off(r_cfg0[23:20]), .miss_on(r_cfg0[27:24]),
        .iou_ref16(r_cfg1[4:0]), .iou_trk16(r_cfg1[12:8]),
        .bg_thr(r_cfg2[7:0]), .bg_nmin(r_cfg2[11:8]), .bg_persist(r_cfg2[12]), .ovl_sh(r_cfg2[19:16]),
        .lbl_wait(r_cfg2[31:24]), .unk_code(r_cfg3[6:0]),
        .busy(busy), .frame_done(frame_done), .learning(learning), .armed(armed), .warning(warning),
        .label(label), .area(area), .thr_cells(thr_cells), .learn_seq(learn_seq), .frame_cnt(frame_cnt),
        .n_ref(n_ref), .n_trk(n_trk));

    // LED
    localparam integer SHOW_CYC  = CLK_HZ / 1000 * LEARN_SHOW_MS;
    localparam integer BLINK_CYC = CLK_HZ / (2 * BLINK_HZ);
    reg  [31:0] show_cnt, blink_cnt;
    reg         blink;
    wire        blink_on = learning || (show_cnt != 0);
    always @(posedge clk) begin
        if (!rstn) begin
            show_cnt <= 0; blink_cnt <= 0; blink <= 1'b0; led_out <= 1'b0;
        end else begin
            if (learning) show_cnt <= SHOW_CYC;
            else if (show_cnt != 0) show_cnt <= show_cnt - 1'b1;
            if (blink_on) begin
                if (blink_cnt >= BLINK_CYC - 1) begin blink_cnt <= 0; blink <= ~blink; end
                else blink_cnt <= blink_cnt + 1'b1;
            end else begin
                blink_cnt <= 0; blink <= 1'b1;
            end
            led_out <= blink_on ? blink : warning;
        end
    end

    // doc thanh ghi
    assign s_axi_arready = ~s_axi_rvalid;
    assign s_axi_rresp   = 2'b00;
    reg [31:0] bm_word;
    always @(*) begin
        case (s_axi_araddr[4:2])
            3'd0: bm_word = dbg_bits[31:0];
            3'd1: bm_word = dbg_bits[63:32];
            3'd2: bm_word = dbg_bits[95:64];
            3'd3: bm_word = dbg_bits[127:96];
            3'd4: bm_word = dbg_bits[159:128];
            default: bm_word = 32'd0;
        endcase
    end
    always @(posedge clk) begin
        if (!rstn) begin
            s_axi_rvalid <= 1'b0; s_axi_rdata <= 32'd0;
        end else begin
            if (s_axi_arvalid && !s_axi_rvalid) begin
                s_axi_rvalid <= 1'b1;
                if (s_axi_araddr[15:12] == 4'h1)
                    s_axi_rdata <= (s_axi_araddr[11:5] < 7'd120) ? bm_word : 32'd0;
                else if (s_axi_araddr[15:8] == 8'h00) case (s_axi_araddr[7:2])
                    6'd0:  s_axi_rdata <= 32'h414C524D;
                    6'd2:  s_axi_rdata <= {1'b0, label, 3'd0, combo, learn_seq, level, dec_p, inc_p, armed,
                                           blink_on, learning, warning, frame_done, busy};
                    6'd3:  s_axi_rdata <= {thr_cells, area};
                    6'd4:  s_axi_rdata <= {26'd0, r_ndet};
                    6'd5:  s_axi_rdata <= r_cfg0;
                    6'd6:  s_axi_rdata <= r_cfg1;
                    6'd7:  s_axi_rdata <= {frame_cnt, 2'd0, n_trk, 2'd0, n_ref};
                    6'd8:  s_axi_rdata <= r_cfg2;
                    6'd9:  s_axi_rdata <= r_cfg3;
                    6'd10: s_axi_rdata <= 32'h00020000;
                    default: s_axi_rdata <= 32'd0;
                endcase
                else s_axi_rdata <= 32'd0;
            end else if (s_axi_rready) s_axi_rvalid <= 1'b0;
        end
    end
endmodule
