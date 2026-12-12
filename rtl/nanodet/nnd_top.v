`timescale 1ns / 1ps

module nnd_top #(
    parameter C_M_AXI_ADDR_WIDTH = 40,
    parameter NP = 32
)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi_ctrl:m_axi, ASSOCIATED_RESET aresetn" *)
    input  wire        aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        aresetn,
    (* X_INTERFACE_INFO = "xilinx.com:signal:interrupt:1.0 irq INTERRUPT" *)
    (* X_INTERFACE_PARAMETER = "SENSITIVITY LEVEL_HIGH" *)
    output wire        irq,

    // AXI4-Lite slave
    input  wire [5:0]  s_axi_ctrl_awaddr,
    input  wire [2:0]  s_axi_ctrl_awprot,
    input  wire        s_axi_ctrl_awvalid,
    output wire        s_axi_ctrl_awready,
    input  wire [31:0] s_axi_ctrl_wdata,
    input  wire [3:0]  s_axi_ctrl_wstrb,
    input  wire        s_axi_ctrl_wvalid,
    output wire        s_axi_ctrl_wready,
    output wire [1:0]  s_axi_ctrl_bresp,
    output reg         s_axi_ctrl_bvalid,
    input  wire        s_axi_ctrl_bready,
    input  wire [5:0]  s_axi_ctrl_araddr,
    input  wire [2:0]  s_axi_ctrl_arprot,
    input  wire        s_axi_ctrl_arvalid,
    output wire        s_axi_ctrl_arready,
    output reg  [31:0] s_axi_ctrl_rdata,
    output wire [1:0]  s_axi_ctrl_rresp,
    output reg         s_axi_ctrl_rvalid,
    input  wire        s_axi_ctrl_rready,

    // AXI4 master
    output wire [C_M_AXI_ADDR_WIDTH-1:0] m_axi_awaddr,
    output wire [7:0]   m_axi_awlen,
    output wire [2:0]   m_axi_awsize,
    output wire [1:0]   m_axi_awburst,
    output wire         m_axi_awlock,
    output wire [3:0]   m_axi_awcache,
    output wire [2:0]   m_axi_awprot,
    output wire [3:0]   m_axi_awqos,
    output wire         m_axi_awvalid,
    input  wire         m_axi_awready,
    output wire [127:0] m_axi_wdata,
    output wire [15:0]  m_axi_wstrb,
    output wire         m_axi_wlast,
    output wire         m_axi_wvalid,
    input  wire         m_axi_wready,
    input  wire [1:0]   m_axi_bresp,
    input  wire         m_axi_bvalid,
    output wire         m_axi_bready,
    output wire [C_M_AXI_ADDR_WIDTH-1:0] m_axi_araddr,
    output wire [7:0]   m_axi_arlen,
    output wire [2:0]   m_axi_arsize,
    output wire [1:0]   m_axi_arburst,
    output wire         m_axi_arlock,
    output wire [3:0]   m_axi_arcache,
    output wire [2:0]   m_axi_arprot,
    output wire [3:0]   m_axi_arqos,
    output wire         m_axi_arvalid,
    input  wire         m_axi_arready,
    input  wire [127:0] m_axi_rdata,
    input  wire [1:0]   m_axi_rresp,
    input  wire         m_axi_rlast,
    input  wire         m_axi_rvalid,
    output wire         m_axi_rready
);
    wire clk  = aclk;
    wire rstn = aresetn;

    // AXI4-Lite
    reg  [31:0] r_desc_addr;
    reg  [15:0] r_desc_count;
    reg         r_start;
    wire        busy, done;
    wire [15:0] layer;
    wire [31:0] cycles;

    wire wr_go = s_axi_ctrl_awvalid & s_axi_ctrl_wvalid & ~s_axi_ctrl_bvalid;
    assign s_axi_ctrl_awready = wr_go;
    assign s_axi_ctrl_wready  = wr_go;
    assign s_axi_ctrl_bresp   = 2'b00;
    always @(posedge clk) begin
        if (!rstn) begin
            s_axi_ctrl_bvalid <= 1'b0;
            r_desc_addr <= 0; r_desc_count <= 0; r_start <= 1'b0;
        end else begin
            r_start <= 1'b0;
            if (wr_go) begin
                s_axi_ctrl_bvalid <= 1'b1;
                case (s_axi_ctrl_awaddr[5:2])
                    4'd0: if (s_axi_ctrl_wdata[0] && !busy) r_start <= 1'b1;
                    4'd2: r_desc_addr  <= s_axi_ctrl_wdata;
                    4'd3: r_desc_count <= s_axi_ctrl_wdata[15:0];
                    default: ;
                endcase
            end else if (s_axi_ctrl_bready) s_axi_ctrl_bvalid <= 1'b0;
        end
    end
    assign s_axi_ctrl_arready = ~s_axi_ctrl_rvalid;
    assign s_axi_ctrl_rresp   = 2'b00;
    always @(posedge clk) begin
        if (!rstn) begin
            s_axi_ctrl_rvalid <= 1'b0; s_axi_ctrl_rdata <= 0;
        end else begin
            if (s_axi_ctrl_arvalid && !s_axi_ctrl_rvalid) begin
                s_axi_ctrl_rvalid <= 1'b1;
                case (s_axi_ctrl_araddr[5:2])
                    4'd1: s_axi_ctrl_rdata <= {30'd0, done, busy};
                    4'd2: s_axi_ctrl_rdata <= r_desc_addr;
                    4'd3: s_axi_ctrl_rdata <= {16'd0, r_desc_count};
                    4'd4: s_axi_ctrl_rdata <= cycles;
                    4'd5: s_axi_ctrl_rdata <= {16'd0, layer};
                    4'd6: s_axi_ctrl_rdata <= 32'h4E4E4131;
                    4'd7: s_axi_ctrl_rdata <= NP;
                    default: s_axi_ctrl_rdata <= 32'd0;
                endcase
            end else if (s_axi_ctrl_rready) s_axi_ctrl_rvalid <= 1'b0;
        end
    end
    assign irq = done;

    // sequencer
    wire         seq_rq_valid, fetching;
    wire [31:0]  seq_rq_addr;
    wire [8:0]   seq_rq_len;
    wire [1:0]   op;
    wire         pw_start, dw_start, ew_start, pw_done, dw_done, ew_done;
    wire [1023:0] d;
    wire         rq_ready, rd_valid;
    wire [127:0] rd_data;
    wire         wr_idle;
    nnd_seq u_seq (
        .clk(clk), .rstn(rstn), .start(r_start), .desc_addr(r_desc_addr), .desc_count(r_desc_count),
        .busy(busy), .done(done), .layer(layer), .cycles(cycles),
        .rd_req_valid(seq_rq_valid), .rd_req_ready(rq_ready), .rd_req_addr(seq_rq_addr), .rd_req_len(seq_rq_len),
        .rd_valid(rd_valid & fetching), .rd_data(rd_data), .fetching(fetching), .wr_idle(wr_idle),
        .op(op), .pw_start(pw_start), .dw_start(dw_start), .ew_start(ew_start),
        .pw_done(pw_done), .dw_done(dw_done), .ew_done(ew_done), .d(d));

    // truong descriptor
    wire [31:0] w0 = d[32*0 +: 32], w1 = d[32*1 +: 32], w2 = d[32*2 +: 32], w3 = d[32*3 +: 32];
    wire [31:0] w4 = d[32*4 +: 32], w5 = d[32*5 +: 32], w6 = d[32*6 +: 32], w7 = d[32*7 +: 32];
    wire [31:0] w8 = d[32*8 +: 32], w9 = d[32*9 +: 32], w10 = d[32*10 +: 32], w11 = d[32*11 +: 32];
    wire [31:0] w12 = d[32*12 +: 32], w13 = d[32*13 +: 32], w14 = d[32*14 +: 32];
    wire        f_relu = w0[4], f_max = w0[5], f_up = w0[6], f_hasb = w0[7];
    wire        f_leaky = w0[14];
    wire [3:0]  f_k = w0[11:8];
    wire [1:0]  f_s = w0[13:12];
    wire [15:0] in_w = w1[15:0], in_h = w1[31:16], out_w = w2[15:0], out_h = w2[31:16];
    wire [15:0] c_in = w3[15:0], c_out = w3[31:16];
    reg  [31:0] npix_in;
    always @(posedge clk) npix_in <= in_w * in_h;

    // engines
    wire         pw_rq_v, dw_rq_v, ew_rq_v;
    wire [31:0]  pw_rq_a, dw_rq_a, ew_rq_a;
    wire [8:0]   pw_rq_l, dw_rq_l, ew_rq_l;
    wire         pw_rdy, dw_rdy, ew_rdy;
    wire         pw_awv, dw_awv, ew_awv;
    wire [31:0]  pw_awa, dw_awa, ew_awa;
    wire [8:0]   pw_awl, dw_awl, ew_awl;
    wire         pw_wv, dw_wv, ew_wv;
    wire [127:0] pw_wd, dw_wd, ew_wd;
    wire [15:0]  pw_ws, dw_ws, ew_ws;
    wire         aw_rdy, w_rdy;
    wire         sel_pw = !fetching && (op == 2'd0);
    wire         sel_dw = !fetching && (op == 2'd1);
    wire         sel_ew = !fetching && op[1];

    nnd_pw #(.NP(NP)) u_pw (
        .clk(clk), .rstn(rstn), .start(pw_start), .done(pw_done),
        .cin(c_in), .cout(c_out), .npix(npix_in),
        .a_base(w4), .a_lg(w5[3:0]), .a_off(w6[15:0]),
        .o_base(w10), .o_lg(w11[3:0]), .o_off(w12[15:0]), .o_step(w12[17:16]),
        .w_base(w13), .relu(f_relu), .leaky(f_leaky),
        .rd_req_valid(pw_rq_v), .rd_req_ready(rq_ready & sel_pw), .rd_req_addr(pw_rq_a), .rd_req_len(pw_rq_l),
        .rd_valid(rd_valid & sel_pw), .rd_ready(pw_rdy), .rd_data(rd_data),
        .aw_valid(pw_awv), .aw_ready(aw_rdy & sel_pw), .aw_addr(pw_awa), .aw_len(pw_awl),
        .w_valid(pw_wv), .w_ready(w_rdy & sel_pw), .w_data(pw_wd), .w_strb(pw_ws));

    nnd_dw u_dw (
        .clk(clk), .rstn(rstn), .start(dw_start), .done(dw_done),
        .cnum(c_in), .in_w(in_w), .in_h(in_h), .out_w(out_w), .out_h(out_h),
        .ksz(f_k), .strd(f_s), .maxmode(f_max),
        .a_base(w4), .a_lg(w5[3:0]), .a_off(w6[15:0]),
        .o_base(w10), .o_lg(w11[3:0]), .o_off(w12[15:0]), .o_step(w12[17:16]),
        .w_base(w13), .relu(f_relu), .leaky(f_leaky),
        .rd_req_valid(dw_rq_v), .rd_req_ready(rq_ready & sel_dw), .rd_req_addr(dw_rq_a), .rd_req_len(dw_rq_l),
        .rd_valid(rd_valid & sel_dw), .rd_ready(dw_rdy), .rd_data(rd_data),
        .aw_valid(dw_awv), .aw_ready(aw_rdy & sel_dw), .aw_addr(dw_awa), .aw_len(dw_awl),
        .w_valid(dw_wv), .w_ready(w_rdy & sel_dw), .w_data(dw_wd), .w_strb(dw_ws));

    nnd_ew u_ew (
        .clk(clk), .rstn(rstn), .start(ew_start), .done(ew_done),
        .cnum(c_in), .in_w(in_w), .out_w(out_w), .out_h(out_h), .up(f_up), .has_b(f_hasb),
        .a_base(w4), .a_lg(w5[3:0]), .a_off(w6[15:0]),
        .b_base(w7), .b_lg(w8[3:0]), .b_off(w9[15:0]),
        .o_base(w10), .o_lg(w11[3:0]), .o_off(w12[15:0]), .o_step(w12[17:16]),
        .sh_a(w14[4:0]), .sh_b(w14[12:8]), .sh_o(w14[20:16]), .relu(f_relu), .leaky(f_leaky),
        .rd_req_valid(ew_rq_v), .rd_req_ready(rq_ready & sel_ew), .rd_req_addr(ew_rq_a), .rd_req_len(ew_rq_l),
        .rd_valid(rd_valid & sel_ew), .rd_ready(ew_rdy), .rd_data(rd_data),
        .aw_valid(ew_awv), .aw_ready(aw_rdy & sel_ew), .aw_addr(ew_awa), .aw_len(ew_awl),
        .w_valid(ew_wv), .w_ready(w_rdy & sel_ew), .w_data(ew_wd), .w_strb(ew_ws));

    // chon nguon doc / ghi
    wire        rq_valid = fetching ? seq_rq_valid : sel_pw ? pw_rq_v : sel_dw ? dw_rq_v : ew_rq_v;
    wire [31:0] rq_addr  = fetching ? seq_rq_addr  : sel_pw ? pw_rq_a : sel_dw ? dw_rq_a : ew_rq_a;
    wire [8:0]  rq_len   = fetching ? seq_rq_len   : sel_pw ? pw_rq_l : sel_dw ? dw_rq_l : ew_rq_l;
    wire        rd_ready = fetching ? 1'b1 : sel_pw ? pw_rdy : sel_dw ? dw_rdy : ew_rdy;

    nnd_axi_rd #(.ADDR_W(C_M_AXI_ADDR_WIDTH)) u_rd (
        .clk(clk), .rstn(rstn),
        .req_valid(rq_valid), .req_ready(rq_ready), .req_addr(rq_addr), .req_len(rq_len),
        .dout_valid(rd_valid), .dout_ready(rd_ready), .dout_data(rd_data),
        .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen), .m_axi_arsize(m_axi_arsize),
        .m_axi_arburst(m_axi_arburst), .m_axi_arcache(m_axi_arcache), .m_axi_arprot(m_axi_arprot),
        .m_axi_arvalid(m_axi_arvalid), .m_axi_arready(m_axi_arready),
        .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp), .m_axi_rlast(m_axi_rlast),
        .m_axi_rvalid(m_axi_rvalid), .m_axi_rready(m_axi_rready));

    wire        awv = sel_pw ? pw_awv : sel_dw ? dw_awv : sel_ew ? ew_awv : 1'b0;
    wire [31:0] awa = sel_pw ? pw_awa : sel_dw ? dw_awa : ew_awa;
    wire [8:0]  awl = sel_pw ? pw_awl : sel_dw ? dw_awl : ew_awl;
    wire        wv  = sel_pw ? pw_wv : sel_dw ? dw_wv : sel_ew ? ew_wv : 1'b0;
    wire [127:0] wd = sel_pw ? pw_wd : sel_dw ? dw_wd : ew_wd;
    wire [15:0] ws  = sel_pw ? pw_ws : sel_dw ? dw_ws : ew_ws;

    nnd_axi_wr #(.ADDR_W(C_M_AXI_ADDR_WIDTH)) u_wr (
        .clk(clk), .rstn(rstn),
        .aw_req_valid(awv), .aw_req_ready(aw_rdy), .aw_req_addr(awa), .aw_req_len(awl),
        .w_valid(wv), .w_ready(w_rdy), .w_data(wd), .w_strb(ws), .idle(wr_idle),
        .m_axi_awaddr(m_axi_awaddr), .m_axi_awlen(m_axi_awlen), .m_axi_awsize(m_axi_awsize),
        .m_axi_awburst(m_axi_awburst), .m_axi_awcache(m_axi_awcache), .m_axi_awprot(m_axi_awprot),
        .m_axi_awvalid(m_axi_awvalid), .m_axi_awready(m_axi_awready),
        .m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb), .m_axi_wlast(m_axi_wlast),
        .m_axi_wvalid(m_axi_wvalid), .m_axi_wready(m_axi_wready),
        .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid), .m_axi_bready(m_axi_bready));

    assign m_axi_awlock = 1'b0;
    assign m_axi_awqos  = 4'd0;
    assign m_axi_arlock = 1'b0;
    assign m_axi_arqos  = 4'd0;
endmodule
