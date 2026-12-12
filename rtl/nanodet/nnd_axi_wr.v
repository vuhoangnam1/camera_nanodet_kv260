`timescale 1ns / 1ps

module nnd_axi_wr #(
    parameter ADDR_W = 40
)(
    input  wire              clk,
    input  wire              rstn,
    // yeu cau ghi
    input  wire              aw_req_valid,
    output wire              aw_req_ready,
    input  wire [31:0]       aw_req_addr,
    input  wire [8:0]        aw_req_len,
    input  wire              w_valid,
    output wire              w_ready,
    input  wire [127:0]      w_data,
    input  wire [15:0]       w_strb,
    output wire              idle,
    // AXI4 AW / W / B
    output wire [ADDR_W-1:0] m_axi_awaddr,
    output wire [7:0]        m_axi_awlen,
    output wire [2:0]        m_axi_awsize,
    output wire [1:0]        m_axi_awburst,
    output wire [3:0]        m_axi_awcache,
    output wire [2:0]        m_axi_awprot,
    output wire              m_axi_awvalid,
    input  wire              m_axi_awready,
    output wire [127:0]      m_axi_wdata,
    output wire [15:0]       m_axi_wstrb,
    output wire              m_axi_wlast,
    output wire              m_axi_wvalid,
    input  wire              m_axi_wready,
    input  wire [1:0]        m_axi_bresp,
    input  wire              m_axi_bvalid,
    output wire              m_axi_bready
);
    // AW
    wire [40:0] aq_out;
    wire        aq_empty, aq_full;
    wire        aw_hs = m_axi_awvalid & m_axi_awready;
    wire        lq_full, lq_empty;
    wire [8:0]  lq_out;
    nnd_fifo #(.DW(41), .AW(3)) u_aq (
        .clk(clk), .rstn(rstn),
        .wr_en(aw_req_valid), .wr_data({aw_req_len, aw_req_addr}), .full(aq_full),
        .rd_en(aw_hs), .rd_data(aq_out), .empty(aq_empty), .count()
    );
    assign aw_req_ready  = ~aq_full;
    assign m_axi_awvalid = ~aq_empty & ~lq_full;
    assign m_axi_awaddr  = {{(ADDR_W-32){1'b0}}, aq_out[31:0]};
    assign m_axi_awlen   = aq_out[39:32] - 8'd1;
    assign m_axi_awsize  = 3'b100;
    assign m_axi_awburst = 2'b01;
    assign m_axi_awcache = 4'b0011;
    assign m_axi_awprot  = 3'b000;

    // do dai cac burst da phat AW (cho kenh W)
    wire w_hs   = m_axi_wvalid & m_axi_wready;
    wire w_last = m_axi_wlast;
    nnd_fifo #(.DW(9), .AW(4)) u_lq (
        .clk(clk), .rstn(rstn),
        .wr_en(aw_hs), .wr_data(aq_out[40:32]), .full(lq_full),
        .rd_en(w_hs & w_last), .rd_data(lq_out), .empty(lq_empty), .count()
    );

    // W
    wire [143:0] wq_out;
    wire         wq_empty, wq_full;
    nnd_fifo #(.DW(144), .AW(4)) u_wq (
        .clk(clk), .rstn(rstn),
        .wr_en(w_valid), .wr_data({w_strb, w_data}), .full(wq_full),
        .rd_en(w_hs), .rd_data(wq_out), .empty(wq_empty), .count()
    );
    assign w_ready = ~wq_full;
    reg [8:0] wcnt;
    assign m_axi_wvalid = ~wq_empty & ~lq_empty;
    assign m_axi_wdata  = wq_out[127:0];
    assign m_axi_wstrb  = wq_out[143:128];
    assign m_axi_wlast  = (wcnt == lq_out - 9'd1);
    always @(posedge clk) begin
        if (!rstn) wcnt <= 0;
        else if (w_hs) wcnt <= w_last ? 9'd0 : wcnt + 1'b1;
    end

    // B
    reg [9:0] bpend;
    assign m_axi_bready = 1'b1;
    wire b_hs = m_axi_bvalid;
    always @(posedge clk) begin
        if (!rstn) bpend <= 0;
        else case ({aw_hs, b_hs})
            2'b10: bpend <= bpend + 1'b1;
            2'b01: bpend <= bpend - 1'b1;
            default: ;
        endcase
    end
    assign idle = aq_empty & lq_empty & wq_empty & (bpend == 0) & ~aw_req_valid & ~w_valid;
endmodule
