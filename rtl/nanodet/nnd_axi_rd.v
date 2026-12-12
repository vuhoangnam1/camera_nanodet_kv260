`timescale 1ns / 1ps

module nnd_axi_rd #(
    parameter ADDR_W  = 40,
    parameter MAX_OUT = 16
)(
    input  wire              clk,
    input  wire              rstn,
    // yeu cau doc
    input  wire              req_valid,
    output wire              req_ready,
    input  wire [31:0]       req_addr,
    input  wire [8:0]        req_len,      // 1..256 beat
    // du lieu tra ve
    output wire              dout_valid,
    input  wire              dout_ready,
    output wire [127:0]      dout_data,
    // AXI4 AR / R
    output wire [ADDR_W-1:0] m_axi_araddr,
    output wire [7:0]        m_axi_arlen,
    output wire [2:0]        m_axi_arsize,
    output wire [1:0]        m_axi_arburst,
    output wire [3:0]        m_axi_arcache,
    output wire [2:0]        m_axi_arprot,
    output wire              m_axi_arvalid,
    input  wire              m_axi_arready,
    input  wire [127:0]      m_axi_rdata,
    input  wire [1:0]        m_axi_rresp,
    input  wire              m_axi_rlast,
    input  wire              m_axi_rvalid,
    output wire              m_axi_rready
);
    wire [40:0] q_out;
    wire        q_empty, q_full;
    wire [4:0]  q_cnt;
    reg  [5:0]  outstanding;
    wire        can_issue = (outstanding < MAX_OUT);
    wire        ar_hs = m_axi_arvalid & m_axi_arready;
    wire        r_last_hs = m_axi_rvalid & m_axi_rready & m_axi_rlast;

    nnd_fifo #(.DW(41), .AW(2)) u_q (
        .clk(clk), .rstn(rstn),
        .wr_en(req_valid), .wr_data({req_len, req_addr}), .full(q_full),
        .rd_en(ar_hs), .rd_data(q_out), .empty(q_empty), .count()
    );
    assign req_ready = ~q_full;

    assign m_axi_arvalid = ~q_empty & can_issue;
    assign m_axi_araddr  = {{(ADDR_W-32){1'b0}}, q_out[31:0]};
    assign m_axi_arlen   = q_out[39:32] - 8'd1;
    assign m_axi_arsize  = 3'b100;     // 16 byte / beat
    assign m_axi_arburst = 2'b01;      // INCR
    assign m_axi_arcache = 4'b0011;
    assign m_axi_arprot  = 3'b000;

    assign dout_valid   = m_axi_rvalid;
    assign dout_data    = m_axi_rdata;
    assign m_axi_rready = dout_ready;

    always @(posedge clk) begin
        if (!rstn) outstanding <= 0;
        else case ({ar_hs, r_last_hs})
            2'b10: outstanding <= outstanding + 1'b1;
            2'b01: outstanding <= outstanding - 1'b1;
            default: ;
        endcase
    end
endmodule
