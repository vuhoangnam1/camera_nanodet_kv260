`timescale 1ns / 1ps

module nnd_linrd (
    input  wire        clk,
    input  wire        rstn,
    input  wire        start,
    input  wire [31:0] addr,          // can le 16 byte
    input  wire [19:0] nbeats,
    output wire        busy,
    output wire        req_valid,
    input  wire        req_ready,
    output wire [31:0] req_addr,
    output wire [8:0]  req_len
);
    reg [31:0] a;
    reg [19:0] left;
    wire [8:0] to4k = 9'd256 - {1'b0, a[11:4]};          // so beat den ranh gioi 4 KB
    wire [19:0] lim = (to4k < 9'd256) ? {11'd0, to4k} : 20'd256;
    wire [19:0] len = (left < lim) ? left : lim;
    assign busy      = (left != 0);
    assign req_valid = (left != 0);
    assign req_addr  = a;
    assign req_len   = len[8:0];
    always @(posedge clk) begin
        if (!rstn) begin
            a <= 0; left <= 0;
        end else if (start) begin
            a <= addr; left <= nbeats;
        end else if (req_valid && req_ready) begin
            a <= a + {len[15:0], 4'd0};
            left <= left - len;
        end
    end
endmodule
