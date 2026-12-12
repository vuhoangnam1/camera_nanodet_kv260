`timescale 1ns / 1ps

module alarm_ram #(
    parameter DW = 32,
    parameter AW = 5
)(
    input  wire          clk,
    input  wire          we,
    input  wire [AW-1:0] waddr,
    input  wire [DW-1:0] wdata,
    input  wire [AW-1:0] raddr,
    output wire [DW-1:0] rdata
);
    (* ram_style = "distributed" *) reg [DW-1:0] mem [0:(1<<AW)-1];
    always @(posedge clk) if (we) mem[waddr] <= wdata;
    assign rdata = mem[raddr];
endmodule
