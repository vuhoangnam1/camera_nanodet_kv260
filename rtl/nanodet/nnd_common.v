`timescale 1ns / 1ps

// FIFO dong bo (show-ahead)
module nnd_fifo #(
    parameter DW = 32,
    parameter AW = 4
)(
    input  wire          clk,
    input  wire          rstn,
    input  wire          wr_en,
    input  wire [DW-1:0] wr_data,
    output wire          full,
    input  wire          rd_en,
    output wire [DW-1:0] rd_data,
    output wire          empty,
    output reg  [AW:0]   count
);
    reg [DW-1:0] mem [0:(1<<AW)-1];
    reg [AW-1:0] wp, rp;
    assign full    = (count == (1 << AW));
    assign empty   = (count == 0);
    assign rd_data = mem[rp];
    wire do_wr = wr_en & ~full;
    wire do_rd = rd_en & ~empty;
    always @(posedge clk) begin
        if (do_wr) mem[wp] <= wr_data;
    end
    always @(posedge clk) begin
        if (!rstn) begin
            wp <= 0; rp <= 0; count <= 0;
        end else begin
            if (do_wr) wp <= wp + 1'b1;
            if (do_rd) rp <= rp + 1'b1;
            case ({do_wr, do_rd})
                2'b10: count <= count + 1'b1;
                2'b01: count <= count - 1'b1;
                default: ;
            endcase
        end
    end
endmodule

// RAM 2 cong (Block RAM), doc tre 1 chu ky
module nnd_ram_sdp #(
    parameter DW = 128,
    parameter AW = 10
)(
    input  wire          clk,
    input  wire          we,
    input  wire [AW-1:0] waddr,
    input  wire [DW-1:0] wdata,
    input  wire          re,
    input  wire [AW-1:0] raddr,
    output reg  [DW-1:0] rdata
);
    (* ram_style = "block" *) reg [DW-1:0] mem [0:(1<<AW)-1];
    always @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
    end
    always @(posedge clk) begin
        if (re) rdata <= mem[raddr];
    end
endmodule

// RAM nho (LUTRAM), doc to hop
module nnd_ram_lut #(
    parameter DW = 128,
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
    always @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
    end
    assign rdata = mem[raddr];
endmodule

// luong tu lai: dich phai co lam tron, ReLU / LeakyReLU, bao hoa INT8
module nnd_requant (
    input  wire signed [35:0] v,
    input  wire        [4:0]  sh,
    input  wire               relu,
    input  wire               leaky,     // LeakyReLU (do doc 13/128) khi relu = 1
    output wire        [7:0]  y
);
    // rnd(t, k) = (t >>> k) + bit[k-1] cua t
    wire               neg  = v[35];
    wire               lk   = relu & leaky & neg;
    wire               zero = relu & ~leaky & neg;
    wire signed [39:0] v40  = {{4{v[35]}}, v};
    wire signed [39:0] v13  = (v40 <<< 3) + (v40 <<< 2) + v40;
    wire signed [39:0] t    = lk ? v13 : v40;
    wire        [5:0]  k    = {1'b0, sh} + (lk ? 6'd7 : 6'd0);
    wire signed [39:0] s    = t >>> k;
    wire               rb   = (k == 6'd0) ? 1'b0 : t[k - 6'd1];
    wire signed [40:0] r    = {s[39], s} + {40'd0, rb};
    assign y = zero              ? 8'h00 :
               (r > 41'sd127)    ? 8'h7F :
               (r < -41'sd128)   ? 8'h80 : r[7:0];
endmodule
