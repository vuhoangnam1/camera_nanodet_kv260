`timescale 1ns / 1ps

module axi_mem_model #(
    parameter WORDS  = 1 << 20,      // so tu 128 bit (16 MB mac dinh)
    parameter ADDR_W = 40,
    parameter SEED   = 1,
    parameter STALL  = 1             // 1: chen tre / ngat quang ngau nhien
)(
    input  wire              clk,
    input  wire              rstn,
    input  wire [ADDR_W-1:0] araddr,
    input  wire [7:0]        arlen,
    input  wire              arvalid,
    output reg               arready,
    output reg  [127:0]      rdata,
    output reg               rlast,
    output reg               rvalid,
    input  wire              rready,
    output wire [1:0]        rresp,
    input  wire [ADDR_W-1:0] awaddr,
    input  wire [7:0]        awlen,
    input  wire              awvalid,
    output reg               awready,
    input  wire [127:0]      wdata,
    input  wire [15:0]       wstrb,
    input  wire              wlast,
    input  wire              wvalid,
    output reg               wready,
    output reg               bvalid,
    input  wire              bready,
    output wire [1:0]        bresp
);
    reg [127:0] mem [0:WORDS-1];
    assign rresp = 2'b00;
    assign bresp = 2'b00;
    integer seed = SEED;
    integer errors = 0;

    // doc
    reg [31:0] arq_addr [0:255];
    reg [8:0]  arq_len  [0:255];
    integer    arq_wp, arq_rp;
    reg [31:0] r_addr;
    reg [8:0]  r_left;
    reg        r_act;
    integer    lat;
    always @(posedge clk) begin
        if (!rstn) begin
            arready <= 1'b0; rvalid <= 1'b0; rlast <= 1'b0;
            r_act = 1'b0; arq_wp = 0; arq_rp = 0; lat = 0;
        end else begin
            if (arvalid && arready) begin
                if ((araddr[11:0] + ((arlen + 1) << 4)) > 4096) begin
                    $display("[MEM] LOI: burst doc vuot 4KB addr=%h len=%0d", araddr, arlen + 1);
                    errors = errors + 1;
                end
                arq_addr[arq_wp % 256] = araddr[31:0];
                arq_len[arq_wp % 256]  = arlen + 1;
                arq_wp = arq_wp + 1;
            end
            arready <= STALL ? ($random(seed) % 4 != 0) : 1'b1;
            if (!(rvalid && !rready)) begin
                rvalid <= 1'b0;
                if (!r_act && arq_rp != arq_wp) begin
                    if (lat > 0) lat = lat - 1;
                    else begin
                        r_act  = 1'b1;
                        r_addr = arq_addr[arq_rp % 256];
                        r_left = arq_len[arq_rp % 256];
                        arq_rp = arq_rp + 1;
                        lat = STALL ? ($unsigned($random(seed)) % 12) : 0;
                    end
                end
                if (r_act && (!STALL || ($random(seed) % 5 != 0))) begin
                    rvalid <= 1'b1;
                    rdata  <= mem[r_addr[31:4]];
                    rlast  <= (r_left == 1);
                    r_addr = r_addr + 16;
                    r_left = r_left - 1;
                    if (r_left == 0) r_act = 1'b0;
                end
            end
        end
    end

    // ghi
    reg [31:0] awq_addr [0:255];
    reg [8:0]  awq_len  [0:255];
    integer    awq_wp, awq_rp;
    reg [31:0] w_addr;
    reg [8:0]  w_cnt;
    reg        w_act;
    integer    bpend;
    integer    b;
    always @(posedge clk) begin
        if (!rstn) begin
            awready <= 1'b0; wready <= 1'b0; bvalid <= 1'b0;
            w_act = 1'b0; awq_wp = 0; awq_rp = 0; bpend = 0;
        end else begin
            if (awvalid && awready) begin
                if ((awaddr[11:0] + ((awlen + 1) << 4)) > 4096) begin
                    $display("[MEM] LOI: burst ghi vuot 4KB addr=%h len=%0d", awaddr, awlen + 1);
                    errors = errors + 1;
                end
                awq_addr[awq_wp % 256] = awaddr[31:0];
                awq_len[awq_wp % 256]  = awlen + 1;
                awq_wp = awq_wp + 1;
            end
            awready <= STALL ? ($random(seed) % 3 != 0) : 1'b1;
            wready  <= STALL ? ($random(seed) % 4 != 0) : 1'b1;
            if (wvalid && wready) begin
                if (!w_act) begin
                    if (awq_rp != awq_wp) begin
                        w_act  = 1'b1;
                        w_addr = awq_addr[awq_rp % 256];
                        w_cnt  = awq_len[awq_rp % 256];
                        awq_rp = awq_rp + 1;
                    end else begin
                        $display("[MEM] LOI: W truoc AW");
                        errors = errors + 1;
                    end
                end
                if (w_act) begin
                    for (b = 0; b < 16; b = b + 1)
                        if (wstrb[b]) mem[w_addr[31:4]][8*b +: 8] = wdata[8*b +: 8];
                    if ((w_cnt == 1) != wlast) begin
                        $display("[MEM] LOI: WLAST sai vi tri addr=%h", w_addr);
                        errors = errors + 1;
                    end
                    w_addr = w_addr + 16;
                    w_cnt  = w_cnt - 1;
                    if (w_cnt == 0) begin
                        w_act = 1'b0;
                        bpend = bpend + 1;
                    end
                end
            end
            if (bvalid && bready) bvalid <= 1'b0;
            else if (!bvalid && bpend > 0 && (!STALL || ($random(seed) % 3 == 0))) begin
                bvalid <= 1'b1;
                bpend = bpend - 1;
            end
        end
    end
endmodule
