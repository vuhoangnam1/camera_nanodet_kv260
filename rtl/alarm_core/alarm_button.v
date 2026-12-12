`timescale 1ns / 1ps

module alarm_button #(
    parameter CLK_HZ  = 100000000,
    parameter DEB_MS  = 20,
    parameter HOLD_MS = 1500
)(
    input  wire       clk,
    input  wire       rstn,
    input  wire       key_inc_n,
    input  wire       key_dec_n,
    output reg  [3:0] level,
    output reg        relearn,
    output wire       inc_pressed,
    output wire       dec_pressed,
    output reg        combo
);
    localparam integer DEB_CYC  = CLK_HZ / 1000 * DEB_MS;
    localparam integer HOLD_CYC = CLK_HZ / 1000 * HOLD_MS;

    reg [1:0]  si, sd;
    reg        st_i, st_d;          // muc da chong doi (1 = nha)
    reg [31:0] ci, cd;
    always @(posedge clk) begin
        if (!rstn) begin
            si <= 2'b11; sd <= 2'b11; st_i <= 1'b1; st_d <= 1'b1; ci <= 0; cd <= 0;
        end else begin
            si <= {si[0], key_inc_n};
            sd <= {sd[0], key_dec_n};
            if (si[1] != st_i) begin
                if (ci >= DEB_CYC - 1) begin st_i <= si[1]; ci <= 0; end
                else ci <= ci + 1'b1;
            end else ci <= 0;
            if (sd[1] != st_d) begin
                if (cd >= DEB_CYC - 1) begin st_d <= sd[1]; cd <= 0; end
                else cd <= cd + 1'b1;
            end else cd <= 0;
        end
    end
    assign inc_pressed = ~st_i;
    assign dec_pressed = ~st_d;

    reg        pi, pd;               // trang thai nhan chu ky truoc
    reg [3:0]  snap;
    reg [31:0] hold;
    reg        fired;
    wire       rise_i = inc_pressed & ~pi;
    wire       rise_d = dec_pressed & ~pd;
    wire       both   = inc_pressed & dec_pressed;
    always @(posedge clk) begin
        if (!rstn) begin
            level <= 4'd5; relearn <= 1'b0; pi <= 1'b0; pd <= 1'b0;
            snap <= 4'd5; hold <= 0; fired <= 1'b0; combo <= 1'b0;
        end else begin
            relearn <= 1'b0;
            pi <= inc_pressed;
            pd <= dec_pressed;
            // chup muc nguong khi bat dau nhan (tu trang thai khong nut nao)
            if (!pi && !pd && (inc_pressed || dec_pressed)) snap <= level;
            if (both) begin
                if (!combo) begin
                    combo <= 1'b1;
                    hold  <= 0;
                    // tra lai muc truoc khi de 2 nut
                    level <= (!pi && !pd) ? level : snap;
                end else if (!fired) begin
                    if (hold >= HOLD_CYC - 1) begin
                        fired   <= 1'b1;
                        relearn <= 1'b1;
                        level   <= snap;
                    end else hold <= hold + 1'b1;
                end
            end else begin
                combo <= 1'b0;
                fired <= 1'b0;
                if (rise_i && !dec_pressed && level < 4'd10) level <= level + 1'b1;
                if (rise_d && !inc_pressed && level > 4'd0)  level <= level - 1'b1;
            end
        end
    end
endmodule
