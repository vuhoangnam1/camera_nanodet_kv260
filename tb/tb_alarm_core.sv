`timescale 1ns / 1ps
module tb_alarm_core;
    localparam CLK_HZ = 10000;
    localparam HUMAN = 1, MASK = 2, BALO = 3, MUG = 4, WATCH = 5, UNK = 127, NONE = 0;
    reg clk = 0, rstn = 0;
    always #5 clk = ~clk;

    reg  [15:0] awaddr; reg awvalid; wire awready;
    reg  [31:0] wdata;  reg wvalid;  wire wready;
    wire [1:0]  bresp;  wire bvalid; reg bready;
    reg  [15:0] araddr; reg arvalid; wire arready;
    wire [31:0] rdata;  wire [1:0] rresp; wire rvalid; reg rready;
    reg  key_inc = 1, key_dec = 1;
    wire led;

    alarm_core_top #(.CLK_HZ(CLK_HZ)) dut (
        .aclk(clk), .aresetn(rstn),
        .s_axi_awaddr(awaddr), .s_axi_awprot(3'd0), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(4'hF), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready),
        .s_axi_araddr(araddr), .s_axi_arprot(3'd0), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(rready),
        .key_inc(key_inc), .key_dec(key_dec), .led_out(led));

    integer errors = 0, tests = 0;

    task wr(input [15:0] a, input [31:0] v);
        begin
            @(posedge clk);
            awaddr <= a; awvalid <= 1; wdata <= v; wvalid <= 1; bready <= 1;
            @(posedge clk);
            while (!(awready && wready)) @(posedge clk);
            awvalid <= 0; wvalid <= 0;
            while (!bvalid) @(posedge clk);
            @(posedge clk); bready <= 0;
        end
    endtask
    task rd(input [15:0] a, output [31:0] v);
        begin
            @(posedge clk);
            araddr <= a; arvalid <= 1; rready <= 1;
            @(posedge clk);
            while (!arready) @(posedge clk);
            arvalid <= 0;
            while (!rvalid) @(posedge clk);
            v = rdata;
            @(posedge clk); rready <= 0;
        end
    endtask

    //  canh: cac vat
    integer nobj;
    integer ox1 [0:15], oy1 [0:15], ox2 [0:15], oy2 [0:15], ogray [0:15], ocode [0:15];
    reg     omiss [0:15];                 // NanoDet bo sot vat nay o khung toi
    integer delta = 0, amp = 2;
    reg [31:0] seed = 32'h1234567;
    task clr; begin nobj = 0; end endtask
    // code = 0: vat CHUA train (NanoDet khong thay)
    task obj(input integer code, input integer x1, input integer y1, input integer x2, input integer y2, input integer gray);
        begin
            ox1[nobj] = x1; oy1[nobj] = y1; ox2[nobj] = x2; oy2[nobj] = y2; ogray[nobj] = gray;
            ocode[nobj] = code; omiss[nobj] = 0; nobj = nobj + 1;
        end
    endtask
    // nen co dinh: balo (da train), laptop (chua train), coc (da train)
    task background;
        begin
            obj(BALO, 10, 70, 40, 100, 200);
            obj(NONE, 120, 10, 150, 40, 180);
            obj(MUG, 100, 80, 130, 110, 220);
        end
    endtask

    function [31:0] xs32(input [31:0] s);
        reg [31:0] t;
        begin
            t = s; t = t ^ (t << 13); t = t ^ (t >> 17); t = t ^ (t << 5); xs32 = t;
        end
    endfunction
    reg [31:0] img [0:4799];
    task build;                              // canh -> img
        integer x, y, k, v;
        begin
            for (y = 0; y < 120; y = y + 1)
                for (x = 0; x < 160; x = x + 1) begin
                    v = 60;
                    for (k = 0; k < nobj; k = k + 1)
                        if (x >= ox1[k] && x <= ox2[k] && y >= oy1[k] && y <= oy2[k]) v = ogray[k];
                    v = v + delta;
                    if (amp > 0) begin seed = xs32(seed); v = v + (seed % (2 * amp + 1)) - amp; end
                    if (v < 0) v = 0;
                    if (v > 255) v = 255;
                    img[(y * 160 + x) >> 2][8 * ((y * 160 + x) & 3) +: 8] = v;
                end
        end
    endtask

    reg [31:0] st, ar;
    integer via_axi = 0;
    task frame;
        integer i, n;
        begin
            build;
            if (via_axi) for (i = 0; i < 4800; i = i + 1) wr(16'h8000 + 4 * i, img[i]);
            else for (i = 0; i < 4800; i = i + 1) dut.frm[i] = img[i];
            n = 0;
            for (i = 0; i < nobj; i = i + 1)
                if (ocode[i] != 0 && !omiss[i]) begin
                    wr(16'h0100 + 8 * n, {oy2[i][7:0], ox2[i][7:0], oy1[i][7:0], ox1[i][7:0]});
                    wr(16'h0104 + 8 * n, {16'd0, 1'b0, ocode[i][6:0], ocode[i][7:0]});
                    n = n + 1;
                end
            wr(16'h0010, n);
            wr(16'h0004, 32'h1);
            st = 0;
            while (!st[1]) rd(16'h0008, st);
            rd(16'h000C, ar);
        end
    endtask
    task frames(input integer n); integer i; begin for (i = 0; i < n; i = i + 1) frame; end endtask

    function [6:0] lab(input [31:0] s); lab = s[30:24]; endfunction
    task check(input cond, input [8*88-1:0] msg);
        begin
            tests = tests + 1;
            if (!cond) begin
                errors = errors + 1;
                $display("  [FAIL] %0s  (STATUS=%h AREA=%0d THR=%0d)", msg, st, ar[15:0], ar[31:16]);
            end else
                $display("  [PASS] %0s  (canh bao=%0d nhan=%0d dien tich=%0d / nguong %0d)", msg, st[2], lab(st), ar[15:0], ar[31:16]);
        end
    endtask

    task press(input integer which, input integer ms);   // 0 = tang, 1 = giam, 2 = ca hai
        begin
            if (which == 0 || which == 2) key_inc = 0;
            if (which == 1 || which == 2) key_dec = 0;
            repeat (CLK_HZ / 1000 * ms) @(posedge clk);
            key_inc = 1; key_dec = 1;
            repeat (CLK_HZ / 1000 * 60) @(posedge clk);
        end
    endtask
    function [3:0] lvl(input [31:0] s); lvl = s[11:8]; endfunction
    task set_level(input integer L);
        begin
            rd(16'h0008, st);
            while (lvl(st) < L) begin press(0, 80); rd(16'h0008, st); end
            while (lvl(st) > L) begin press(1, 80); rd(16'h0008, st); end
        end
    endtask
    task relearn_ps(input integer nfr);
        begin wr(16'h0004, 32'h2); frames(nfr); end
    endtask

    integer i, j, led_changes, bad;
    reg led_prev;
    reg [31:0] v32;
    initial begin
        awaddr = 0; awvalid = 0; wdata = 0; wvalid = 0; bready = 0; araddr = 0; arvalid = 0; rready = 0;
        repeat (5) @(posedge clk); rstn = 1; repeat (5) @(posedge clk);
        rd(16'h0000, st); rd(16'h0028, v32);

        // khoi dong, hoc nen (chi tao trang thai cho cac thuc nghiem sau)
        clr; background;
        wr(16'h0004, 32'h2);                     // RELEARN tu PS
        frame;
        led_changes = 0; led_prev = led;
        for (i = 0; i < 6000; i = i + 1) begin @(posedge clk); if (led != led_prev) led_changes = led_changes + 1; led_prev = led; end
        frames(15);
        rd(16'h001C, v32);
        frames(5);
        repeat (CLK_HZ * 21 / 10) @(posedge clk);

        via_axi = 1; frame; via_axi = 0;
        bad = 0;
        for (i = 0; i < 4800; i = i + 1) if (dut.frm[i] !== img[i]) bad = bad + 1;

        set_level(5);
        for (i = 0; i < 5; i = i + 1) press(0, 80);
        rd(16'h0008, st);
        press(0, 80); rd(16'h0008, st);
        for (i = 0; i < 11; i = i + 1) press(1, 80);
        rd(16'h0008, st);
        set_level(5);
        press(0, 3000); rd(16'h0008, st);

        $display("== TN6-11: vat di vao (nguong 20%%, 30%%) ==");
        set_level(2);
        clr; background; obj(NONE, 0, 0, 69, 49, 150);        // 70x50 = 3500 o < 3840
        frames(4); check(st[2] == 0 && ar[15:0] == 3500, "20%: vat < 20% -> khong canh bao (dien tich 3500)");
        clr; background; frames(2);
        clr; background; obj(MASK, 0, 0, 79, 59, 230);         // khau trang phu tron 1 o (4800)
        frame; check(st[2] == 0, "khung dau: tru nen can 2 khung lien tiep");
        frame; check(st[2] == 1 && lab(st) == 0, "khung 2: WARNING, dang nhan dien (nhan 0)");
        frame; check(st[2] == 1 && lab(st) == MASK, "khung 3: NanoDet xac nhan -> MEDICAL MASK");
        rd(16'h1000 + 32 * 30 + 4 * 2, v32);                   // dong 30, cot 64..95
        check(v32 == 32'h0000FFFF, "doc ban do o doi qua AXI: dong 30, cot 64..79 doi, 80..95 khong");
        check(led == 1, "LED sang lien tuc khi canh bao");
        frames(20); check(st[2] == 1 && lab(st) == MASK, "vat nam yen 20 khung: van canh bao MEDICAL MASK");
        clr; background;
        frame; check(st[2] == 0 && led == 0, "lay vat ra -> het canh bao ngay, LED tat");
        frames(3);
        set_level(3);
        clr; background; obj(NONE, 0, 0, 79, 59, 150);
        frames(4); check(st[2] == 0, "30%: 1 o (25%) -> khong canh bao");
        clr; background; obj(NONE, 0, 0, 119, 59, 150);        // 1,5 o = 7200
        frames(2); check(st[2] == 1 && lab(st) == 0, "30%: 1,5 o vat CHUA train -> WARNING, dang nhan dien");
        frames(5); check(st[2] == 1 && lab(st) == UNK, "sau 6 khung khong co ten -> UNIDENTIFIED");
        clr; background; frames(3);
        set_level(2);
        for (i = 10; i <= 80; i = i + 10) begin                 // vat vao tu tu tu mep phai
            clr; background; obj(NONE, 160 - i, 0, 159, 59, 150); frames(2);
            if (i == 40) check(st[2] == 0, "vao tu tu: 40 cot (2400 o) chua canh bao");
        end
        check(st[2] == 1, "vat vao tu tu den 1 o -> canh bao khi vuot 20%");
        clr; background; frames(3);

        // vat co san bi doi / lay di (chi tao trang thai nen cho cac thuc nghiem sau)
        clr; background; obj(BALO, 60, 0, 107, 43, 120);       // balo 48x44 = 2112 o (11%)
        relearn_ps(16); frames(1);
        clr; background; obj(BALO, 50, 70, 97, 113, 120);      // doi xuong duoi (khong chong)
        frames(6);
        clr; background;                                        // lay han di
        frames(5);
        set_level(1); rd(16'h0008, st); rd(16'h000C, ar);
        clr; background; obj(BALO, 60, 0, 107, 43, 120);       // tra ve dung cho cu
        frames(2);
        set_level(2);
        clr; background; obj(BALO, 0, 0, 47, 43, 120); frames(3);          // O -> A
        clr; background; obj(BALO, 52, 76, 99, 119, 120); frames(3);       // A -> B
        clr; background; obj(BALO, 60, 0, 107, 43, 120); frames(3);
        set_level(0);
        clr; obj(BALO, 10, 70, 40, 100, 200); obj(MUG, 100, 80, 130, 110, 220); obj(BALO, 60, 0, 107, 43, 120);
        frames(2);
        frames(5);
        clr; background; obj(BALO, 60, 0, 107, 43, 120); frames(2);

        for (i = 0; i < 12; i = i + 1) begin
            omiss[0] = (i % 3 == 1);                            // balo bi bo sot 1/3 so khung
            frame;
        end
        omiss[0] = 0;

        $display("== TN18-20: hoc lai bang 2 nut ==");
        set_level(5);
        clr; background; obj(BALO, 60, 0, 107, 43, 120); obj(HUMAN, 0, 0, 159, 71, 90);   // nguoi 60%
        frames(3); check(st[2] == 1 && lab(st) == HUMAN, "60% o nguong 50% -> WARNING: HUMAN");
        key_inc = 0; key_dec = 0;
        repeat (CLK_HZ * 16 / 10) @(posedge clk);
        key_inc = 1; key_dec = 1;
        repeat (CLK_HZ / 10) @(posedge clk);
        frame; check(st[3] == 1 && st[2] == 0, "giu 2 nut 1,6 s -> hoc lai, het canh bao");
        rd(16'h0008, st); check(lvl(st) == 5, "THR van 50% sau khi hoc lai");
        frames(16); check(st[3] == 0 && st[2] == 0, "nguoi tro thanh nen moi");
        clr; background; obj(BALO, 60, 0, 107, 43, 120);
        frames(6); check(st[2] == 1 && lab(st) == HUMAN, "lay nguoi ra -> WARNING: HUMAN (vat nen da train bi lay di)");
        key_inc = 0; key_dec = 0; repeat (CLK_HZ / 2) @(posedge clk); key_inc = 1; key_dec = 1;
        repeat (CLK_HZ / 10) @(posedge clk);
        frame; rd(16'h0008, st);
        check(st[3] == 0 && lvl(st) == 5 && st[2] == 1, "de 2 nut 0,5 s: khong hoc lai, THR giu nguyen, van canh bao");

        $display("== TN21-22b: doi nguong khi dang canh bao ==");
        clr; background; relearn_ps(16);
        repeat (CLK_HZ * 21 / 10) @(posedge clk);
        set_level(2);
        clr; background; obj(MUG, 0, 0, 79, 59, 160); frames(4);
        check(st[2] == 1 && lab(st) == MUG, "25% o 20% -> WARNING: MUG");
        press(0, 80); rd(16'h0008, st); rd(16'h000C, ar);
        check(st[2] == 0 && led == 0, "tang len 30% -> het canh bao ngay, LED tat");
        press(1, 80); rd(16'h0008, st); rd(16'h000C, ar);
        check(st[2] == 1 && lab(st) == MUG && led == 1, "giam ve 20% -> WARNING: MUG lai ngay");
        clr; background; obj(MUG, 0, 0, 159, 71, 160); frames(3);              // 60%
        press(0, 80); rd(16'h0008, st);
        check(st[2] == 1 && lab(st) == MUG, "60% o 20% -> tang 30%: van canh bao, ten giu nguyen");

        $display("== TN24-30: ten doi tuong ==");
        clr; background; frames(3);
        set_level(1);
        clr; background; obj(HUMAN, 20, 20, 60, 110, 90); obj(MASK, 30, 25, 45, 35, 240); frames(4);
        check(st[2] == 1 && lab(st) == HUMAN, "nguoi deo khau trang -> HUMAN (uu tien cao nhat)");
        clr; background; frames(2); check(st[2] == 0, "nguoi ra -> het canh bao");
        clr; background; obj(MASK, 40, 0, 95, 45, 240); frames(4);
        check(st[2] == 1 && lab(st) == MASK, "lan canh bao moi: khau trang -> MEDICAL MASK");
        clr; background; obj(MASK, 40, 0, 95, 45, 240); obj(WATCH, 0, 50, 30, 69, 30); frames(4);
        check(st[2] == 1 && lab(st) == MASK, "them dong ho (uu tien thap hon): giu MEDICAL MASK");
        clr; background; obj(MASK, 40, 0, 95, 45, 240); obj(WATCH, 0, 50, 30, 69, 30);
        obj(HUMAN, 100, 0, 140, 60, 90); frames(4);
        check(st[2] == 1 && lab(st) == HUMAN, "nguoi vao trong cung lan canh bao -> nang len HUMAN");
        clr; background; frames(2);
        clr; background; obj(WATCH, 0, 0, 60, 40, 30); frames(4);
        check(st[2] == 1 && lab(st) == WATCH, "dong ho -> WATCH");
        clr; background; frames(2);
        delta = 60; frames(2);
        check(st[2] == 1 && lab(st) == 0 && ar[15:0] > 18000, "bat den (toan canh sang hon) -> WARNING, dang nhan dien");
        frames(5); check(st[2] == 1 && lab(st) == UNK, "doi anh sang -> UNIDENTIFIED");
        delta = 0; frames(2); check(st[2] == 0, "tat den -> het canh bao");
        set_level(8);
        clr; background; obj(HUMAN, 140, 0, 159, 119, 90); frames(4);
        check(st[2] == 0 && lab(st) == 0, "80%: nguoi o mep -> khong ten, khong canh bao");

        $display("========================================");
        $display("TONG KET: %0d kiem tra, %0d PASS, %0d FAIL", tests, tests - errors, errors);
        if (errors == 0) $display("TB_RESULT: PASS"); else $display("TB_RESULT: FAIL");
        $finish;
    end
endmodule
