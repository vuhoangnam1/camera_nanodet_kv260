`timescale 1ns / 1ps
module tb_alarm_scenarios;
    localparam CLK_HZ = 10000;
`ifdef FILTER
    localparam NMIN = 3, PERSIST = 1;
`else
    localparam NMIN = 1, PERSIST = 0;          
`endif
    localparam LEARN = 8;                       
    reg clk = 0, rstn = 0;
    always #5 clk = ~clk;

    reg  [15:0] awaddr = 0; reg awvalid = 0; wire awready;
    reg  [31:0] wdata = 0;  reg wvalid = 0;  wire wready;
    wire [1:0]  bresp;  wire bvalid; reg bready = 0;
    reg  [15:0] araddr = 0; reg arvalid = 0; wire arready;
    wire [31:0] rdata;  wire [1:0] rresp; wire rvalid; reg rready = 0;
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
    reg [31:0] st, ar, v32, cn;
    reg [15:0] cnt0;

    // AXI-Lite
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
    // cau hinh AlarmCore.configure()
    task configure;
        begin
            wr(16'h0014, LEARN | (7 << 8) | (3 << 16) | (3 << 20) | (4 << 24));
            wr(16'h0018, 8 | (5 << 8));
            wr(16'h0020, 20 | (NMIN << 8) | (PERSIST << 12) | (3 << 16) | (6 << 24));
            wr(16'h0024, 127);
        end
    endtask

    // canh (o khoi 4x4)
    // nen: 0 = phang (xam bg), 1 = roi ram (ban co 1 px + soc 2 px + o vuong 16x16, lay trung binh 4x4)
    integer bgtype = 0, bgval = 60;
    integer nobj = 0;
    integer ox0 [0:15], ox1 [0:15], oy0 [0:15], oy1 [0:15], ov [0:15];
    reg [7:0] cbg [0:19199];
    reg [31:0] img [0:4799];
    task clr; begin nobj = 0; end endtask
    task rect(input integer bx0, input integer bx1, input integer by0, input integer by1, input integer v);
        begin ox0[nobj] = bx0; ox1[nobj] = bx1; oy0[nobj] = by0; oy1[nobj] = by1; ov[nobj] = v; nobj = nobj + 1; end
    endtask
    function [7:0] tex_pixel(input integer row, input integer col);   // y het complex_scene_tb cu
        integer bx, by, h;
        begin
            if (col < 213) tex_pixel = ((row + col) % 2) ? 8'd210 : 8'd35;
            else if (col < 426) tex_pixel = (((col / 2) % 2) == 0) ? 8'd190 : 8'd55;
            else begin
                bx = col / 16; by = row / 16; h = (bx * 37 + by * 91) % 200;
                tex_pixel = 8'd30 + h;
            end
        end
    endfunction
    task make_complex_bg;
        integer x, y, i, j, s;
        begin
            for (y = 0; y < 120; y = y + 1)
                for (x = 0; x < 160; x = x + 1) begin
                    s = 0;
                    for (j = 0; j < 4; j = j + 1) for (i = 0; i < 4; i = i + 1) s = s + tex_pixel(4 * y + j, 4 * x + i);
                    cbg[y * 160 + x] = (s + 8) / 16;          // trung binh 4x4 lam tron (nhu cv2.INTER_AREA)
                end
        end
    endtask
    task build;
        integer x, y, k, v;
        begin
            for (y = 0; y < 120; y = y + 1)
                for (x = 0; x < 160; x = x + 1) begin
                    v = bgtype ? cbg[y * 160 + x] : bgval;
                    for (k = 0; k < nobj; k = k + 1)
                        if (x >= ox0[k] && x <= ox1[k] && y >= oy0[k] && y <= oy1[k]) v = ov[k];
                    img[(y * 160 + x) >> 2][8 * ((y * 160 + x) & 3) +: 8] = v;
                end
        end
    endtask
    integer via_axi = 0;
    task frame;                                  // 1 khung: anh -> RAM, NDET = 0, GO, cho xong
        integer i;
        begin
            build;
            if (via_axi) for (i = 0; i < 4800; i = i + 1) wr(16'h8000 + 4 * i, img[i]);
            else for (i = 0; i < 4800; i = i + 1) dut.frm[i] = img[i];
            wr(16'h0010, 0);
            rd(16'h001C, cn);                    // giong Python: nho frame_cnt truoc GO
            cnt0 = cn[31:16];
            wr(16'h0004, 32'h1);
            st = 32'h1; cn = {cnt0, 16'h0};
            while (st[0] || cn[31:16] == cnt0) begin rd(16'h0008, st); rd(16'h001C, cn); end
            rd(16'h000C, ar);
        end
    endtask
    task frames(input integer n); integer i; begin for (i = 0; i < n; i = i + 1) frame; end endtask
    // che do loc (PERSIST = 1): o phai doi 2 khung lien tiep -> dua moi canh 2 lan, cham khung thu 2
    task blank; begin clr; if (PERSIST) frame; frame; end endtask
    task one_rect(input integer bx0, input integer bx1, input integer by0, input integer by1, input integer v);
        begin clr; rect(bx0, bx1, by0, by1, v); if (PERSIST) frame; frame; end
    endtask

    // nut nhan
    task press(input integer which, input integer ms);   // 0 = tang, 1 = giam
        begin
            if (which == 0) key_inc = 0; else key_dec = 0;
            repeat (CLK_HZ / 1000 * ms) @(posedge clk);
            key_inc = 1; key_dec = 1;
            repeat (CLK_HZ / 1000 * 60) @(posedge clk);
        end
    endtask
    function [3:0] lvl(input [31:0] s); lvl = s[11:8]; endfunction
    task press_n(input integer which, input integer n); integer i; begin for (i = 0; i < n; i = i + 1) press(which, 80); end endtask

    //  ket qua
    task check(input cond, input [8*96-1:0] msg);
        begin
            tests = tests + 1;
            if (!cond) begin
                errors = errors + 1;
                $display("  [FAIL] %0s  (canh bao=%0d LED=%0d nguong=%0d0%% dien tich=%0d o)", msg, st[2], led, lvl(st), ar[15:0]);
            end else
                $display("  [PASS] %0s  (canh bao=%0d LED=%0d nguong=%0d0%% dien tich=%0d o)", msg, st[2], led, lvl(st), ar[15:0]);
        end
    endtask
    task expect_frame(input integer area, input warn, input [8*96-1:0] msg);
        begin check(ar[15:0] == area && st[2] == warn, msg); end
    endtask
    task wait_led_settle; begin repeat (CLK_HZ * 21 / 10) @(posedge clk); end endtask   // > 2 s hien "dang hoc"
    task learn_now;                                           // PS ra lenh hoc lai (nhu Python luc khoi dong); hoc canh hien tai
        begin wr(16'h0004, 32'h2); frames(LEARN); end
    endtask
    task hard_reset;
        begin
            rstn = 0; repeat (5) @(posedge clk); rstn = 1; repeat (5) @(posedge clk);
            configure;
        end
    endtask

    integer i, k, led_hi, led_lo, v;
    initial begin
        make_complex_bg;
        repeat (5) @(posedge clk); rstn = 1; repeat (5) @(posedge clk);
        configure;
        $display("Cau hinh tru nen: nguong lech 20, loc 3x3 nmin = %0d, doi 2 khung = %0d, hoc nen %0d khung",
                 NMIN, PERSIST, LEARN);

        // video_processing_top_tb
        $display("==== [video_processing_top_tb] ====");
        rd(16'h0008, st); ar = 0;
        clr; wr(16'h0004, 32'h2);
        frames(LEARN / 2);
        clr; rect(0, 159, 0, 119, 200); frame;        // thay doi 100% trong 1 khung luc dang hoc
        check(st[2] == 0 && st[3] == 1, "TEST 0: dang hoc nen -> khoa canh bao du thay doi 100%");
        clr; frames(LEARN / 2 - 1);                  // cac khung con lai: canh trong
        check(st[3] == 0 && st[2] == 0, "TEST 0: hoc xong sau 8 khung, chua canh bao");
        blank; blank;
        check(st[2] == 0 && ar[15:0] == 0, "TEST 0: sau khi hoc, canh trong -> dien tich 0");
        wait_led_settle;
        blank; blank; check(st[2] == 0 && led == 0, "TEST 1: khong thay doi -> khong canh bao, LED tat");
        press_n(1, 3); rd(16'h0008, st); check(lvl(st) == 2, "TEST 2: giam 3 lan -> nguong 20%");
        one_rect(0, 159, 0, 35, 200); expect_frame(5760, 1, "TEST 2: thay doi 30% (5760 o) >= 20% -> canh bao");
        repeat (20) @(posedge clk); check(led == 1, "TEST 2: LED sang khi canh bao");
        blank; expect_frame(0, 0, "TEST 2: khung nen -> het canh bao");
        repeat (20) @(posedge clk); check(led == 0, "TEST 2: LED tat");
        press_n(0, 3); rd(16'h0008, st); check(lvl(st) == 5, "TEST 3: tang 3 lan -> nguong 50%");
        one_rect(0, 159, 0, 71, 200); expect_frame(11520, 1, "TEST 3: thay doi 60% >= 50% -> canh bao");
        blank; expect_frame(0, 0, "TEST 3: het canh bao");
        press_n(0, 3); rd(16'h0008, st); check(lvl(st) == 8, "TEST 4: nguong 80%");
        one_rect(0, 159, 0, 107, 200); expect_frame(17280, 1, "TEST 4: thay doi 90% >= 80% -> canh bao");
        blank; expect_frame(0, 0, "TEST 4: het canh bao");
        one_rect(0, 159, 0, 59, 200); expect_frame(9600, 0, "TEST 5: nguong 80%, thay doi 50% -> KHONG canh bao");
        blank;
        press(0, 80); rd(16'h0008, st); check(lvl(st) == 9, "TEST 6: key_inc -> 90%");
        press(1, 80); rd(16'h0008, st); check(lvl(st) == 8, "TEST 7: key_dec -> 80%");
        one_rect(0, 159, 0, 107, 200); check(st[2] == 1, "TEST 8: dang canh bao truoc reset");
        hard_reset; rd(16'h0008, st); ar = 0;
        check(st[2] == 0 && led == 0 && lvl(st) == 5, "TEST 8: reset khi dang canh bao -> xoa het, nguong ve 50%");
        press_n(0, 12); rd(16'h0008, st); check(lvl(st) == 10, "TEST 9: bam tang 12 lan -> bao hoa 100%");
        press_n(1, 12); rd(16'h0008, st); check(lvl(st) == 0, "TEST 10: bam giam 12 lan -> bao hoa 0%");

        // area_accuracy_tb
        $display("==== [area_accuracy_tb] (man hinh chia 4 o, 1 o = 25%%) ====");
        hard_reset; press_n(1, 3); clr; learn_now; wait_led_settle;
        one_rect(32, 127, 41, 78, 200); expect_frame(3648, 0, "[A] 20%: khau trang 19.00% (3648 o) -> khong canh bao");
        blank;
        one_rect(0, 79, 0, 59, 200);    expect_frame(4800, 1, "[B] 20%: phu tron 1 o 25.00% (4800 o) -> canh bao");
        blank; blank; check(st[2] == 0, "[B] bo vat ra -> het canh bao");
        press(0, 80); rd(16'h0008, st); check(lvl(st) == 3, "[C] tang nguong 30%");
        one_rect(0, 79, 0, 59, 200);    expect_frame(4800, 0, "[C] 30%: 25.00% -> khong canh bao");
        blank;
        one_rect(0, 119, 0, 59, 200);   expect_frame(7200, 1, "[D] 30%: 1 o ruoi 37.50% (7200 o) -> canh bao");

        // area_moving_tb
        $display("==== [area_moving_tb] vat co san bi keo di: dien tich = vung cu + vung moi ====");
        hard_reset; press_n(1, 3);
        clr; rect(10, 69, 40, 69, 200); wr(16'h0004, 32'h2); frames(LEARN); wait_led_settle;
        one_rect(10, 69, 40, 69, 200);  expect_frame(0, 0, "[E] vat 60x30 dung yen -> khong canh bao");
        one_rect(90, 149, 40, 69, 200); expect_frame(3600, 0, "[E] keo sang B: 2 x 1800 = 3600 o (18.75%) < 20%");
        hard_reset; press_n(1, 3);
        clr; rect(10, 75, 40, 69, 200); wr(16'h0004, 32'h2); frames(LEARN); wait_led_settle;
        one_rect(10, 75, 40, 69, 200);  expect_frame(0, 0, "[F] vat 66x30 dung yen -> khong canh bao");
        one_rect(84, 149, 40, 69, 200); expect_frame(3960, 1, "[F] keo sang B: 2 x 1980 = 3960 o (20.625%) -> canh bao");

        // relearn_top_tb
        $display("==== [relearn_top_tb] giu 2 nut de hoc lai nen + LED ====");
        hard_reset;
        clr; wr(16'h0004, 32'h2);
        led_hi = 0; led_lo = 0;
        for (i = 0; i < LEARN; i = i + 1) begin
            frame; repeat (3000) begin @(posedge clk); if (led) led_hi = led_hi + 1; else led_lo = led_lo + 1; end
        end
        check(led_hi > 1000 && led_lo > 1000, "[1] bat may: LED nhap nhay trong luc hoc nen");
        wait_led_settle; blank;
        check(st[2] == 0 && led == 0, "[1] hoc xong, canh trong -> khong canh bao, LED tat han");
        for (i = 0; i < 20; i = i + 1) one_rect(0, 159, 0, 71, 200);
        repeat (20) @(posedge clk);
        check(st[2] == 1 && led == 1 && ar[15:0] == 11520, "[2] vat 60% nam yen 20 khung (nguong 50%) -> VAN bao, LED sang");
        key_inc = 0; key_dec = 0;                                     // giu dong thoi 2 nut
        led_hi = 0; led_lo = 0;
        repeat (CLK_HZ / 1000 * 1700) @(posedge clk);                // > 1.5 s
        for (i = 0; i < LEARN; i = i + 1) begin
            one_rect(0, 159, 0, 71, 200);
            repeat (3000) begin @(posedge clk); if (led) led_hi = led_hi + 1; else led_lo = led_lo + 1; end
        end
        key_inc = 1; key_dec = 1; repeat (CLK_HZ / 1000 * 60) @(posedge clk);
        check(led_hi > 1000 && led_lo > 1000, "[3] giu 2 nut: hoc lai nen, LED nhap nhay");
        for (i = 0; i < 4; i = i + 1) one_rect(0, 159, 0, 71, 200);
        rd(16'h0008, st);
        check(st[2] == 0 && st[3] == 0 && lvl(st) == 5, "[3] canh moi thanh nen goc -> het canh bao, nguong van 50%");
        blank; expect_frame(11520, 1, "[4] lay vat ra khoi nen goc moi -> bao lai (60%)");

        // complex_scene_tb
        $display("==== [complex_scene_tb] nen rat nhieu chi tiet ====");
        hard_reset; bgtype = 1;
        clr; learn_now; wait_led_settle;
        blank; expect_frame(0, 0, "[1] hoc nen roi ram, nguong mac dinh -> khong canh bao");
        press_n(0, 5);
        for (k = 10; k >= 0; k = k - 1) begin
            blank; blank; rd(16'h0008, st);
            check(st[2] == 0 && ar[15:0] == 0 && lvl(st) == k, "[2] canh khong doi -> khong canh bao o moi muc nguong 100%..0%");
            if (k > 0) press(1, 80);
        end
        press_n(0, 2);
        one_rect(40, 119, 30, 89, 255); expect_frame(4800, 1, "[3] 20%: dua vat 25% vao -> canh bao");
        blank; blank; check(st[2] == 0, "[3] bo vat ra -> het canh bao");
        hard_reset; press_n(1, 3);
        clr; rect(10, 75, 40, 69, 255); wr(16'h0004, 32'h2); frames(LEARN); wait_led_settle;
        one_rect(10, 75, 40, 69, 255);  expect_frame(0, 0, "[4] chong trom: vat co san dung yen -> khong canh bao");
        one_rect(84, 149, 40, 69, 255); expect_frame(3960, 1, "[4] keo vat sang cho khac: 20.625% -> canh bao");
        bgtype = 0;

        $display("============================================================");
        $display("TONG KET: %0d kiem tra, %0d PASS, %0d FAIL", tests, tests - errors, errors);
        if (errors == 0) $display("TB_RESULT: PASS"); else $display("TB_RESULT: FAIL");
        $finish;
    end
endmodule
