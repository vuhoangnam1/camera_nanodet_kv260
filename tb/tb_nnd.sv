`timescale 1ns / 1ps
// bo vector mac dinh khi khong truyen +plusargs
`ifndef NND_VEC
`define NND_VEC   "D:/camera_nanodet/vivado/backup/sim_vectors/unit"
`endif
`define NND_NW    24320
`define NND_BASE  32'h00040000
`define NND_DESC  32'h0009d600
`define NND_NDESC 21

module tb_nnd;
    parameter WORDS = 1 << 20;
    parameter NP    = 32;
    parameter STALL = 1;
    parameter MAXL  = 256;

    reg clk = 0, rstn = 0;
    always #5 clk = ~clk;          // 100 MHz

    // AXI-Lite
    reg  [5:0]  awaddr; reg awvalid; wire awready;
    reg  [31:0] wdata;  reg wvalid;  wire wready;
    wire [1:0]  bresp;  wire bvalid; reg bready;
    reg  [5:0]  araddr; reg arvalid; wire arready;
    wire [31:0] rdata;  wire [1:0] rresp; wire rvalid; reg rready;
    wire irq;
    // AXI4
    wire [39:0] m_awaddr, m_araddr;
    wire [7:0]  m_awlen, m_arlen;
    wire [2:0]  m_awsize, m_arsize, m_awprot, m_arprot;
    wire [1:0]  m_awburst, m_arburst, m_bresp, m_rresp;
    wire [3:0]  m_awcache, m_arcache, m_awqos, m_arqos;
    wire        m_awlock, m_arlock;
    wire        m_awvalid, m_awready, m_wlast, m_wvalid, m_wready, m_bvalid, m_bready;
    wire        m_arvalid, m_arready, m_rlast, m_rvalid, m_rready;
    wire [127:0] m_wdata, m_rdata;
    wire [15:0] m_wstrb;

    nnd_top #(.C_M_AXI_ADDR_WIDTH(40), .NP(NP)) dut (
        .aclk(clk), .aresetn(rstn), .irq(irq),
        .s_axi_ctrl_awaddr(awaddr), .s_axi_ctrl_awprot(3'd0), .s_axi_ctrl_awvalid(awvalid), .s_axi_ctrl_awready(awready),
        .s_axi_ctrl_wdata(wdata), .s_axi_ctrl_wstrb(4'hF), .s_axi_ctrl_wvalid(wvalid), .s_axi_ctrl_wready(wready),
        .s_axi_ctrl_bresp(bresp), .s_axi_ctrl_bvalid(bvalid), .s_axi_ctrl_bready(bready),
        .s_axi_ctrl_araddr(araddr), .s_axi_ctrl_arprot(3'd0), .s_axi_ctrl_arvalid(arvalid), .s_axi_ctrl_arready(arready),
        .s_axi_ctrl_rdata(rdata), .s_axi_ctrl_rresp(rresp), .s_axi_ctrl_rvalid(rvalid), .s_axi_ctrl_rready(rready),
        .m_axi_awaddr(m_awaddr), .m_axi_awlen(m_awlen), .m_axi_awsize(m_awsize), .m_axi_awburst(m_awburst),
        .m_axi_awlock(m_awlock), .m_axi_awcache(m_awcache), .m_axi_awprot(m_awprot), .m_axi_awqos(m_awqos),
        .m_axi_awvalid(m_awvalid), .m_axi_awready(m_awready),
        .m_axi_wdata(m_wdata), .m_axi_wstrb(m_wstrb), .m_axi_wlast(m_wlast), .m_axi_wvalid(m_wvalid), .m_axi_wready(m_wready),
        .m_axi_bresp(m_bresp), .m_axi_bvalid(m_bvalid), .m_axi_bready(m_bready),
        .m_axi_araddr(m_araddr), .m_axi_arlen(m_arlen), .m_axi_arsize(m_arsize), .m_axi_arburst(m_arburst),
        .m_axi_arlock(m_arlock), .m_axi_arcache(m_arcache), .m_axi_arprot(m_arprot), .m_axi_arqos(m_arqos),
        .m_axi_arvalid(m_arvalid), .m_axi_arready(m_arready),
        .m_axi_rdata(m_rdata), .m_axi_rresp(m_rresp), .m_axi_rlast(m_rlast), .m_axi_rvalid(m_rvalid), .m_axi_rready(m_rready));

    axi_mem_model #(.WORDS(WORDS), .ADDR_W(40), .SEED(7), .STALL(STALL)) mem (
        .clk(clk), .rstn(rstn),
        .araddr(m_araddr), .arlen(m_arlen), .arvalid(m_arvalid), .arready(m_arready),
        .rdata(m_rdata), .rlast(m_rlast), .rvalid(m_rvalid), .rready(m_rready), .rresp(m_rresp),
        .awaddr(m_awaddr), .awlen(m_awlen), .awvalid(m_awvalid), .awready(m_awready),
        .wdata(m_wdata), .wstrb(m_wstrb), .wlast(m_wlast), .wvalid(m_wvalid), .wready(m_wready),
        .bvalid(m_bvalid), .bready(m_bready), .bresp(m_bresp));

    // AXI-Lite
    task axil_write(input [5:0] a, input [31:0] v);
        begin
            @(posedge clk);
            awaddr <= a; awvalid <= 1'b1; wdata <= v; wvalid <= 1'b1; bready <= 1'b1;
            @(posedge clk);
            while (!(awready && wready)) @(posedge clk);
            awvalid <= 1'b0; wvalid <= 1'b0;
            while (!bvalid) @(posedge clk);
            @(posedge clk);
            bready <= 1'b0;
        end
    endtask

    task axil_read(input [5:0] a, output [31:0] v);
        begin
            @(posedge clk);
            araddr <= a; arvalid <= 1'b1; rready <= 1'b1;
            @(posedge clk);
            while (!arready) @(posedge clk);
            arvalid <= 1'b0;
            while (!rvalid) @(posedge clk);
            v = rdata;
            @(posedge clk);
            rready <= 1'b0;
        end
    endtask

    // ket qua
    integer tests = 0, errors = 0;
    task check(input bit cond, input string msg);
        begin
            tests = tests + 1;
            if (cond) $display("    [PASS] %s", msg);
            else begin errors = errors + 1; $display("    [FAIL] %s", msg); end
        end
    endtask

    // bo nho
    reg [127:0] expm [0:WORDS-1];
    reg [127:0] initm [0:WORDS-1];
    function [7:0] hw_byte(input integer a);  hw_byte  = mem.mem[a >> 4][8 * (a & 15) +: 8]; endfunction
    function [7:0] exp_byte(input integer a); exp_byte = expm[a >> 4][8 * (a & 15) +: 8];    endfunction
    function [7:0] ini_byte(input integer a); ini_byte = initm[a >> 4][8 * (a & 15) +: 8];   endfunction

    // descriptor
    integer d_type [0:MAXL-1], d_relu [0:MAXL-1], d_max [0:MAXL-1], d_up [0:MAXL-1], d_hasb [0:MAXL-1];
    integer d_k [0:MAXL-1], d_s [0:MAXL-1], d_leaky [0:MAXL-1];
    integer d_iw [0:MAXL-1], d_ih [0:MAXL-1], d_ow [0:MAXL-1], d_oh [0:MAXL-1], d_cin [0:MAXL-1], d_cout [0:MAXL-1];
    integer d_a [0:MAXL-1], d_b [0:MAXL-1], d_o [0:MAXL-1], d_w [0:MAXL-1];
    integer d_olg [0:MAXL-1], d_ooff [0:MAXL-1], d_ostep [0:MAXL-1], d_sha [0:MAXL-1], d_shb [0:MAXL-1], d_sho [0:MAXL-1];
    function [31:0] dword(input integer addr, input integer i);
        dword = mem.mem[(addr >> 4) + i / 4][32 * (i % 4) +: 32];
    endfunction
    task decode(input integer L, input integer addr);
        reg [31:0] w0;
        begin
            w0 = dword(addr, 0);
            d_type[L] = w0[1:0]; d_relu[L] = w0[4]; d_max[L] = w0[5]; d_up[L] = w0[6]; d_hasb[L] = w0[7];
            d_k[L] = w0[11:8]; d_s[L] = w0[13:12]; d_leaky[L] = w0[14];
            d_iw[L] = dword(addr, 1) & 16'hFFFF; d_ih[L] = dword(addr, 1) >> 16;
            d_ow[L] = dword(addr, 2) & 16'hFFFF; d_oh[L] = dword(addr, 2) >> 16;
            d_cin[L] = dword(addr, 3) & 16'hFFFF; d_cout[L] = dword(addr, 3) >> 16;
            d_a[L] = dword(addr, 4); d_b[L] = dword(addr, 7); d_o[L] = dword(addr, 10); d_w[L] = dword(addr, 13);
            d_olg[L] = dword(addr, 11) & 15; d_ooff[L] = dword(addr, 12) & 16'hFFFF; d_ostep[L] = (dword(addr, 12) >> 16) & 3;
            d_sha[L] = dword(addr, 14) & 31; d_shb[L] = (dword(addr, 14) >> 8) & 31; d_sho[L] = (dword(addr, 14) >> 16) & 31;
        end
    endtask
    function string act_name(input integer L);
        if (!d_relu[L]) act_name = "khong ham kich hoat";
        else if (d_leaky[L]) act_name = "LeakyReLU";
        else act_name = "ReLU";
    endfunction
    function string kind_name(input integer L);
        if (d_type[L] == 0) kind_name = "PW ";
        else if (d_type[L] == 1) kind_name = d_max[L] ? "MAX" : "DW ";
        else kind_name = "EW ";
    endfunction
    function string layer_desc(input integer L);
        string s, wr;
        begin
            if (d_ostep[L] == 2) wr = $sformatf("ghi xen ke kenh off=%0d buoc 2 (xao tron kenh)", d_ooff[L]);
            else if (d_ooff[L] != 0) wr = $sformatf("ghi noi kenh tu kenh %0d (concat)", d_ooff[L]);
            else wr = "ghi lien tiep";
            if (d_type[L] == 0)
                s = $sformatf("PW tich chap 1x1: cin=%0d -> cout=%0d, anh %0dx%0d, %s, %s",
                              d_cin[L], d_cout[L], d_iw[L], d_ih[L], act_name(L), wr);
            else if (d_type[L] == 1 && d_max[L])
                s = $sformatf("MAXPOOL %0dx%0d buoc %0d: c=%0d, anh %0dx%0d -> %0dx%0d, %s",
                              d_k[L], d_k[L], d_s[L], d_cin[L], d_iw[L], d_ih[L], d_ow[L], d_oh[L], wr);
            else if (d_type[L] == 1)
                s = $sformatf("DW tich chap theo kenh %0dx%0d buoc %0d: c=%0d, anh %0dx%0d -> %0dx%0d, %s, %s",
                              d_k[L], d_k[L], d_s[L], d_cin[L], d_iw[L], d_ih[L], d_ow[L], d_oh[L], act_name(L), wr);
            else if (d_up[L])
                s = $sformatf("EW upsample x2 (lang gieng gan nhat): c=%0d, anh %0dx%0d -> %0dx%0d, %s",
                              d_cin[L], d_iw[L], d_ih[L], d_ow[L], d_oh[L], wr);
            else if (d_hasb[L])
                s = $sformatf("EW cong 2 tensor ((A<<<%0d)+(B<<<%0d))>>%0d: c=%0d, anh %0dx%0d, %s, %s",
                              d_sha[L], d_shb[L], d_sho[L], d_cin[L], d_ow[L], d_oh[L], act_name(L), wr);
            else
                s = $sformatf("EW sao chep / doi ti le (A<<<%0d)>>%0d: c=%0d, anh %0dx%0d, %s, %s",
                              d_sha[L], d_sho[L], d_cin[L], d_ow[L], d_oh[L], act_name(L), wr);
            layer_desc = s;
        end
    endfunction
    function integer out_ch(input integer L);   out_ch   = (d_type[L] == 0) ? d_cout[L] : d_cin[L]; endfunction
    function integer out_npix(input integer L); out_npix = (d_type[L] == 0) ? d_iw[L] * d_ih[L] : d_ow[L] * d_oh[L]; endfunction
    function integer own(input integer a);
        own = (a - base >= 0 && a - base < 16 * nw) ? owner[a - base] : -2;
    endfunction
    function integer out_addr(input integer L, input integer p, input integer o);
        out_addr = d_o[L] + (p << d_olg[L]) + d_ooff[L] + o * d_ostep[L];
    endfunction

    // do chu ky tung lop
    integer lay_cyc [0:MAXL-1];
    integer lay_prev = -1, lay_t0 = 0, ccount = 0, busy_cyc = 0, done_seen = 0, irq_at_done = 0;
    always @(posedge clk) begin
        ccount <= ccount + 1;
        if (dut.busy) busy_cyc <= busy_cyc + 1;
        if (dut.busy && dut.layer != lay_prev) begin
            if (lay_prev >= 0 && lay_prev < MAXL) lay_cyc[lay_prev] <= ccount - lay_t0;
            lay_prev <= dut.layer; lay_t0 <= ccount;
        end
        if (!dut.busy && lay_prev >= 0) begin
            if (lay_prev < MAXL) lay_cyc[lay_prev] <= ccount - lay_t0;
            lay_prev <= -1;
        end
    end

    // chuong trinh chinh
    string memf, expf, dumpf;
    integer nw, base, desc, ndesc, timeout, i, j, L, p, o, a, cyc;
    integer nz_init, nz_exp, n_pw, n_dw, n_max, n_ew, desc_ok, desc_bad;
    integer owner [];
    integer nbytes, nown, nbad, first_bad, nbad_words, nbad_other, other_bytes;
    integer sum_cyc, lay_before, lay_after;
    integer nl_ok [0:3], nl_all [0:3], nl_ind [0:3];
    reg [31:0] st, v, cyc_reg;
    string smp_hw, smp_gd, msg;
    integer lay0_first, a_inj, use_def;
    reg [7:0] b_inj;

    initial begin
        awaddr = 0; awvalid = 0; wdata = 0; wvalid = 0; bready = 0;
        araddr = 0; arvalid = 0; rready = 0;
        // khong co tham so dong lenh
        // dung bo vector mac dinh `NND_VEC (unit, 21 lop) voi duong dan tuyet doi
        use_def = !$test$plusargs("MEM=") && !$test$plusargs("NW=");
        if (!$value$plusargs("MEM=%s", memf)) memf = {`NND_VEC, "/mem_init.hex"};
        if (!$value$plusargs("EXP=%s", expf)) expf = {`NND_VEC, "/mem_exp.hex"};
        if (!$value$plusargs("NW=%d", nw)) nw = use_def ? `NND_NW : 0;
        if (!$value$plusargs("BASE=%h", base)) base = use_def ? `NND_BASE : 0;
        if (!$value$plusargs("DESC=%h", desc)) desc = use_def ? `NND_DESC : 0;
        if (!$value$plusargs("NDESC=%d", ndesc)) ndesc = use_def ? `NND_NDESC : 0;
        if (!$value$plusargs("TIMEOUT=%d", timeout)) timeout = 20000000;
        for (i = 0; i < MAXL; i = i + 1) lay_cyc[i] = 0;

        $display("============================================================");
        $display(" TESTBENCH IP nanodet (NanoDet-Plus INT8), NP = %0d, AXI4 128 bit, bo nho mo phong STALL = %0d", NP, STALL);
        $display("============================================================");

        if (use_def)
            $display("  (khong co tham so +MEM/+NW... -> dung bo vector mac dinh: %s, %0d lop)", `NND_VEC, `NND_NDESC);
        if (nw <= 0 || ndesc <= 0) begin
            $display("[FAIL] thieu tham so: NW = %0d, NDESC = %0d. Chay bang scripts/sim_xsim.tcl hoac truyen +MEM= +EXP= +NW= +BASE= +DESC= +NDESC=", nw, ndesc);
            $display("TB_RESULT: FAIL");
            $finish;
        end
        // nap file
        $display("==== [1] NAP ANH BO NHO TU FILE HEX ====");
        for (i = 0; i < WORDS; i = i + 1) begin mem.mem[i] = 128'd0; expm[i] = 128'd0; end
        $readmemh(memf, mem.mem, base / 16, base / 16 + nw - 1);
        $readmemh(expf, expm, base / 16, base / 16 + nw - 1);
        for (i = base / 16; i < base / 16 + nw; i = i + 1) initm[i] = mem.mem[i];
        $display("  File anh bo nho : %s", memf);
        $display("  File expect     : %s", expf);
        $display("  Vung nho        : 0x%08h .. 0x%08h (%0d tu 128 bit = %0d byte)", base, base + 16 * nw - 1, nw, 16 * nw);
        nz_init = 0; nz_exp = 0;
        for (i = base / 16; i < base / 16 + nw; i = i + 1) begin
            if (mem.mem[i] !== 128'd0) nz_init = nz_init + 1;
            if (expm[i] !== 128'd0) nz_exp = nz_exp + 1;
        end
        $display("TEST 1.1: doc file anh bo nho (trong so + descriptor + tensor dau vao)");
        check(nw > 0 && nz_init > 0 && ^mem.mem[base / 16 + nw - 1] !== 1'bx,
              $sformatf("%0d tu da nap, %0d tu khac 0, khong co gia tri X", nw, nz_init));
        $display("TEST 1.2: giai ma %0d descriptor (128 byte / lop) tai 0x%08h", ndesc, desc);
        n_pw = 0; n_dw = 0; n_max = 0; n_ew = 0; desc_bad = 0;
        for (L = 0; L < ndesc && L < MAXL; L = L + 1) begin
            decode(L, desc + 128 * L);
            if (d_type[L] == 0) n_pw = n_pw + 1;
            else if (d_type[L] == 1 && d_max[L]) n_max = n_max + 1;
            else if (d_type[L] == 1) n_dw = n_dw + 1;
            else n_ew = n_ew + 1;
            if (out_ch(L) == 0 || out_npix(L) == 0 || (d_type[L] == 1 && !(d_k[L] == 3 || d_k[L] == 5)) ||
                d_s[L] == 0 || d_s[L] > 2 || d_ostep[L] == 0) desc_bad = desc_bad + 1;
            $display("      lop %3d: %s A=0x%08h O=0x%08h W=0x%08h | %s", L, kind_name(L), d_a[L], d_o[L], d_w[L], layer_desc(L));
        end
        check(desc_bad == 0 && ndesc <= MAXL,
              $sformatf("%0d lop hop le: %0d PW (1x1), %0d DW (KxK theo kenh), %0d MAXPOOL, %0d EW (cong / upsample / sao chep)",
                        ndesc, n_pw, n_dw, n_max, n_ew));
        // vung dau ra cua tung lop -> lop ghi cuoi cung cho moi byte
        owner = new[16 * nw];
        for (i = 0; i < 16 * nw; i = i + 1) owner[i] = -1;
        for (L = 0; L < ndesc && L < MAXL; L = L + 1)
            for (p = 0; p < out_npix(L); p = p + 1)
                for (o = 0; o < out_ch(L); o = o + 1) begin
                    a = out_addr(L, p, o) - base;
                    if (a >= 0 && a < 16 * nw) owner[a] = L;
                end

        repeat (10) @(posedge clk);
        rstn = 1;
        repeat (5) @(posedge clk);

        // doc du lieu
        $display("==== [2] CAU HINH IP QUA AXI4-LITE ====");
        $display("TEST 2.1: doc thanh ghi ID (0x18)");
        axil_read(6'h18, v);
        check(v == 32'h4E4E4131, $sformatf("ID = 0x%08h (mong doi 0x4E4E4131 = \"NNA1\")", v));
        $display("TEST 2.2: doc thanh ghi CONFIG (0x1C) = so diem anh / o cua mang MAC");
        axil_read(6'h1C, v);
        check(v == NP, $sformatf("CONFIG = %0d (mong doi NP = %0d)", v, NP));
        $display("TEST 2.3: STATUS (0x04) ngay sau reset");
        axil_read(6'h04, st);
        check(st[1:0] == 2'b00 && irq == 1'b0, $sformatf("busy = %0d, done = %0d, irq = %0d (mong doi 0, 0, 0)", st[0], st[1], irq));
        $display("TEST 2.4: ghi DESC_ADDR (0x08) = 0x%08h roi doc lai", desc);
        axil_write(6'h08, desc);
        axil_read(6'h08, v);
        check(v == desc, $sformatf("doc lai DESC_ADDR = 0x%08h", v));
        $display("TEST 2.5: ghi DESC_COUNT (0x0C) = %0d roi doc lai", ndesc);
        axil_write(6'h0C, ndesc);
        axil_read(6'h0C, v);
        check(v == ndesc, $sformatf("doc lai DESC_COUNT = %0d", v));
        $display("TEST 2.6: ghi CTRL.start (0x00 = 1) -> IP bat dau chay");
        axil_write(6'h00, 32'h1);
        axil_read(6'h04, st);
        check(st[0] == 1'b1 && st[1] == 1'b0, $sformatf("STATUS: busy = %0d, done = %0d (mong doi 1, 0)", st[0], st[1]));

        // run
        $display("==== [3] CHAY CHUONG TRINH %0d LOP, CHO STATUS.done, DOC CYCLES ====", ndesc);
        cyc = 0; st = 32'h1; lay_before = -1; lay_after = -1;
        while (st[1] == 1'b0 && cyc < timeout) begin
            repeat (200) @(posedge clk);
            cyc = cyc + 200;
            axil_read(6'h04, st);
            if (lay_before < 0 && st[0]) begin
                axil_read(6'h14, v);
                if (v >= 2 || (ndesc <= 2 && v >= 1)) begin
                    lay_before = v;
                    axil_write(6'h00, 32'h1);              // ghi start lan nua khi dang chay
                    axil_read(6'h14, v); lay_after = v;
                    axil_read(6'h04, st);
                end
            end
        end
        irq_at_done = irq;
        if (lay_before >= 0) begin
            $display("TEST 3.1: ghi CTRL.start lan 2 khi IP dang chay (lop %0d) -> phai bi bo qua", lay_before);
            check(lay_after >= lay_before && (st[0] == 1'b1 || st[1] == 1'b1),
                  $sformatf("LAYER truoc = %0d, sau = %0d (khong quay ve 0), IP van chay tiep", lay_before, lay_after));
        end
        $display("TEST 3.2: STATUS.done = 1 truoc thoi han %0d chu ky", timeout);
        if (st[1]) msg = $sformatf("done sau khoang %0d chu ky (testbench doc STATUS moi 200 chu ky)", cyc);
        else msg = $sformatf("HET THOI GIAN, dang o lop %0d", dut.layer);
        check(st[1] == 1'b1, msg);
        $display("TEST 3.3: khi xong: busy = 0, irq = 1");
        check(st[0] == 1'b0 && irq_at_done == 1'b1, $sformatf("busy = %0d, irq = %0d", st[0], irq_at_done));
        $display("TEST 3.4: thanh ghi LAYER (0x14) dung o lop cuoi");
        axil_read(6'h14, v);
        check(v == ndesc - 1, $sformatf("LAYER = %0d (mong doi %0d)", v, ndesc - 1));
        $display("TEST 3.5: thanh ghi CYCLES (0x10) = so chu ky IP ban (busy = 1) do boi testbench");
        axil_read(6'h10, cyc_reg);
        check(cyc_reg == busy_cyc && cyc_reg > 0,
              $sformatf("CYCLES = %0d, testbench dem = %0d -> %0.3f ms o 100 MHz", cyc_reg, busy_cyc, cyc_reg / 100000.0));
        $display("      So chu ky tung lop (tu luc doc descriptor den khi ghi xong):");
        sum_cyc = 0;
        for (L = 0; L < ndesc && L < MAXL; L = L + 1) begin
            sum_cyc = sum_cyc + lay_cyc[L];
            $display("      lop %3d %s: %7d chu ky", L, kind_name(L), lay_cyc[L]);
        end
        $display("TEST 3.6: tong chu ky cac lop khop CYCLES");
        check(sum_cyc >= cyc_reg - 2 && sum_cyc <= cyc_reg + 2,
              $sformatf("tong = %0d, CYCLES = %0d", sum_cyc, cyc_reg));

        // TEST 4
        $display("==== [4] KIEM TRA TINH TOAN TUNG LOP ====");
        $display("  (so tung byte dau ra cua lop: diem anh p, kenh o -> dia chi O + (p << o_lg) + off + o * buoc)");
        for (i = 0; i < 4; i = i + 1) begin nl_ok[i] = 0; nl_all[i] = 0; nl_ind[i] = 0; end
        for (L = 0; L < ndesc && L < MAXL; L = L + 1) begin
            nbytes = 0; nown = 0; nbad = 0; first_bad = -1;
            for (p = 0; p < out_npix(L); p = p + 1)
                for (o = 0; o < out_ch(L); o = o + 1) begin
                    a = out_addr(L, p, o);
                    nbytes = nbytes + 1;
                    if (own(a) == L) begin
                        nown = nown + 1;
                        if (hw_byte(a) !== exp_byte(a)) begin
                            if (first_bad < 0) first_bad = a;
                            nbad = nbad + 1;
                        end
                    end
                end
            smp_hw = ""; smp_gd = "";
            for (o = 0; o < 6 && o < out_ch(L); o = o + 1) begin
                smp_hw = {smp_hw, $sformatf(" %4d", $signed(hw_byte(out_addr(L, 0, o))))};
                smp_gd = {smp_gd, $sformatf(" %4d", $signed(exp_byte(out_addr(L, 0, o))))};
            end
            i = (d_type[L] == 0) ? 0 : (d_type[L] == 1 && d_max[L]) ? 2 : (d_type[L] == 1) ? 1 : 3;
            nl_all[i] = nl_all[i] + 1;
            if (nown == 0) nl_ind[i] = nl_ind[i] + 1;
            else if (nbad == 0) nl_ok[i] = nl_ok[i] + 1;
            $display("TEST 4.%0d: lop %0d - %s", L + 1, L, layer_desc(L));
            if (nown == 0)
                $display("    [ -- ] %0d byte dau ra (%0d diem x %0d kenh) deu bi lop sau ghi de (dung lai bo dem) -> kiem gian tiep qua lop doc tensor nay, %0d chu ky",
                         nbytes, out_npix(L), out_ch(L), lay_cyc[L]);
            else if (nown == nbytes)
                check(nbad == 0, $sformatf("%0d byte dau ra (%0d diem x %0d kenh): %0d byte sai, %0d chu ky",
                                           nbytes, out_npix(L), out_ch(L), nbad, lay_cyc[L]));
            else
                check(nbad == 0, $sformatf("%0d byte dau ra (%0d diem x %0d kenh), %0d byte con giu den cuoi da so: %0d byte sai (%0d byte bi lop sau ghi de, kiem qua lop sau)",
                                           nbytes, out_npix(L), out_ch(L), nown, nbad, nbytes - nown));
            if (nown > 0) begin
                $display("           mau diem 0, kenh 0..%0d:  hw     = [%s ]", (out_ch(L) < 6 ? out_ch(L) : 6) - 1, smp_hw);
                $display("                                   expect = [%s ]", smp_gd);
            end
            if (nbad > 0)
                $display("           byte sai dau tien tai 0x%08h: hw = %0d, expect = %0d", first_bad,
                         $signed(hw_byte(first_bad)), $signed(exp_byte(first_bad)));
        end

        // TEST 5
        $display("==== [5] SO TOAN BO VUNG NHO VA GIAO THUC AXI ====");
        nbad_words = 0; nbad_other = 0; other_bytes = 0;
        for (i = base / 16; i < base / 16 + nw; i = i + 1) begin
            if (mem.mem[i] !== expm[i]) begin
                if (nbad_words < 5) begin $display("      SAI tai 0x%08h: hw     = %h", i * 16, mem.mem[i]); $display("                          expect = %h", expm[i]); end
                nbad_words = nbad_words + 1;
            end
            for (j = 0; j < 16; j = j + 1)
                if (owner[16 * i + j - base] < 0) begin
                    other_bytes = other_bytes + 1;
                    if (hw_byte(16 * i + j) !== ini_byte(16 * i + j)) nbad_other = nbad_other + 1;
                end
        end
        $display("TEST 5.1: vung KHONG phai dau ra (anh vao, trong so, bias, descriptor) khong bi IP ghi nham");
        check(nbad_other == 0, $sformatf("%0d byte, %0d byte bi thay doi", other_bytes, nbad_other));
        $display("TEST 5.2: so TOAN BO %0d tu 128 bit voi expect (moi tensor trung gian va dau ra dung tung bit)", nw);
        check(nbad_words == 0, $sformatf("%0d tu sai", nbad_words));
        $display("TEST 5.3: bo nho AXI4 mo phong khong phat hien loi giao thuc (burst, WLAST, dia chi, handshake)");
        check(mem.errors == 0, $sformatf("loi giao thuc AXI = %0d", mem.errors));
        if ($value$plusargs("DUMP=%s", dumpf)) $writememh(dumpf, mem.mem, base / 16, base / 16 + nw - 1);

        // tu kiem tra bo so sanh cua testbench 
        $display("TEST 5.4: tu kiem tra testbench: co y sua 1 byte dau ra cua lop 0 -> bo so sanh phai bat duoc");
        a_inj = out_addr(0, 0, 0);
        b_inj = hw_byte(a_inj);
        mem.mem[a_inj >> 4][8 * (a_inj & 15) +: 8] = b_inj ^ 8'h01;
        nbad = 0;
        for (p = 0; p < out_npix(0); p = p + 1)
            for (o = 0; o < out_ch(0); o = o + 1) begin
                a = out_addr(0, p, o);
                if (own(a) == 0 && hw_byte(a) !== exp_byte(a)) nbad = nbad + 1;
            end
        mem.mem[a_inj >> 4][8 * (a_inj & 15) +: 8] = b_inj;
        check(nbad == 1, $sformatf("sua byte 0x%08h: %0d -> %0d, bo so sanh bao %0d byte sai (mong doi 1), da tra lai gia tri cu",
                                   a_inj, $signed(b_inj), $signed(b_inj ^ 8'h01), nbad));

        // TEST 6
        $display("==== [6] CHAY LAI LAN 2 (1 LOP) SAU KHI XONG ====");
        lay0_first = lay_cyc[0];
        $display("TEST 6.1: ghi DESC_COUNT = 1, CTRL.start -> IP chay lai lop 0, done lai");
        axil_write(6'h0C, 1);
        busy_cyc = 0;
        axil_write(6'h00, 32'h1);
        axil_read(6'h04, st);
        i = st[1];
        cyc = 0;
        while (st[1] == 1'b0 && cyc < timeout) begin repeat (50) @(posedge clk); cyc = cyc + 50; axil_read(6'h04, st); end
        axil_read(6'h10, cyc_reg); axil_read(6'h14, v);
        check(i == 0 && st[1] == 1'b1 && v == 0 && cyc_reg == busy_cyc,
              $sformatf("done bi xoa khi start (%0d), done lai = %0d, LAYER = %0d, CYCLES = %0d (lan 1: %0d, lech do bo nho mo phong chen tre ngau nhien)",
                        i, st[1], v, cyc_reg, lay0_first));
        $display("TEST 6.2: ket qua lop 0 sau lan chay 2 van dung expect");
        nbad = 0;
        for (p = 0; p < out_npix(0); p = p + 1)
            for (o = 0; o < out_ch(0); o = o + 1) begin
                a = out_addr(0, p, o);
                if (own(a) == 0 && hw_byte(a) !== exp_byte(a)) nbad = nbad + 1;
            end
        check(nbad == 0, $sformatf("%0d byte sai", nbad));
        $display("TEST 6.3: ghi DESC_COUNT = 0, CTRL.start -> IP bao done ngay, khong doc / ghi bo nho");
        for (i = base / 16; i < base / 16 + nw; i = i + 1) initm[i] = mem.mem[i];
        axil_write(6'h0C, 0);
        axil_write(6'h00, 32'h1);
        repeat (20) @(posedge clk);
        axil_read(6'h04, st); axil_read(6'h10, cyc_reg);
        nbad_words = 0;
        for (i = base / 16; i < base / 16 + nw; i = i + 1) if (mem.mem[i] !== initm[i]) nbad_words = nbad_words + 1;
        check(st[1:0] == 2'b10 && cyc_reg <= 2 && nbad_words == 0,
              $sformatf("busy = %0d, done = %0d, CYCLES = %0d, %0d tu bo nho bi thay doi", st[0], st[1], cyc_reg, nbad_words));
        axil_write(6'h0C, ndesc);

        // tong hop ket qua
        $display("============================================================");
        $display(" TONG HOP");
        $display("   PW  (tich chap 1x1)           : %0d/%0d lop dung, %0d lop kiem gian tiep", nl_ok[0], nl_all[0], nl_ind[0]);
        $display("   DW  (tich chap theo kenh KxK) : %0d/%0d lop dung, %0d lop kiem gian tiep", nl_ok[1], nl_all[1], nl_ind[1]);
        $display("   MAX (maxpool)                 : %0d/%0d lop dung, %0d lop kiem gian tiep", nl_ok[2], nl_all[2], nl_ind[2]);
        $display("   EW  (cong / upsample / copy)  : %0d/%0d lop dung, %0d lop kiem gian tiep", nl_ok[3], nl_all[3], nl_ind[3]);
        $display("   Tong so chu ky (lan 1)        : %0d", sum_cyc);
        $display("   Ket qua kiem tra              : %0d kiem tra, %0d PASS, %0d FAIL", tests, tests - errors, errors);
        $display("============================================================");
        if (errors == 0) $display("TB_RESULT: PASS"); else $display("TB_RESULT: FAIL");
        $finish;
    end
endmodule
