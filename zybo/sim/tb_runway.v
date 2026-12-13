`timescale 1ns/1ps
module tb_runway;
    localparam W=640, H=360, NPIX=W*H;
    reg clk=0; always #5 clk=~clk;
    reg aresetn=0;
    reg [7:0] tdata=0; reg tvalid=0, tlast=0; wire tready;
    reg [5:0] awaddr=0, araddr=0; reg awvalid=0, wvalid=0, arvalid=0; reg [31:0] wdata=0;
    wire awready, wready, bvalid, arready, rvalid, irq; wire [31:0] rdata;
    runway_proc #(.W(W),.H(H)) dut(.aclk(clk),.aresetn(aresetn),
        .s_axis_tdata(tdata),.s_axis_tvalid(tvalid),.s_axis_tready(tready),.s_axis_tlast(tlast),
        .s_axi_awaddr(awaddr),.s_axi_awvalid(awvalid),.s_axi_awready(awready),
        .s_axi_wdata(wdata),.s_axi_wstrb(4'hF),.s_axi_wvalid(wvalid),.s_axi_wready(wready),
        .s_axi_bresp(),.s_axi_bvalid(bvalid),.s_axi_bready(1'b1),
        .s_axi_araddr(araddr),.s_axi_arvalid(arvalid),.s_axi_arready(arready),
        .s_axi_rdata(rdata),.s_axi_rresp(),.s_axi_rvalid(rvalid),.s_axi_rready(1'b1),.irq(irq));

    reg [7:0] mem [0:4*NPIX-1];
    reg [1023:0] fname;
    integer nfr, gap, short_t, f, i, v;
    reg [31:0] r;

    task axi_wr(input [5:0] a, input [31:0] d);
    begin
        awaddr<=a; awvalid<=1; wdata<=d; wvalid<=1;
        @(posedge clk); while (!awready) @(posedge clk);
        awvalid<=0; wvalid<=0; @(posedge clk); @(posedge clk);
    end endtask
    task axi_rd(input [5:0] a, output [31:0] d);
    begin
        araddr<=a; arvalid<=1;
        @(posedge clk); while (!arready) @(posedge clk);
        arvalid<=0; @(posedge clk); while (!rvalid) @(posedge clk);
        d = rdata; @(posedge clk);
    end endtask
    task cfg(input [255:0] name, input [5:0] a, input [31:0] def);
    begin end endtask

    task send(input integer base, input integer n);
        integer k;
    begin
        for (k=0;k<n;k=k+1) begin
            tdata<=mem[base+k]; tvalid<=1; tlast<=(k==n-1);
            @(posedge clk);
            if (gap!=0 && (k%7)==3) begin tvalid<=0; tlast<=0; @(posedge clk); end
        end
        tvalid<=0; tlast<=0;
    end endtask

    task report(input integer idx);
        reg [31:0] st, fc, tc, ts, bc, bs, mm, ps;
    begin
        repeat (20) @(posedge clk);
        axi_rd(6'h04, st); axi_rd(6'h20, fc); axi_rd(6'h24, tc); axi_rd(6'h28, ts);
        axi_rd(6'h2C, bc); axi_rd(6'h30, bs); axi_rd(6'h34, mm); axi_rd(6'h38, ps);
        $display("RES %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d irq=%0d", idx, tc, ts, bc, bs, mm[7:0], mm[15:8], ps, st, fc, irq);
        axi_wr(6'h04, 32'h5);    // clear DONE, ERR
    end endtask

    reg [31:0] a_thresh, a_x0, a_x1, a_y0, a_y1, a_split, a_rmin, a_rmax, a_mincnt;
    initial begin
        if (!$value$plusargs("STIM=%s", fname)) fname = "stim.hex";
        if (!$value$plusargs("NFR=%d", nfr)) nfr = 1;
        if (!$value$plusargs("GAP=%d", gap)) gap = 0;
        if (!$value$plusargs("SHORT=%d", short_t)) short_t = 0;
        if (!$value$plusargs("THRESH=%d", a_thresh)) a_thresh = 200;
        if (!$value$plusargs("X0=%d", a_x0)) a_x0 = 0;
        if (!$value$plusargs("X1=%d", a_x1)) a_x1 = W;
        if (!$value$plusargs("Y0=%d", a_y0)) a_y0 = 0;
        if (!$value$plusargs("Y1=%d", a_y1)) a_y1 = H;
        if (!$value$plusargs("SPLIT=%d", a_split)) a_split = 180;
        if (!$value$plusargs("RMIN=%d", a_rmin)) a_rmin = 3;
        if (!$value$plusargs("RMAX=%d", a_rmax)) a_rmax = 64;
        if (!$value$plusargs("MINCNT=%d", a_mincnt)) a_mincnt = 16;
        $readmemh(fname, mem);
        repeat (10) @(posedge clk); aresetn<=1; repeat (5) @(posedge clk);
        axi_wr(6'h08, a_thresh);
        axi_wr(6'h0C, {a_x1[15:0], a_x0[15:0]});
        axi_wr(6'h10, {a_y1[15:0], a_y0[15:0]});
        axi_wr(6'h14, a_split);
        axi_wr(6'h18, {a_rmax[15:0], a_rmin[15:0]});
        axi_wr(6'h1C, a_mincnt);
        axi_wr(6'h00, 32'h5);    // enable + irq_en
        if (short_t) begin send(0, 1000); report(-1); end
        for (f=0; f<nfr; f=f+1) begin send(f*NPIX, NPIX); report(f); end
        $display("TB_DONE");
        $finish;
    end
    initial begin #2000000000; $display("TIMEOUT"); $finish; end
endmodule
