`timescale 1ns/1ps
// runway_proc: AXI4-Stream (8bit) in, AXI4-Lite control/result regs, level IRQ.
// Register map (32-bit):
//  0x00 CTRL      [0] enable  [1] soft_reset (self-clearing)  [2] irq_en
//  0x04 STATUS    [0] DONE(W1C) [1] BUSY [2] ERR(W1C) [3] TOP_VALID [4] BOT_VALID
//  0x08 THRESH    [7:0]            pixel > THRESH is bright
//  0x0C ROI_X     [15:0]=x0 (incl)  [31:16]=x1 (excl)
//  0x10 ROI_Y     [15:0]=y0 (incl)  [31:16]=y1 (excl)
//  0x14 SPLIT_Y   rows y < SPLIT_Y are "top", others "bottom"
//  0x18 RUN_LEN   [15:0]=min run  [31:16]=max run (1D noise filter)
//  0x1C MIN_CNT   min accepted pixel count for TOP/BOT_VALID
//  0x20 FRAME_CNT (RO) completed frames
//  0x24 TOP_CNT  0x28 TOP_SUM_X  0x2C BOT_CNT  0x30 BOT_SUM_X   (RO, latched at frame end)
//  0x34 PIX_MINMAX [7:0]=min [15:8]=max in ROI (RO)   0x38 PIX_SUM (RO)
//  0x3C VERSION
module runway_proc #(parameter W = 640, parameter H = 360)(
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axis:s_axi, ASSOCIATED_RESET aresetn" *)
    input  wire        aclk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        aresetn,

    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis TDATA" *)  input  wire [7:0]  s_axis_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis TVALID" *) input  wire        s_axis_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis TREADY" *) output wire        s_axis_tready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 s_axis TLAST" *)  input  wire        s_axis_tlast,

    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi AWADDR" *)  input  wire [5:0]  s_axi_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi AWVALID" *) input  wire        s_axi_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi AWREADY" *) output wire        s_axi_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi WDATA" *)   input  wire [31:0] s_axi_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi WSTRB" *)   input  wire [3:0]  s_axi_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi WVALID" *)  input  wire        s_axi_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi WREADY" *)  output wire        s_axi_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi BRESP" *)   output wire [1:0]  s_axi_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi BVALID" *)  output reg         s_axi_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi BREADY" *)  input  wire        s_axi_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi ARADDR" *)  input  wire [5:0]  s_axi_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi ARVALID" *) input  wire        s_axi_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi ARREADY" *) output wire        s_axi_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi RDATA" *)   output reg  [31:0] s_axi_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi RRESP" *)   output wire [1:0]  s_axi_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi RVALID" *)  output reg         s_axi_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi RREADY" *)  input  wire        s_axi_rready,

    (* X_INTERFACE_INFO = "xilinx.com:signal:interrupt:1.0 irq INTERRUPT" *)
    (* X_INTERFACE_PARAMETER = "SENSITIVITY LEVEL_HIGH" *)
    output wire        irq
);
    assign s_axis_tready = 1'b1;       // always consumes (1 px/clk)
    assign s_axi_bresp = 2'b00;
    assign s_axi_rresp = 2'b00;

    reg        enable, irq_en, sw_rst;
    reg [7:0]  thresh;
    reg [15:0] x0, x1, y0, y1, split, rmin, rmax;
    reg [31:0] min_cnt, frame_cnt;
    reg        st_done, st_err;

    wire        c_done, c_err, c_busy;
    wire [31:0] r_top_cnt, r_top_sum, r_bot_cnt, r_bot_sum, r_psum;
    wire [7:0]  r_min, r_max;

    runway_core #(.W(W), .H(H)) u_core (
        .clk(aclk), .rst(!aresetn || sw_rst), .enable(enable),
        .tdata(s_axis_tdata), .tvalid(s_axis_tvalid), .tlast(s_axis_tlast),
        .c_thresh(thresh), .c_x0(x0), .c_x1(x1), .c_y0(y0), .c_y1(y1),
        .c_split(split), .c_rmin(rmin), .c_rmax(rmax),
        .frame_done(c_done), .frame_err(c_err), .busy(c_busy),
        .r_top_cnt(r_top_cnt), .r_top_sum(r_top_sum), .r_bot_cnt(r_bot_cnt), .r_bot_sum(r_bot_sum),
        .r_min(r_min), .r_max(r_max), .r_psum(r_psum));

    assign irq = irq_en & st_done;

    // ---- AXI4-Lite write (AW and W accepted together)
    wire wr_en = s_axi_awvalid && s_axi_wvalid && !s_axi_bvalid;
    assign s_axi_awready = wr_en;
    assign s_axi_wready  = wr_en;
    wire [3:0] waddr = s_axi_awaddr[5:2];

    always @(posedge aclk) begin
        sw_rst <= 1'b0;
        if (!aresetn) begin
            enable <= 1'b1; irq_en <= 1'b0;
            thresh <= 8'd200; x0 <= 0; x1 <= W; y0 <= 0; y1 <= H;
            split <= H/2; rmin <= 16'd3; rmax <= 16'd64; min_cnt <= 32'd16;
            frame_cnt <= 0; st_done <= 0; st_err <= 0; s_axi_bvalid <= 0;
        end else begin
            if (s_axi_bvalid && s_axi_bready) s_axi_bvalid <= 1'b0;
            if (c_done) begin st_done <= 1'b1; frame_cnt <= frame_cnt + 1'b1; end
            if (c_err)  st_err <= 1'b1;
            if (sw_rst) begin st_done <= 0; st_err <= 0; frame_cnt <= 0; end
            if (wr_en) begin
                s_axi_bvalid <= 1'b1;
                case (waddr)
                    4'h0: begin enable <= s_axi_wdata[0]; sw_rst <= s_axi_wdata[1]; irq_en <= s_axi_wdata[2]; end
                    4'h1: begin if (s_axi_wdata[0]) st_done <= 1'b0; if (s_axi_wdata[2]) st_err <= 1'b0; end
                    4'h2: thresh <= s_axi_wdata[7:0];
                    4'h3: begin x0 <= s_axi_wdata[15:0]; x1 <= s_axi_wdata[31:16]; end
                    4'h4: begin y0 <= s_axi_wdata[15:0]; y1 <= s_axi_wdata[31:16]; end
                    4'h5: split <= s_axi_wdata[15:0];
                    4'h6: begin rmin <= s_axi_wdata[15:0]; rmax <= s_axi_wdata[31:16]; end
                    4'h7: min_cnt <= s_axi_wdata;
                    default: ;
                endcase
            end
        end
    end

    // ---- AXI4-Lite read
    assign s_axi_arready = !s_axi_rvalid && s_axi_arvalid;
    wire [3:0] raddr = s_axi_araddr[5:2];
    wire top_valid = (r_top_cnt >= min_cnt);
    wire bot_valid = (r_bot_cnt >= min_cnt);

    always @(posedge aclk) begin
        if (!aresetn) begin s_axi_rvalid <= 1'b0; s_axi_rdata <= 32'd0; end
        else begin
            if (s_axi_rvalid && s_axi_rready) s_axi_rvalid <= 1'b0;
            if (s_axi_arready) begin
                s_axi_rvalid <= 1'b1;
                case (raddr)
                    4'h0: s_axi_rdata <= {29'd0, irq_en, 1'b0, enable};
                    4'h1: s_axi_rdata <= {27'd0, bot_valid, top_valid, st_err, c_busy, st_done};
                    4'h2: s_axi_rdata <= {24'd0, thresh};
                    4'h3: s_axi_rdata <= {x1, x0};
                    4'h4: s_axi_rdata <= {y1, y0};
                    4'h5: s_axi_rdata <= {16'd0, split};
                    4'h6: s_axi_rdata <= {rmax, rmin};
                    4'h7: s_axi_rdata <= min_cnt;
                    4'h8: s_axi_rdata <= frame_cnt;
                    4'h9: s_axi_rdata <= r_top_cnt;
                    4'hA: s_axi_rdata <= r_top_sum;
                    4'hB: s_axi_rdata <= r_bot_cnt;
                    4'hC: s_axi_rdata <= r_bot_sum;
                    4'hD: s_axi_rdata <= {16'd0, r_max, r_min};
                    4'hE: s_axi_rdata <= r_psum;
                    4'hF: s_axi_rdata <= 32'h0001_0000;
                endcase
            end
        end
    end
endmodule
