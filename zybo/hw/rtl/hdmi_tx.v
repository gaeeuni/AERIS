// Minimal DVI/HDMI (video only) TMDS transmitter for Zybo Z7. 10:1 DDR OSERDESE2.
// pix_clk = pixel clock, ser_clk = 5x pixel clock (DDR => 10x bit rate), same MMCM.
module tmds_enc(input clk, input [7:0] d, input c0, input c1, input de, output reg [9:0] q);
  reg signed [5:0] cnt = 0;
  wire [3:0] n1d = d[0]+d[1]+d[2]+d[3]+d[4]+d[5]+d[6]+d[7];
  wire use_xnor = (n1d > 4) || (n1d == 4 && d[0] == 0);
  wire [8:0] qm;
  assign qm[0] = d[0];
  assign qm[1] = use_xnor ? ~(qm[0]^d[1]) : (qm[0]^d[1]);
  assign qm[2] = use_xnor ? ~(qm[1]^d[2]) : (qm[1]^d[2]);
  assign qm[3] = use_xnor ? ~(qm[2]^d[3]) : (qm[2]^d[3]);
  assign qm[4] = use_xnor ? ~(qm[3]^d[4]) : (qm[3]^d[4]);
  assign qm[5] = use_xnor ? ~(qm[4]^d[5]) : (qm[4]^d[5]);
  assign qm[6] = use_xnor ? ~(qm[5]^d[6]) : (qm[5]^d[6]);
  assign qm[7] = use_xnor ? ~(qm[6]^d[7]) : (qm[6]^d[7]);
  assign qm[8] = ~use_xnor;
  wire signed [4:0] n1 = qm[0]+qm[1]+qm[2]+qm[3]+qm[4]+qm[5]+qm[6]+qm[7];
  wire signed [5:0] diff = 2*n1 - 8;     // ones - zeros of qm[7:0]
  always @(posedge clk) begin
    if (!de) begin
      cnt <= 0;
      case ({c1,c0})
        2'b00: q <= 10'b1101010100;
        2'b01: q <= 10'b0010101011;
        2'b10: q <= 10'b0101010100;
        2'b11: q <= 10'b1010101011;
      endcase
    end else begin
      if (cnt == 0 || diff == 0) begin
        q[9] <= ~qm[8]; q[8] <= qm[8];
        q[7:0] <= qm[8] ? qm[7:0] : ~qm[7:0];
        if (qm[8] == 0) cnt <= cnt - diff; else cnt <= cnt + diff;
      end else if ((cnt > 0 && diff > 0) || (cnt < 0 && diff < 0)) begin
        q[9] <= 1'b1; q[8] <= qm[8]; q[7:0] <= ~qm[7:0];
        cnt <= cnt + (qm[8] ? 6'sd2 : 6'sd0) - diff;
      end else begin
        q[9] <= 1'b0; q[8] <= qm[8]; q[7:0] <= qm[7:0];
        cnt <= cnt - (qm[8] ? 6'sd0 : 6'sd2) + diff;
      end
    end
  end
endmodule

module tmds_ser(input pix_clk, input ser_clk, input rst, input [9:0] d, output p, output n);
  wire shift1, shift2, o;
  OSERDESE2 #(.DATA_RATE_OQ("DDR"), .DATA_RATE_TQ("SDR"), .DATA_WIDTH(10), .SERDES_MODE("MASTER"),
              .TRISTATE_WIDTH(1)) m (
    .OQ(o), .CLK(ser_clk), .CLKDIV(pix_clk), .RST(rst), .OCE(1'b1),
    .D1(d[0]), .D2(d[1]), .D3(d[2]), .D4(d[3]), .D5(d[4]), .D6(d[5]), .D7(d[6]), .D8(d[7]),
    .SHIFTIN1(shift1), .SHIFTIN2(shift2), .SHIFTOUT1(), .SHIFTOUT2(),
    .T1(1'b0), .T2(1'b0), .T3(1'b0), .T4(1'b0), .TBYTEIN(1'b0), .TCE(1'b0), .TQ(), .TFB(), .OFB());
  OSERDESE2 #(.DATA_RATE_OQ("DDR"), .DATA_RATE_TQ("SDR"), .DATA_WIDTH(10), .SERDES_MODE("SLAVE"),
              .TRISTATE_WIDTH(1)) s (
    .OQ(), .CLK(ser_clk), .CLKDIV(pix_clk), .RST(rst), .OCE(1'b1),
    .D1(1'b0), .D2(1'b0), .D3(d[8]), .D4(d[9]), .D5(1'b0), .D6(1'b0), .D7(1'b0), .D8(1'b0),
    .SHIFTIN1(1'b0), .SHIFTIN2(1'b0), .SHIFTOUT1(shift1), .SHIFTOUT2(shift2),
    .T1(1'b0), .T2(1'b0), .T3(1'b0), .T4(1'b0), .TBYTEIN(1'b0), .TCE(1'b0), .TQ(), .TFB(), .OFB());
  OBUFDS ob (.I(o), .O(p), .OB(n));
endmodule

module hdmi_tx(
  input pix_clk, input ser_clk, input rst,
  input [23:0] rgb, input hsync, input vsync, input de,
  output tmds_clk_p, output tmds_clk_n,
  output [2:0] tmds_d_p, output [2:0] tmds_d_n);
  wire [9:0] tb, tg, tr;
  tmds_enc eb(.clk(pix_clk), .d(rgb[7:0]),   .c0(hsync), .c1(vsync), .de(de), .q(tb)); // ch0 = blue + syncs
  tmds_enc eg(.clk(pix_clk), .d(rgb[15:8]),  .c0(1'b0),  .c1(1'b0),  .de(de), .q(tg));
  tmds_enc er(.clk(pix_clk), .d(rgb[23:16]), .c0(1'b0),  .c1(1'b0),  .de(de), .q(tr));
  tmds_ser s0(.pix_clk(pix_clk), .ser_clk(ser_clk), .rst(rst), .d(tb), .p(tmds_d_p[0]), .n(tmds_d_n[0]));
  tmds_ser s1(.pix_clk(pix_clk), .ser_clk(ser_clk), .rst(rst), .d(tg), .p(tmds_d_p[1]), .n(tmds_d_n[1]));
  tmds_ser s2(.pix_clk(pix_clk), .ser_clk(ser_clk), .rst(rst), .d(tr), .p(tmds_d_p[2]), .n(tmds_d_n[2]));
  tmds_ser sc(.pix_clk(pix_clk), .ser_clk(ser_clk), .rst(rst), .d(10'b0000011111), .p(tmds_clk_p), .n(tmds_clk_n));
endmodule
