`timescale 1ns/1ps
// runway_core: streaming runway-centerline extractor (zero BRAM, 1 pixel/clk, 4-stage pipeline)
//  ROI mask -> pixel > THRESH -> 1D run-length filter (RUN_MIN..RUN_MAX per row)
//  -> accumulate cnt / sum_x separately for top (y < SPLIT_Y) and bottom (y >= SPLIT_Y).
//  Config is sampled on the first pixel of each frame (no tearing).
//  Frame ends at TLAST or at pixel (W-1,H-1); err if TLAST and last position disagree.
//  Results are latched (frame_done pulse) 3 clocks after the last pixel.
module runway_core #(parameter W = 640, parameter H = 360)(
    input  wire        clk,
    input  wire        rst,        // synchronous, active high
    input  wire        enable,
    input  wire [7:0]  tdata,
    input  wire        tvalid,
    input  wire        tlast,
    input  wire [7:0]  c_thresh,
    input  wire [15:0] c_x0, c_x1, c_y0, c_y1,   // x0,y0 inclusive; x1,y1 exclusive
    input  wire [15:0] c_split,
    input  wire [15:0] c_rmin, c_rmax,
    output reg         frame_done,
    output reg         frame_err,
    output wire        busy,
    output reg [31:0]  r_top_cnt, r_top_sum, r_bot_cnt, r_bot_sum,
    output reg [7:0]   r_min, r_max,
    output reg [31:0]  r_psum
);
    // ---------------- stage 0: position counters + config capture + pixel decode
    reg [15:0] x, y;
    reg [7:0]  l_thresh;
    reg [15:0] l_x0, l_x1, l_y0, l_y1, l_split, l_rmin, l_rmax;

    wire at_start = (x == 16'd0) && (y == 16'd0);
    assign busy = ~at_start;

    wire [7:0]  thr   = at_start ? c_thresh : l_thresh;
    wire [15:0] x0    = at_start ? c_x0    : l_x0;
    wire [15:0] x1    = at_start ? c_x1    : l_x1;
    wire [15:0] y0    = at_start ? c_y0    : l_y0;
    wire [15:0] y1    = at_start ? c_y1    : l_y1;
    wire [15:0] split = at_start ? c_split : l_split;
    wire [15:0] rmin  = at_start ? c_rmin  : l_rmin;
    wire [15:0] rmax  = at_start ? c_rmax  : l_rmax;

    wire in_roi   = (x >= x0) && (x < x1) && (y >= y0) && (y < y1);
    wire last_col = (x == W - 1);
    wire last_pix = last_col && (y == H - 1);
    wire eof0     = tlast || last_pix;

    reg        p1_v, p1_inroi, p1_gt, p1_top, p1_lastcol, p1_eof, p1_err;
    reg [7:0]  p1_pix;
    reg [15:0] p1_x, p1_rmin, p1_rmax;

    always @(posedge clk) begin
        if (rst || !enable) begin
            x <= 0; y <= 0; p1_v <= 1'b0;
        end else begin
            p1_v <= tvalid;
            if (tvalid) begin
                if (at_start) begin
                    l_thresh <= c_thresh; l_x0 <= c_x0; l_x1 <= c_x1; l_y0 <= c_y0; l_y1 <= c_y1;
                    l_split <= c_split; l_rmin <= c_rmin; l_rmax <= c_rmax;
                end
                p1_pix <= tdata; p1_x <= x; p1_inroi <= in_roi; p1_gt <= (tdata > thr);
                p1_top <= (y < split); p1_lastcol <= last_col;
                p1_eof <= eof0; p1_err <= ~(tlast && last_pix);
                p1_rmin <= rmin; p1_rmax <= rmax;
                if (eof0)          begin x <= 0; y <= 0; end
                else if (last_col) begin x <= 0; y <= y + 1'b1; end
                else               begin x <= x + 1'b1; end
            end
        end
    end

    // ---------------- stage 1: bright decision, 1D run tracking, ROI stats
    reg [15:0] run_len;
    reg [23:0] run_sum;
    reg [7:0]  s_min, s_max;
    reg [31:0] s_psum;

    wire        bright = p1_inroi && p1_gt;
    wire [15:0] n_len  = run_len + {15'd0, bright};
    wire [23:0] n_rsum = run_sum + (bright ? {8'd0, p1_x} : 24'd0);
    wire        commit = bright ? p1_lastcol : (run_len != 16'd0);
    wire [7:0]  n_min  = (p1_inroi && p1_pix < s_min) ? p1_pix : s_min;
    wire [7:0]  n_max  = (p1_inroi && p1_pix > s_max) ? p1_pix : s_max;
    wire [31:0] n_psum = s_psum + (p1_inroi ? {24'd0, p1_pix} : 32'd0);

    reg        p2_v, p2_commit, p2_top, p2_eof, p2_err;
    reg [15:0] p2_clen, p2_rmin, p2_rmax;
    reg [23:0] p2_csum;
    reg [7:0]  p2_min, p2_max;
    reg [31:0] p2_psum;

    always @(posedge clk) begin
        if (rst || !enable) begin
            p2_v <= 1'b0; run_len <= 0; run_sum <= 0;
            s_min <= 8'hFF; s_max <= 8'h00; s_psum <= 0;
        end else begin
            p2_v <= p1_v;
            if (p1_v) begin
                p2_commit <= commit;
                p2_clen <= bright ? n_len  : run_len;
                p2_csum <= bright ? n_rsum : run_sum;
                p2_top <= p1_top; p2_eof <= p1_eof; p2_err <= p1_err;
                p2_rmin <= p1_rmin; p2_rmax <= p1_rmax;
                p2_min <= n_min; p2_max <= n_max; p2_psum <= n_psum;
                if (commit || p1_lastcol || p1_eof) begin run_len <= 0; run_sum <= 0; end
                else begin run_len <= n_len; run_sum <= n_rsum; end
                if (p1_eof) begin s_min <= 8'hFF; s_max <= 8'h00; s_psum <= 0; end
                else begin s_min <= n_min; s_max <= n_max; s_psum <= n_psum; end
            end
        end
    end

    // ---------------- stage 2: run-length filter decision
    reg        p3_v, p3_acc, p3_top, p3_eof, p3_err;
    reg [15:0] p3_clen;
    reg [23:0] p3_csum;
    reg [7:0]  p3_min, p3_max;
    reg [31:0] p3_psum;

    always @(posedge clk) begin
        if (rst || !enable) p3_v <= 1'b0;
        else begin
            p3_v <= p2_v;
            if (p2_v) begin
                p3_acc <= p2_commit && (p2_clen >= p2_rmin) && (p2_clen <= p2_rmax);
                p3_clen <= p2_clen; p3_csum <= p2_csum; p3_top <= p2_top;
                p3_eof <= p2_eof; p3_err <= p2_err;
                p3_min <= p2_min; p3_max <= p2_max; p3_psum <= p2_psum;
            end
        end
    end

    // ---------------- stage 3: top/bottom accumulation, frame latch
    reg [31:0] top_cnt, top_sum, bot_cnt, bot_sum;
    wire [31:0] a_top_cnt = top_cnt + ((p3_acc &&  p3_top) ? {16'd0, p3_clen} : 32'd0);
    wire [31:0] a_top_sum = top_sum + ((p3_acc &&  p3_top) ? {8'd0, p3_csum}  : 32'd0);
    wire [31:0] a_bot_cnt = bot_cnt + ((p3_acc && !p3_top) ? {16'd0, p3_clen} : 32'd0);
    wire [31:0] a_bot_sum = bot_sum + ((p3_acc && !p3_top) ? {8'd0, p3_csum}  : 32'd0);

    always @(posedge clk) begin
        frame_done <= 1'b0;
        frame_err  <= 1'b0;
        if (rst || !enable) begin
            top_cnt <= 0; top_sum <= 0; bot_cnt <= 0; bot_sum <= 0;
            if (rst) begin r_top_cnt <= 0; r_top_sum <= 0; r_bot_cnt <= 0; r_bot_sum <= 0;
                           r_min <= 8'hFF; r_max <= 0; r_psum <= 0; end
        end else if (p3_v) begin
            if (p3_eof) begin
                r_top_cnt <= a_top_cnt; r_top_sum <= a_top_sum;
                r_bot_cnt <= a_bot_cnt; r_bot_sum <= a_bot_sum;
                r_min <= p3_min; r_max <= p3_max; r_psum <= p3_psum;
                frame_done <= 1'b1; frame_err <= p3_err;
                top_cnt <= 0; top_sum <= 0; bot_cnt <= 0; bot_sum <= 0;
            end else begin
                top_cnt <= a_top_cnt; top_sum <= a_top_sum;
                bot_cnt <= a_bot_cnt; bot_sum <= a_bot_sum;
            end
        end
    end
endmodule
