//============================================================================
//  atari_video.sv - shared Atari video engine for the Atari68K boards (playfield, motion objects, alpha)
//  Copyright (C) 2026 Rodimus
//  Based on MAME atari/atarimo.cpp (Aaron Giles, BSD-3-Clause)
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 2 of the License, or (at your option)
//  any later version.
//============================================================================
//
// Instanced once in the dispatcher (Shared video engine); the active board drives ve_i (atari_video_pkg) and maps the
// RAM indices in ve_o onto its pool blocks. Boards: Gauntlet (variant 1), Escape (2), Klax (4), System 1 (5),
// Blasteroids (9), Skull & Crossbones (10), Xybots (6), Vindicators (7), Bad Lands (8).
//
// Render-ahead ring: the line buffers hold 8 display lines (slot = display line & 7). A line starts as soon as the
// engine is idle and the line is 1-7 lines ahead of the beam, so an expensive line (a tile row of tile cache misses)
// spends the lead instead of running out of line time. A line still being rendered when the beam reaches it is
// abandoned (r_abandon; a tile fetch in flight is drained first).
// Producer, per line: [scroll words (k_scr)] [SLIP entry of the line's band (k_slip)], the 43 playfield tiles, then
// the MO list (SLIP link or link 0; stops on a repeated link, or after 56 entries with k_max56), [stain pass]. Each
// tile comes whole from the tile cache (4 planes x 8 rows; with k_look a 5 / 6 bpp tile takes a second request for
// planes 4 / 5) and one row of it goes to the draw stage, which writes 8 pixels while the producer fetches the next
// tile. Graphics bytes are inverted. The alpha renderer (64-column map, 42 columns, 2 bpp characters from the gfx
// window port B) runs alongside, starting 4 / 8 clocks after the producer so its alpha RAM reads follow the
// producer's. CRT flip = the display reads mirrored, the engine renders map line 239 - y.
// k_lpar (per-line parameters, Vindicators): the board presents the scroll / its own parameter for the next line
// (o.nx_gy) and holds i.en low until they are valid; the engine latches them when the line starts.
// k_lcap (per-line scroll capture, games writing the scroll every line: System 1 Road Blasters, Skull & Crossbones):
// the board shows its picture lcap_k lines behind the game beam; the engine stores xscr / yb as each game line starts
// (8-entry table) and renders each line with its own scroll, so the ring keeps its full lead.
// Wide raster (k_wide; 14.318 MHz pixel, 912-pixel lines: Blasteroids, Skull & Crossbones): line buffer x is 10 bits
// ({lb_xh, lb_a[8:0]}, {al_xh, al_x}), a playfield / alpha tile is 16 pixels (each source pixel drawn twice; the
// scroll stays in source pixels), MO x comes from m_xw (>= 912 wraps negative), and the tile row formats are chosen per
// layer (k_wpf / k_wmo: planar, packed 8-bit region whole tile per request, packed in two half-regions; k_wpinv /
// k_wminv = pens inverted). k_mo16: MO tiles 16 pixels wide, walked as two 8-pixel halves (m_w / m_tx count halves).
// k_pk8 (336-pixel raster): packed 4 bpp tiles of an 8-bit region, whole tile per request (row index w_ridx, so
// k_mo16 halves work there too); k_pkinv: pens inverted.

module atari_video
(
    input  logic          clk,
    input  logic          crt_flip,
    input  atari_video_pkg::ve_i_t i,
    output atari_video_pkg::ve_o_t o,
    output logic   [10:0] al_rb,             // alpha RAM port B word address (alpha map, SLIP entry, scroll words)
    output logic    [3:0] st_d,              // stain pass write data {stain, priority}
    // pool data (port B of playfield / MO / alpha RAM, gfx window, tile cache, stain-pass line-buffer port A)
    input  logic   [15:0] pfq,
    input  logic    [7:0] pfxq,
    input  logic   [15:0] moq,
    input  logic   [15:0] alq,
    input  logic    [7:0] gw_q0,
    input  logic    [7:0] gw_q1,
    output logic          tk_req,
    output logic   [21:0] tk_a,
    output logic   [19:0] tk_stride,
    input  logic  [255:0] tk_q,
    input  logic          tk_ack,
    input  logic    [7:0] lbq_mo,            // stain pass: MO pixel at st_x
    input  logic    [2:0] lbq_pri            // stain pass: MO priority at st_x
);

import atari_video_pkg::*;

logic  [4:0] qst = VQ_IDLE;

// ring control
logic [7:0] rn = 8'd0;                           // next display line to render
logic [7:0] rcur = 8'd0;                         // display line being rendered (slot rcur[2:0])
logic       r_busy;                              // producer, draw stage or alpha renderer running
wire        line_start = i.line_start;
wire  [8:0] vc        = i.vc;
wire  [8:0] vc_nx     = vc == 9'd261 ? 9'd0 : vc + 9'd1;
wire  [8:0] r_d       = {1'b0, rn} >= vc ? {1'b0, rn} - vc : {1'b0, rn} + 9'd262 - vc;   // lines ahead of the beam
wire        r_go      = i.en && !r_busy && !line_start && r_d >= 9'd1 && r_d <= (i.k_ring4 ? 9'd3 : 9'd7);
wire        r_abandon = line_start && r_busy && vc_nx == {1'b0, rcur};
wire  [7:0] r_gy      = crt_flip ? 8'd239 - rn : rn;
always_ff @(posedge clk)
    if (r_go) begin
        rcur <= rn;
        rn   <= rn == 8'd239 ? 8'd0 : rn + 8'd1;
    end

logic  [7:0] gy;
logic        frame0;                             // this render is the frame's first line (k_scr: latch the scroll)
logic  [8:0] xscr_lat = 9'd0, yscr_lat = 9'd0;
logic [15:0] aux_lat = 16'd0;                    // k_lpar: board parameter of the line
logic  [8:0] ymap;                               // playfield map line
logic  [5:0] pk;                                 // playfield tile 0-42
logic  [5:0] pf_col, pf_row;
logic  [1:0] mo_w;
logic  [9:0] mo_l;
logic [15:0] pfw;
logic  [7:0] pfx;
logic  [9:0] link;
logic  [5:0] m_cnt;
logic [1023:0] visited;
logic [15:0] w0, w1, w2, w3;
logic        is_mo;
logic  [7:0] lp1;
logic  [2:0] t_bank, t_bpp, t_row;
logic  [3:0] m_tx, m_w;                          // MO column / width - 1 (8-pixel halves with k_mo16)
logic  [3:0] t_col;
logic [14:0] t_code;
logic signed [10:0] m_xb;
logic        slip_rd;
logic        tk_req_r;
logic [21:0] tk_a_r;
logic [19:0] tk_str_r;
logic [47:0] t_rowq;                             // {plane 5, ..., plane 0} bytes of the tile row (plane p = pen bit p)
logic        dv = 1'b0;
logic  [8:0] st_x;                               // stain pass: pixel, state
logic        st_on, st_off;

// tile hand-over to the draw stage
logic        t_hold;                             // producer has a tile waiting for the draw stage
logic [47:0] t_bytes;
logic signed [10:0] t_xs;
logic        t_hf, t_mo;
logic        t_wpk, t_winv;                      // wide raster: packed row, pens inverted
logic  [2:0] t_hbpp;
logic  [3:0] t_pri;                              // {m_pri3, m_pri}
logic  [7:0] t_attr;

// k_lcap: per-line scroll capture. Display line d starts with game line d + lcap_k, whose scroll is the board's
// xscr / yb at that moment (a write during line s applies from line s + 1); slot = game line & 7. A line starts 1-7
// (ring4 1-3) lines ahead of the display, so with lcap_k = that lead its game line has always started and its entry is
// not yet overwritten. CRT flip renders map line 239 - y, whose game line is not near the beam: the live scroll there.
// Either way the line's scroll is latched at its start (o.xscr_lat: the board's MO x uses the same value).
logic [17:0] lc_tbl [8];                           // {yb, xscr} per game line & 7
wire  [8:0] lc_g   = vc_nx + {6'd0, i.lcap_k};
wire  [8:0] lc_gl  = lc_g >= 9'd262 ? lc_g - 9'd262 : lc_g;     // game line starting with display line vc_nx
wire [17:0] lc_q   = lc_tbl[rn[2:0]];
wire        lc_x   = i.k_lcap[0];
wire        lc_y   = i.k_lcap[1];
wire  [8:0] lc_xv  = crt_flip ? i.xscr : lc_q[8:0];
wire  [8:0] lc_yv  = crt_flip ? i.yb   : lc_q[17:9];
always_ff @(posedge clk)
    if (line_start) lc_tbl[lc_gl[2:0]] <= {i.yb, i.xscr};

wire        lat_s  = i.k_scr || i.k_lpar;          // scroll from the latched registers
wire  [8:0] xs     = (lat_s || lc_x) ? xscr_lat : i.xscr;
wire  [8:0] band_y = {1'b0, gy} + ((lat_s || lc_y) ? yscr_lat : i.yb) - {8'd0, i.k_slip == 2'd2};
wire        st_pass = qst == VQ_ST0 || qst == VQ_ST1;

// stain pass (k_stain): MO pixel and priority at st_x; a special MO pixel (priority bit 2) with pen bit 1 starts the
// stain on every pixel to its right, until the pixel after a special pixel with pen bit 2 (unless it is a start)
wire        spec_t     = lbq_mo[3:0] != 4'd0 && lbq_pri[2];
wire        st_start_t = spec_t && lbq_mo[1];
wire        st_end_t   = spec_t && lbq_mo[2];
wire        st_act_t   = st_on || st_start_t;
assign      st_d       = {st_act_t, lbq_pri};

// tile row r of the 4 planes, packed {pen bit 3, pen bit 2, pen bit 1, pen bit 0}
// packed 4 bpp tile row r (4 rows per request: 16-bit regions as _hi / _lo lanes, plane stride = lane size):
// {_hi byte 2r, _lo byte 2r, _hi byte 2r + 1, _lo byte 2r + 1}
function automatic [31:0] krow(input [255:0] q, input [1:0] r);
    krow = {q[{2'b00, r, 4'b0000} +: 8], q[{2'b01, r, 4'b0000} +: 8], q[{2'b00, r, 4'b1000} +: 8], q[{2'b01, r, 4'b1000} +: 8]};
endfunction

function automatic [31:0] rowq(input [255:0] q, input [2:0] r, input rev);
    rowq = rev ? {q[{r, 3'b000} +: 8], q[64 + {r, 3'b000} +: 8], q[128 + {r, 3'b000} +: 8], q[192 + {r, 3'b000} +: 8]}
               : {q[192 + {r, 3'b000} +: 8], q[128 + {r, 3'b000} +: 8], q[64 + {r, 3'b000} +: 8], q[{r, 3'b000} +: 8]};
endfunction

// wide raster, packed 4 bpp tile of an 8-bit region fetched whole (plane stride 8): row r = bytes 4r..4r+3, pixel 0 =
// high nibble of byte 4r
function automatic [31:0] prow(input [255:0] q, input [2:0] r);
    prow = {q[{r, 5'd0} +: 8], q[{r, 5'd8} +: 8], q[{r, 5'd16} +: 8], q[{r, 5'd24} +: 8]};
endfunction

// wide raster, packed 4 bpp tile in two half-regions (plane 0 = low half, plane 1 = high half): row j =
// {high byte 2j, low byte 2j, high byte 2j + 1, low byte 2j + 1}
function automatic [31:0] hrow(input [255:0] q, input [1:0] j);
    hrow = {q[{2'b01, j, 4'b0000} +: 8], q[{2'b00, j, 4'b0000} +: 8], q[{2'b01, j, 4'b1000} +: 8], q[{2'b00, j, 4'b1000} +: 8]};
endfunction

// row of the fetched tile in the format of its layer (wide raster) or k_pk8; MO halves (k_mo16) index {row[1:0], half}
wire  [1:0] w_fmt  = is_mo ? i.k_wmo : i.k_wpf;
wire  [2:0] w_ridx = (is_mo && i.k_mo16) ? {t_row[1:0], m_tx[0]} : t_row;
function automatic [31:0] wrow(input [255:0] q, input [1:0] fmt, input [2:0] r, input rev);
    wrow = fmt == 2'd1 ? prow(q, r) : fmt == 2'd2 ? hrow(q, r[1:0]) : rowq(q, r, rev);
endfunction

always_ff @(posedge clk) begin
    slip_rd <= 1'b0;
    if (r_abandon) begin
        qst    <= tk_req_r && !tk_ack ? VQ_DRN : VQ_IDLE;               // a fetch in flight is drained first
        t_hold <= 1'b0;
        if (tk_ack) tk_req_r <= 1'b0;
    end
    else if (r_go) begin
        qst      <= i.k_scr ? VQ_X0 : i.k_slip != 2'd0 ? VQ_S0 : VQ_P0;
        gy       <= r_gy;
        frame0   <= rn == 8'd0;
        ymap     <= {1'b0, r_gy} + (lc_y ? lc_yv : i.yb);
        if (lc_x) xscr_lat <= lc_xv;                                    // k_lcap: this line's captured scroll
        if (lc_y) yscr_lat <= lc_yv;
        pk       <= 6'd0;
        link     <= 10'd0;
        m_cnt    <= 6'd0;
        visited  <= '0;
        tk_req_r <= 1'b0;
        t_hold   <= 1'b0;
        if (i.k_lpar) begin                                             // per-line parameters of this line
            xscr_lat <= i.xscr;
            yscr_lat <= i.yb;
            aux_lat  <= i.lp_aux;
        end
    end
    else begin
        if (t_hold && !dv) t_hold <= 1'b0;                              // the draw stage took it
        case (qst)
            // scroll words at the frame's first line (alpha port B = 780, 781)
            VQ_X0: qst <= VQ_X1;
            VQ_X1: begin if (frame0) xscr_lat <= alq[15:7]; qst <= VQ_X2; end
            VQ_X2: begin if (frame0) yscr_lat <= alq[15:7]; qst <= VQ_S0; end
            // SLIP entry of the line's band (alpha port B = 7C0 + band)
            VQ_S0: begin slip_rd <= i.k_slip == 2'd2; qst <= VQ_S1; end
            VQ_S1:
                if (i.k_slip == 2'd2) begin slip_rd <= 1'b1; qst <= VQ_S2; end
                else begin
                    link <= i.k_slip_pf ? {2'b00, pfq[7:0]} : alq[9:0];
                    ymap <= {1'b0, gy} + (i.k_ybl ? i.yb : yscr_lat);
                    qst  <= VQ_P0;
                end
            VQ_S2: begin link <= alq[9:0]; qst <= VQ_P0; end
            // playfield: tile pk at map column (xscroll / 8 + pk) & 63, screen x = pk * 8 - (xscroll & 7)
            VQ_P0: begin pf_col <= xs[8:3] + pk; pf_row <= ymap[8:3]; is_mo <= 1'b0; qst <= VQ_P1; end
            VQ_P1: qst <= VQ_P2;
            VQ_P2: begin
                pfw <= pfq;
                pfx <= pfxq;
                if (i.k_look) qst <= VQ_L0;
                else begin
                    t_row <= ymap[2:0];
                    t_bpp <= 3'd4;
                    if (i.pf_zero) begin
                        t_rowq[31:0] <= 32'd0;
                        qst          <= VQ_H;
                    end
                    else begin
                        tk_a_r   <= i.pf_tk_a;
                        tk_str_r <= i.pf_tk_s;
                        tk_req_r <= 1'b1;
                        qst      <= VQ_T1;
                    end
                end
            end
            // lookup: first then second gfx window byte (port A), 1 clock each
            VQ_L0: qst <= VQ_L1;
            VQ_L1: begin lp1 <= gw_q1; qst <= VQ_L2; end
            VQ_L2:
                if (!is_mo || i.lk_go) begin
                    t_bank <= i.lk_bank;
                    t_bpp  <= i.lk_bpp;
                    t_code <= i.lk_code;
                    t_col  <= i.lk_col;
                    t_row  <= is_mo ? i.lk_row : ymap[2:0];
                    qst    <= VQ_T0;
                end
                else begin                                                  // MO lookup without a tile: skipped
                    link <= i.m_link;
                    qst  <= VQ_M0;
                end
            // planes 0-3, then (5 / 6 bpp) planes 4-5
            VQ_T0: begin tk_a_r <= i.t_tk_a; tk_str_r <= i.t_tk_s; tk_req_r <= 1'b1; qst <= VQ_T1; end
            VQ_T1:
                if (tk_ack) begin
                    tk_req_r      <= 1'b0;
                    t_rowq[31:0]  <= i.k_wide ? wrow(tk_q, w_fmt, w_ridx, i.k_plrev)
                                   : i.k_pk8 ? (prow(tk_q, w_ridx) ^ {32{i.k_pkinv}})
                                   : i.k_packed ? krow(tk_q, t_row[1:0]) : rowq(tk_q, t_row, i.k_plrev);
                    t_rowq[47:32] <= 16'hFFFF;                              // absent planes: pen bits 0
                    qst           <= t_bpp == 3'd4 ? VQ_H : VQ_T2;
                end
            VQ_T2: begin tk_a_r <= i.t_tk_a2; tk_req_r <= 1'b1; qst <= VQ_T3; end
            VQ_T3:
                if (tk_ack) begin
                    tk_req_r      <= 1'b0;
                    t_rowq[39:32] <= tk_q[{i.k_wide ? w_ridx : t_row, 3'b000} +: 8];
                    t_rowq[47:40] <= t_bpp == 3'd6 ? tk_q[64 + {i.k_wide ? w_ridx : t_row, 3'b000} +: 8] : 8'hFF;
                    qst           <= VQ_H;
                end
            VQ_H:
                if (!t_hold) begin
                    t_hold  <= 1'b1;
                    t_bytes <= t_rowq;
                    t_hbpp  <= t_bpp;
                    t_mo    <= is_mo;
                    t_wpk   <= w_fmt != 2'd0;
                    t_winv  <= is_mo ? i.k_wminv : i.k_wpinv;
                    if (!is_mo) begin
                        t_xs   <= i.k_wide ? $signed({1'b0, pk, 4'b0000}) - $signed({7'd0, xs[2:0], 1'b0})   // 16-pixel tiles
                                           : $signed({2'b00, pk, 3'b000}) - $signed({8'd0, xs[2:0]});
                        t_hf   <= pfw[15] && !i.pf_nohf;
                        t_attr <= i.pf_attr;
                        t_pri  <= 4'd0;
                        pk     <= pk + 6'd1;
                        qst    <= pk == (i.k_pf42 ? 6'd41 : 6'd42) ? VQ_M0 : VQ_P0;
                    end
                    else begin
                        t_xs   <= m_xb + $signed({4'd0, (i.m_hf ? m_w - m_tx : m_tx), 3'b000});   // hflip: right to left
                        t_hf   <= i.m_hf;
                        t_attr <= i.m_attr;
                        t_pri  <= {i.m_pri3, i.m_pri};
                        m_tx   <= m_tx + 4'd1;
                        if (m_tx == m_w) begin
                            link <= i.m_link;
                            qst  <= VQ_M0;
                        end
                        else qst <= VQ_T0;
                    end
                end
            // motion objects: walk the list
            VQ_M0:
                if (visited[link] || (i.k_max56 && m_cnt == 6'd56)) qst <= i.k_stain || i.k_wait ? VQ_W : VQ_IDLE;
                else begin
                    visited[link] <= 1'b1;
                    m_cnt <= m_cnt + 6'd1;
                    mo_w  <= 2'd0;
                    mo_l  <= link;
                    is_mo <= 1'b1;
                    qst   <= VQ_M1;
                end
            VQ_M1: begin mo_w <= 2'd1; qst <= VQ_M2; end
            VQ_M2: begin w0 <= moq; mo_w <= 2'd2; qst <= VQ_M3; end
            VQ_M3: begin w1 <= moq; mo_w <= 2'd3; qst <= VQ_M4; end
            VQ_M4: begin w2 <= moq; qst <= VQ_M5; end
            VQ_M5: begin w3 <= moq; qst <= VQ_M6; end
            VQ_M6:
                if (i.m_vis) begin
                    m_w  <= {i.m_wh, i.m_w};
                    m_tx <= 4'd0;
                    m_xb <= i.k_wide ? (i.m_xw >= 10'd912 ? $signed({1'b0, i.m_xw}) - 11'sd1024 : $signed({1'b0, i.m_xw}))
                          : i.m_x9 >= 9'd456 ? $signed({2'b00, i.m_x9}) - 11'sd512 : $signed({2'b00, i.m_x9});
                    if (i.k_look) qst <= VQ_L0;
                    else begin
                        t_row  <= i.m_r;
                        t_code <= i.m_code;
                        t_bpp  <= i.k_mo5 ? 3'd5 : 3'd4;
                        qst    <= VQ_T0;
                    end
                end
                else begin
                    link <= i.m_link;
                    qst  <= VQ_M0;
                end
            // the draw stage has written the last MO tile: stain pass (k_stain) or idle
            VQ_W:
                if (!t_hold && !dv) begin
                    st_x   <= 9'd0;
                    st_on  <= 1'b0;
                    st_off <= 1'b0;
                    qst    <= i.k_stain ? VQ_ST0 : VQ_IDLE;
                end
            VQ_ST0: qst <= VQ_ST1;                                            // read MO / priority at st_x
            VQ_ST1: begin                                                     // write {stain, priority} at st_x
                st_on  <= st_act_t && !(st_off && !st_start_t);
                st_off <= st_act_t && st_end_t;
                st_x   <= st_x + 9'd1;
                qst    <= st_x == 9'd335 ? VQ_IDLE : VQ_ST0;
            end
            VQ_DRN:
                if (tk_ack) begin
                    tk_req_r <= 1'b0;
                    qst      <= VQ_IDLE;
                end
            default: qst <= VQ_IDLE;
        endcase
    end
end
assign tk_req    = tk_req_r;
assign tk_a      = tk_a_r;
assign tk_stride = tk_str_r;

// draw stage: 8 pixels of one tile row, one per clock; playfield opaque, MO pen 0 transparent (k_first: first wins)
logic [47:0] d_b;
logic signed [10:0] d_xs;
logic        d_hf, d_mo;
logic        d_wpk, d_winv;
logic  [2:0] d_bpp;
logic  [3:0] d_pri;
logic  [7:0] d_attr;
logic  [3:0] d_cnt;                              // pixel of the tile (16 for a wide-raster playfield tile)
logic        lb_we;
logic  [9:0] lb_a;                               // {layer, x}
logic  [7:0] lb_d;
logic  [2:0] lb_p;
logic        lb_p3;
logic        lb_xh;
logic [511:0] written;

wire        d_dbl  = i.k_wide && !d_mo;                            // wide raster playfield: each source pixel twice
wire  [2:0] d_i    = d_dbl ? d_cnt[3:1] : d_cnt[2:0];
wire  [2:0] d_col  = d_hf ? ~d_i : d_i;
wire  [5:0] d_pen6 = ~{d_b[40 + 3'd7 - d_col], d_b[32 + 3'd7 - d_col], d_b[24 + 3'd7 - d_col],
                       d_b[16 + 3'd7 - d_col], d_b[8 + 3'd7 - d_col], d_b[3'd7 - d_col]};
wire  [3:0] d_pk   = d_b[{~d_col, 2'b00} +: 4];                    // packed: pixel 0 = bits 31:28
wire  [5:0] d_pen6w = d_winv ? d_pen6 : ~d_pen6;                     // wide raster: inversion per layer
wire  [5:0] d_penw = d_wpk ? {2'b00, d_pk ^ {4{d_winv}}}
                   : d_bpp == 3'd4 ? {2'b00, d_pen6w[3:0]} : d_bpp == 3'd5 ? {1'b0, d_pen6w[4:0]} : d_pen6w;
wire  [5:0] d_pen  = i.k_wide ? d_penw : i.k_packed ? {2'b00, d_pk}
                   : d_bpp == 3'd4 ? {2'b00, d_pen6[3:0]} : d_bpp == 3'd5 ? {1'b0, d_pen6[4:0]} : d_pen6;
wire signed [10:0] d_x = d_xs + $signed({7'd0, d_cnt});
wire        d_in   = i.k_wide ? !d_x[10] : (d_x >= 11'sd0 && d_x < 11'sd336);      // wide: 0-1023

always_ff @(posedge clk) begin
    lb_we <= 1'b0;
    if (r_abandon) dv <= 1'b0;
    else if (r_go) written <= '0;
    else if (!dv) begin
        if (t_hold) begin
            dv     <= 1'b1;
            d_b    <= t_bytes;
            d_xs   <= t_xs;
            d_hf   <= t_hf;
            d_mo   <= t_mo;
            d_wpk  <= t_wpk;
            d_winv <= t_winv;
            d_bpp  <= t_hbpp;
            d_attr <= t_attr;
            d_pri  <= t_pri;
            d_cnt  <= 4'd0;
        end
    end
    else begin
        if (d_in) begin
            if (!d_mo) begin
                lb_we <= 1'b1;
                lb_a  <= {1'b0, d_x[8:0]};
                lb_xh <= d_x[9];
                lb_d  <= d_attr | {2'b00, d_pen};
            end
            else if (d_pen != 6'd0 && (!i.k_first || !written[d_x[8:0]])) begin
                written[d_x[8:0]] <= 1'b1;
                lb_we <= 1'b1;
                lb_a  <= {1'b1, d_x[8:0]};
                lb_xh <= d_x[9];
                lb_d  <= {d_attr[7], d_attr[6:0] + {1'b0, d_pen}};
                lb_p  <= d_pri[2:0];
                lb_p3 <= d_pri[3];
            end
        end
        d_cnt <= d_cnt + 4'd1;
        if (d_cnt == (d_dbl ? 4'd15 : 4'd7)) dv <= 1'b0;
    end
end

// alpha renderer: 64-column map, 42 columns
localparam [2:0] R_IDLE = 3'd0, R_A0 = 3'd1, R_A1 = 3'd2, R_A2 = 3'd3, R_A3 = 3'd4, R_A4 = 3'd5, R_AX = 3'd6;
logic  [2:0] rst_ = R_IDLE;
logic  [7:0] a_dly;
logic  [7:0] agy;
logic  [5:0] acol;
logic  [4:0] px;
logic [15:0] aw;
logic  [7:0] ab0, ab1;
logic        al_we;
logic  [8:0] al_x;
logic        al_xh;                              // wide raster: alpha line buffer x bit 9
logic  [7:0] al_d;
logic [10:0] al_ra;
wire         a_start = i.k_alpha && (i.k_adly8 ? a_dly[7] : a_dly[3]);
wire         a_pend  = i.k_alpha && (i.k_adly8 ? a_dly != 8'd0 : a_dly[3:0] != 4'd0);

// alpha pixel (planes {0, 4}, x {0-3, 8-11}, rows 16 bits apart, MSB first; plane offset 0 = pen bit 1):
// in R_AX, the pen of pixel px - 1 (ab1 lands on px = 0); wide raster: pixel (px - 1) / 2 (each drawn twice)
// k_a2lin: planes {0, 1}, x {0, 2, .., 14} (pixel k = bit pair k of the 16-bit row, MSB first)
logic [1:0] a_pen_d;
wire  [4:0] a_px1 = px - 5'd1;
wire  [2:0] a_k   = i.k_wide ? a_px1[3:1] : a_px1[2:0];
always_comb begin
    if (i.k_a2lin)
        case (a_k)
            3'd0: a_pen_d = ab0[7:6];
            3'd1: a_pen_d = ab0[5:4];
            3'd2: a_pen_d = ab0[3:2];
            3'd3: a_pen_d = ab0[1:0];
            3'd4: a_pen_d = ab1[7:6];
            3'd5: a_pen_d = ab1[5:4];
            3'd6: a_pen_d = ab1[3:2];
            default: a_pen_d = ab1[1:0];
        endcase
    else
        case (a_k)
            3'd0: a_pen_d = {ab0[7], ab0[3]};
            3'd1: a_pen_d = {ab0[6], ab0[2]};
            3'd2: a_pen_d = {ab0[5], ab0[1]};
            3'd3: a_pen_d = {ab0[4], ab0[0]};
            3'd4: a_pen_d = {ab1[7], ab1[3]};
            3'd5: a_pen_d = {ab1[6], ab1[2]};
            3'd6: a_pen_d = {ab1[5], ab1[1]};
            default: a_pen_d = {ab1[4], ab1[0]};
        endcase
end

always_ff @(posedge clk) begin
    al_we <= 1'b0;
    a_dly <= {a_dly[6:0], r_go};
    if (r_abandon) begin
        rst_  <= R_IDLE;
        a_dly <= 8'd0;
    end
    else if (a_start) begin
        rst_ <= R_A0;
        agy  <= gy;
        acol <= 6'd0;
    end
    else case (rst_)
        R_A0: begin al_ra <= {agy[7:3], acol}; rst_ <= R_A1; end           // index = row * 64 + col
        R_A1: rst_ <= R_A2;
        R_A2: begin aw <= alq; rst_ <= R_A3; end
        R_A3: rst_ <= R_A4;                                                  // gfx window: first row byte
        R_A4: begin ab0 <= gw_q0; rst_ <= R_AX; px <= 5'd0; end             // gfx window: second row byte
        R_AX: begin
            if (px == 5'd0) ab1 <= gw_q0;
            else begin
                al_we <= 1'b1;
                if (i.k_wide) {al_xh, al_x} <= {acol, a_px1[3:0]};          // 16 pixels per column
                else al_x <= {acol, a_px1[2:0]};
                al_d  <= {i.a_hi, a_pen_d != 2'd0 || i.a_opq, i.a_col, a_pen_d};
            end
            px <= px + 5'd1;
            if (px == (i.k_wide ? 5'd16 : 5'd8)) begin
                acol <= acol + 6'd1;
                rst_ <= acol == 6'd41 ? R_IDLE : R_A0;
            end
        end
        default: rst_ <= R_IDLE;
    endcase
end

assign r_busy = qst != VQ_IDLE || t_hold || dv || rst_ != R_IDLE || a_pend;

// alpha RAM port B: scroll words and the SLIP entry during the producer's first states, else the alpha renderer
wire slip_a = i.k_slip == 2'd2 ? slip_rd : i.k_slip == 2'd1 && qst == VQ_S0;
assign al_rb = (i.k_scr && qst == VQ_X0) ? 11'h780 : (i.k_scr && qst == VQ_X1) ? 11'h781
             : slip_a ? {5'b11111, band_y[8:3]} : al_ra;

always_comb begin
    o          = '0;
    o.qst      = qst;
    o.slot     = rcur[2:0];
    o.gy       = gy;
    o.pf_col   = pf_col;
    o.pf_row   = pf_row;
    o.mo_w     = mo_w;
    o.mo_l     = mo_l;
    o.lb_we    = lb_we;
    o.lb_a     = lb_a;
    o.lb_d     = lb_d;
    o.lb_p     = lb_p;
    o.lb_p3    = lb_p3;
    o.al_we    = al_we;
    o.al_x     = al_x;
    o.al_d     = al_d;
    o.slip_s0  = qst == VQ_S0;
    o.t_row    = t_row;
    o.st_pass  = st_pass;
    o.st_we    = qst == VQ_ST1;
    o.st_x     = st_x;
    o.w0       = w0;
    o.w1       = w1;
    o.w2       = w2;
    o.w3       = w3;
    o.pfw      = pfw;
    o.pfx      = pfx;
    o.lp1      = lp1;
    o.lk_l1    = qst == VQ_L1;
    o.is_mo    = is_mo;
    o.t_bank   = t_bank;
    o.t_bpp    = t_bpp;
    o.m_tx     = m_tx[2:0];
    o.m_txh    = m_tx[3];
    o.lb_xh    = lb_xh;
    o.al_xh    = al_xh;
    o.rnext    = rn;
    o.t_col    = t_col;
    o.t_code   = t_code;
    o.xscr_lat = xscr_lat;
    o.yscr_lat = yscr_lat;
    o.aw       = aw;
    o.agy      = agy;
    o.a_lo     = rst_ != R_A3;
    o.nx_gy    = r_gy;
    o.aux_lat  = aux_lat;
end

endmodule
