//============================================================================
//  Atari68K: ports of the shared Atari video engine (rtl/dispatcher/atari_video.sv)
//  Copyright (C) 2026 Rodimus
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 2 of the License, or (at your option)
//  any later version.
//============================================================================
//
// One engine (instanced once in the dispatcher) renders the playfield, motion objects and alpha of the active board
// into its line buffers. The board supplies timing, the configuration knobs and the format decodes ("glue": tile
// addresses, MO entry fields, lookup PROM fields, attribute bytes), all combinational from the engine's registers in
// ve_o_t, and maps the engine's RAM indices onto its own pool blocks. Boards never instantiate the engine.

package atari_video_pkg;

// producer states (ve_o_t.qst)
localparam [4:0] VQ_IDLE = 5'd0,  VQ_X0 = 5'd1,  VQ_X1 = 5'd2,  VQ_X2 = 5'd3,  VQ_S0 = 5'd4,  VQ_S1 = 5'd5,
                 VQ_S2   = 5'd6,  VQ_P0 = 5'd7,  VQ_P1 = 5'd8,  VQ_P2 = 5'd9,  VQ_L0 = 5'd10, VQ_L1 = 5'd11,
                 VQ_L2   = 5'd12, VQ_T0 = 5'd13, VQ_T1 = 5'd14, VQ_T2 = 5'd15, VQ_T3 = 5'd16, VQ_H  = 5'd17,
                 VQ_M0   = 5'd18, VQ_M1 = 5'd19, VQ_M2 = 5'd20, VQ_M3 = 5'd21, VQ_M4 = 5'd22, VQ_M5 = 5'd23,
                 VQ_M6   = 5'd24, VQ_W  = 5'd25, VQ_ST0 = 5'd26, VQ_ST1 = 5'd27, VQ_DRN = 5'd28;

// board -> engine: timing, knobs, glue
typedef struct packed {
    logic        en;            // lines may start (board init done)
    logic  [8:0] vc;            // beam line 0-261 (0-239 visible)
    logic        line_start;    // last clock of a line (ph 5, hc 455)
    // knobs (static per game)
    logic        k_scr;         // scroll words read by the engine: alpha words 0x780 / 0x781 at the frame's first line
    logic  [1:0] k_slip;        // SLIP entry: 0 none (MO list from link 0), 1 two states, 2 three states (registered)
    logic        k_look;        // lookup through the gfx window port A (states L0-L2) before every tile fetch
    logic        k_max56;       // MO list stops after 56 entries
    logic        k_stain;       // stain pass after the MO list (line-buffer port A read / write)
    logic        k_first;       // MO pixels first-wins (else last-wins)
    logic        k_plrev;       // tile planes: quarter 0 = pen bit 3 (else quarter 3 = pen bit 3)
    logic        k_adly8;       // alpha renderer starts 8 clocks after the producer (else 4)
    logic        k_alpha;       // alpha renderer on
    logic        k_slip_pf;     // SLIP entry read through the playfield RAM (board: playfield port B = SLIP in S0)
    logic        k_pf42;        // 42 playfield tiles per line (else 43)
    logic        k_packed;      // packed 4 bpp tiles: row r = 4 bytes, pixel 0 = bits 31:28, pens not inverted
    logic        k_wait;        // after the MO list, wait for the draw stage before going idle
    logic        k_lpar;        // per-line parameters: xscr, yb and lp_aux (the board's values for the line o.nx_gy) are
                                // latched at every line start into xscr_lat / yscr_lat / aux_lat and used for that line
    logic        k_pk8;         // with k_packed: tiles in an 8-bit region (a tile = 32 contiguous bytes; request plane
                                // stride 8 = the whole tile), row r = bytes 4r .. 4r + 3
    // scroll
    logic        k_pkinv;       // with k_pk8: pens inverted (the region is stored inverted)
    logic  [8:0] xscr;          // playfield x scroll (k_scr = 0)
    logic  [8:0] yb;            // playfield map line = display line + yb (taken at the line start; k_slip 2: SLIP band too)
    logic [15:0] lp_aux;        // k_lpar: a board parameter latched with the scroll at the line start (o.aux_lat)
    // playfield tile from the live playfield word (state P2, k_look = 0)
    logic [21:0] pf_tk_a;       // tile cache plane-0 address
    logic [19:0] pf_tk_s;       // plane stride
    logic        pf_zero;       // no fetch: the tile row bytes are all 0
    logic  [7:0] pf_attr;       // attribute of a playfield tile (from pfw / pfx / t_col / t_bpp)
    // tile fetch from t_code / t_bank / m_tx (state T0; T2 = planes 4-5)
    logic [21:0] t_tk_a, t_tk_a2;
    logic [19:0] t_tk_s;
    // motion object entry decode (from w0-w3, gy, t_col)
    logic        m_vis;         // the entry covers this line
    logic  [2:0] m_r;           // line within the tile
    logic [14:0] m_code;        // tile code of this line's tile row, column 0
    logic  [2:0] m_w;           // width in tiles - 1
    logic  [8:0] m_x9;          // x of column 0 (>= 456 wraps negative)
    logic        m_hf;          // hflip (columns right to left, pixels mirrored)
    logic  [7:0] m_attr;        // attribute (pixel = {attr[7], attr[6:0] + pen})
    logic  [2:0] m_pri;         // priority, written with the pixel (lb_p)
    logic        m_pri3;        // priority bit 3, written with the pixel (lb_p3)
    logic  [9:0] m_link;        // next entry
    // lookup decode (k_look, state L2; from lp1, gw_q1, pfw, w1, is_mo)
    logic        lk_go;         // MO: the lookup gives a tile (else the entry is skipped)
    logic  [2:0] lk_bank, lk_bpp;
    logic [14:0] lk_code;
    logic  [3:0] lk_col;
    logic  [2:0] lk_row;        // MO: line within the tile (playfield: the engine's map line)
    // alpha (from aw): pixel = {a_hi, pen != 0 || a_opq, a_col, pen}
    logic        a_hi, a_opq;
    logic  [3:0] a_col;
    // wide raster (double horizontal resolution, 14.318 MHz pixels; all 0 = the 336-pixel engine). x is 10 bits (line
    // buffer x = {lb_xh, lb_a[8:0]}), a playfield tile is 16 pixels (each source pixel drawn twice, scroll in source
    // pixels), MO x is m_xw (>= 912 wraps negative); the row formats below apply to the wide raster only
    logic        k_wide;
    logic  [1:0] k_wpf, k_wmo;  // wide tile row format, playfield / MO: 0 planar (rowq, k_plrev), 1 packed 4 bpp, 8-bit
                                // region, whole tile per request (row r = bytes 4r..4r+3, plane stride 8), 2 packed 4 bpp,
                                // two half-regions (plane 0 = low half, plane 1 = high half; row j = {hi 2j, lo 2j,
                                // hi 2j + 1, lo 2j + 1})
    logic        k_wpinv, k_wminv;   // wide: playfield / MO pens inverted (the region is stored inverted)
    logic        k_mo16;        // MO tiles are 16 pixels wide: m_w / m_tx count 8-pixel halves, row index {row[1:0], half}
    logic        k_mo5;         // MO tiles are 5 bpp (plane 4 from t_tk_a2)
    logic        pf_nohf;       // playfield tiles are never flipped (bit 15 is not a flip bit)
    logic        k_a2lin;       // alpha characters 2 bpp linear: pixel k = bit pair k of the row (else planes {0, 4})
    logic        k_ring4;       // 4-slot ring (lines start 1-3 ahead; the board uses slot[1:0])
    logic        k_ybl;         // k_slip 1: the playfield map line after the SLIP read is gy + yb (else gy + yscr_lat)
    logic        m_wh;          // MO width bit 3 (m_w is width - 1, in halves with k_mo16)
    logic  [9:0] m_xw;          // wide: MO x of column 0
    logic  [1:0] k_lcap;        // per-line scroll capture {yb, xscr} (games that change the scroll mid-frame): the board
                                // shows its picture lcap_k lines behind the game beam (i.vc = display line); the engine
                                // stores xscr / yb as each game line starts and renders every line with its own values
    logic  [2:0] lcap_k;        // k_lcap: display delay in lines (display line = game line - lcap_k), = the ring lead
} ve_i_t;

// engine -> boards: registers only (the glue reads them combinationally)
typedef struct packed {
    logic  [4:0] qst;
    logic  [2:0] slot;          // line-buffer slot being rendered (display line & 7)
    logic  [7:0] gy;            // map line being rendered (CRT flip applied)
    logic  [5:0] pf_col, pf_row;// playfield RAM index (the board orders them)
    logic  [1:0] mo_w;          // MO RAM word of the entry being read
    logic  [9:0] mo_l;          // MO RAM entry (link)
    logic        lb_we;         // layer line buffer port A: {layer (0 playfield, 1 MO), x}
    logic  [9:0] lb_a;
    logic  [7:0] lb_d;
    logic  [2:0] lb_p;          // MO priority of the pixel written
    logic        lb_p3;         // MO priority bit 3 of the pixel written (m_pri3)
    logic        al_we;         // alpha line buffer port A
    logic  [8:0] al_x;
    logic  [7:0] al_d;
    logic        slip_s0;       // SLIP read state (k_slip 1: the address shows during this state)
    logic  [2:0] t_row;         // tile row being fetched
    logic        st_pass;       // stain pass running (k_stain): line-buffer port A at st_x
    logic        st_we;
    logic  [8:0] st_x;
    logic [15:0] w0, w1, w2, w3;// MO entry words
    logic [15:0] pfw;           // playfield word
    logic  [7:0] pfx;           // playfield extra byte (read with the word)
    logic  [7:0] lp1;           // lookup: first gfx window byte
    logic        lk_l1;         // lookup: second gfx window read (state L1)
    logic        is_mo;         // the tile in the lookup / fetch states is an MO
    logic  [2:0] t_bank, t_bpp, m_tx;
    logic  [3:0] t_col;
    logic [14:0] t_code;
    logic  [8:0] xscr_lat, yscr_lat;   // k_scr: scroll latched at the frame's first line
    logic [15:0] aw;            // alpha word
    logic  [7:0] agy;           // alpha map line
    logic        a_lo;          // alpha character row byte: 0 first, 1 second
    logic  [7:0] nx_gy;         // map line of the next line to render (CRT flip applied; k_lpar: its parameters)
    logic [15:0] aux_lat;       // k_lpar: lp_aux latched at the line start
    // wide raster (k_wide)
    logic        lb_xh;         // line buffer x bit 9
    logic        al_xh;         // alpha line buffer x bit 9
    logic  [7:0] rnext;         // next display line the ring will render (a board may hold en low to prepare it)
    logic        m_txh;         // MO column (half with k_mo16) bit 3
} ve_o_t;

endpackage
