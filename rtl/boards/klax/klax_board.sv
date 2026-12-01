//============================================================================
//  klax_board.sv - Atari Klax (production board) on the Atari68K pools
//  Copyright (C) 2026 Rodimus
//  Based on MAME atari/klax.cpp and atari/atarimo.cpp (Aaron Giles, BSD-3-Clause)
//
//  Boards never instantiate a CPU, sound chip, ROM store or board RAM: this board drives the pool ports
//  (rtl/atari68k_dispatcher.sv, Pool contract in Claude/atari68k_core_2026-11-22.md).
//
//  Clock: clock set 0 = 42.954545 MHz = 3 x 14.318181 MHz. ph = clk / 6: 68000 7.16 MHz (cen_p ph 0, cen_n ph 3),
//  pixel 7.16 MHz; OKI M6295 14.318181 / 16 MHz = clk / 48, pin 7 high. Raster 456 x 262, visible 336 x 240.
//  One 68000, no sound CPU: the OKI sits on the 68000 bus (270001). IRQ4 (autovectored) = scanlines 0 / 64 / 128 / 192
//  (32V timer while not in VBLANK) and VBLANK start, acknowledged at 360000. EEPROM 2816 (2 KB, unlock at 1F0000,
//  locks after a write; reads 0 while unlocked, i.e. with /OE high). Latch 260000 and the watchdog do nothing.
//  Video: one playfield, 60 x 32 tiles scanned by columns, no scroll (no alpha layer), Atari motion objects (8-line
//  SLIP bands, list order = last wins), 4 bpp packed tiles (gfx_8x8x4_packed_msb), palette 512 x IRGB_1555
//  (pal6bit). Merge: the MO pixel shows unless the playfield colour is 15.
//  Pools used:
//    m68k_0           68000 main (68010 build); autovector IRQ4
//    oki_0            OKI M6295 (ROM through the dispatcher's byte port, game_cfg "oki" role)
//    ROM cache        banks 0 / 1 main hi / lo
//    tile cache       playfield ("tiles" role) and MO ("obj" role) tiles; both are 16-bit regions stored as two lanes
//                     (_hi = even bytes at the role base, _lo = odd bytes one lane further, gen_mra LANES). A request
//                     gives plane 0 = 8 _hi bytes, plane 1 = the same 8 _lo bytes (stride = lane size) = 4 tile rows;
//                     planes 2 / 3 are not used.
//    RAM blocks       0 EEPROM 2816, 3/4 playfield + SLIP (3F0000), 5/6 motion objects (3F2000), 7/8 playfield_ext
//                     (3F1000), 9/10 palette (entry high / low byte), 11/12 RAM 3F2800-3F3FFF, 13 PF + MO line buffers,
//                     1/2 + 15 program word cache (data hi / lo, line tags)
//  Bus timing: the 68000 runs without wait states. The CPU samples DTACK 8 clocks after AS (AS seen at ph 1, DS one
//  clock later on a read, six later on a write); a ROM word through the ROM cache takes ~10 (two byte reads). So
//  writes end at once, RAM / IO reads after 3 clocks, and program reads go through a board-local word cache (64 KB
//  direct-mapped, line = 4 words, valid bit per word): a hit ends in 2 clocks, a miss reads the word through the ROM
//  cache and fills it. Measured (+ascyc): every bus cycle 0 wait states except cache misses.
//============================================================================

module klax_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    input  logic [255:0] game_cfg,
    output logic        ce_pix,

    input  logic [47:0] in_ports,          // P1 lo / P1 hi / P2 lo / P2 hi (gen_mra PORTS_BY_MACHINE["klax"])

    output chip_pool_pkg::m68k_i_t         m68k_0_i,
    input  chip_pool_pkg::m68k_o_t         m68k_0_o,
    output logic        m68k_0_cen_p,
    output logic        m68k_0_cen_n,

    output logic        rc_req,
    output logic  [2:0] rc_bank,
    output logic [21:0] rc_a,
    input  logic  [7:0] rc_d,
    input  logic        rc_ack,

    output logic         tk_dsc_en,        // tile cache: no address scramble on this board
    output logic  [21:0] tk_dsc_base,

    output atari_video_pkg::ve_i_t         ve_i,       // shared video engine (dispatcher): timing, knobs, glue
    input  atari_video_pkg::ve_o_t         ve_o,

    output chip_pool_pkg::okim6295_i_t     oki_0_i,          // rom_data / rom_ok come from the dispatcher
    input  chip_pool_pkg::okim6295_o_t     oki_0_o,

    output ram_pool_pkg::pram_i_t [18:0]   pr_i,
    input  ram_pool_pkg::pram_o_t [18:0]   pr_o,

    input  logic        crt_flip,
    input  logic  [3:0] h_adj,
    input  logic  [3:0] v_adj,

    output logic  [7:0] video_r,
    output logic  [7:0] video_g,
    output logic  [7:0] video_b,
    output logic        video_hs,
    output logic        video_vs,
    output logic        video_hblank,
    output logic        video_vblank,

    output logic signed [15:0] audio_l,
    output logic signed [15:0] audio_r,

    input  logic        nv_loaded          // a saved NVRAM (.nvm) was loaded into RAM block 0: skip the power-on default
);

/////////////////////////////  Clock enables  /////////////////////////////

logic [2:0] ph = 3'd0;
logic [5:0] oki_div = 6'd0;
always_ff @(posedge clk) begin
    ph      <= ph == 3'd5 ? 3'd0 : ph + 3'd1;
    oki_div <= oki_div == 6'd47 ? 6'd0 : oki_div + 6'd1;
end

wire run     = ~pause;
wire oki_cen = run && oki_div == 6'd0;                   // 14.318181 MHz / 16
assign m68k_0_cen_p = run && ph == 3'd0;
assign m68k_0_cen_n = run && ph == 3'd3;

/////////////////////////////  Reset-time init  /////////////////////////////

// After reset: EEPROM (block 0, 2 KB) filled with 0xFF (a blank 2816) unless a saved NVRAM was loaded, and the
// program word cache tags (block 15, 8K lines) cleared; CPU held until done
logic        ee_done = 1'b0;
logic [12:0] ee_i;
always_ff @(posedge clk) begin
    if (reset) begin
        ee_done <= 1'b0;
        ee_i    <= 13'd0;
    end
    else if (!ee_done) begin
        ee_i <= ee_i + 13'd1;
        if (ee_i == 13'd8191) ee_done <= 1'b1;
    end
end
wire ee_fill = !ee_done && !nv_loaded && ee_i[12:11] == 2'd0;
wire cpu_rst = reset | ~ee_done;

/////////////////////////////  Video timing  /////////////////////////////

logic [8:0] hc = 9'd0, vc = 9'd0;
wire        line_start = ph == 3'd5 && hc == 9'd455;
always_ff @(posedge clk) begin
    if (ph == 3'd5) begin
        hc <= hc == 9'd455 ? 9'd0 : hc + 9'd1;
        if (hc == 9'd455) vc <= vc == 9'd261 ? 9'd0 : vc + 9'd1;
    end
end
wire vblank = vc >= 9'd240;

wire [8:0] hs_at = 9'd360 + {{5{h_adj[3]}}, h_adj};
wire [8:0] vs_at = 9'd250 + {{5{v_adj[3]}}, v_adj};

/////////////////////////////  68000 address decode  /////////////////////////////

// klax_map: 000000-03FFFF ROM, 0E0000-0E0FFF EEPROM (low byte), 1F0000-1FFFFF EEPROM unlock, 260000 P1 (write: latch,
// unused) / 260002 P2, 270001 OKI, 2E0000 watchdog, 360000 IRQ ack, 3E0000-3E07FF palette (high byte), 3F0000-3F0FFF
// playfield + SLIP (3F0F80), 3F1000-3F1FFF playfield_ext, 3F2000-3F27FF MO, 3F2800-3F3FFF RAM
localparam [3:0] R_NONE = 4'd0, R_ROM = 4'd1, R_EE = 4'd2, R_UNL = 4'd3, R_IN = 4'd4, R_OKI = 4'd5, R_ACK = 4'd6,
                 R_PAL = 4'd7, R_PF = 4'd8, R_PFX = 4'd9, R_MO = 4'd10, R_RAM = 4'd11;
function automatic [3:0] decode(input [23:1] a);
    decode = R_NONE;
    if (a[23:18] == 6'd0)                  decode = R_ROM;
    else if (a[23:12] == 12'h0E0)          decode = R_EE;
    else if (a[23:16] == 8'h1F)            decode = R_UNL;
    else if (a[23:2] == 22'h098000)        decode = R_IN;      // 260000-260003
    else if (a[23:1] == 23'h138000)        decode = R_OKI;     // 270000-270001 (the OKI is on the low byte)
    else if (a[23:1] == 23'h1B0000)        decode = R_ACK;     // 360000
    else if (a[23:11] == 13'h07C0)         decode = R_PAL;     // 3E0000-3E07FF
    else if (a[23:14] == 10'h0FC)
        case (a[13:11])
            3'd0, 3'd1: decode = R_PF;                         // 3F0000-3F0FFF
            3'd2, 3'd3: decode = R_PFX;                        // 3F1000-3F1FFF
            3'd4:       decode = R_MO;                         // 3F2000-3F27FF
            default:    decode = R_RAM;                        // 3F2800-3F3FFF
        endcase
endfunction

wire [21:0] mhi_base   = {game_cfg[17:8], 12'h000};        // maincpu_hi page (game_cfg bytes 1-2)
wire [21:0] mlo_base   = {game_cfg[33:24], 12'h000};       // maincpu_lo (bytes 3-4)
wire [21:0] obj_base   = {game_cfg[161:152], 12'h000};     // obj (bytes 19-20): sprites _hi lane, _lo lane + 0x10000
wire [21:0] tiles_base = {game_cfg[177:168], 12'h000};     // tiles (bytes 21-22): playfield _hi lane, _lo lane + 0x20000

/////////////////////////////  Main CPU bus  /////////////////////////////

wire [23:1] ma   = m68k_0_o.a[23:1];
wire        m_as = !m68k_0_o.as_n;
wire        m_ds = !m68k_0_o.uds_n || !m68k_0_o.lds_n;
wire        m_rw = m68k_0_o.rw;
wire [15:0] md   = m68k_0_o.d[15:0];
wire        m_iack = m68k_0_o.fc == 3'b111;
wire  [3:0] m_reg  = decode(ma);

logic        irq4;
logic        ee_unl;                                      // EEPROM /OE high: writes allowed, reads give 0
logic        m_ev_ack, m_ev_unlock, m_ev_eewr;
logic        oki_wr;
logic  [7:0] oki_d;

// P1 (260000): low byte coins, high byte {stick U D L R, VBLANK (active high), unused, button 1}; P2 (260002): high
// byte {stick, service (active low), unused, button 1}, low byte unused
wire [15:0] in_p1 = {in_ports[15:12], vblank, in_ports[10:8], in_ports[7:0]};
wire [15:0] in_p2 = {in_ports[31:16]};

localparam [2:0] B_IDLE = 3'd0, B_ROMHI = 3'd1, B_ROMGAP = 3'd2, B_ROMLO = 3'd3, B_RAM = 3'd4, B_RAM2 = 3'd5,
                 B_PC = 3'd6, B_DONE = 3'd7;
logic  [2:0] mbst = B_IDLE;
logic [15:0] mrd;
logic        m_we;                                       // pool write, the clock after the write was seen

// program word cache (blocks 1 / 2 data at ma[15:1], block 15 tag at ma[15:3] = {valid word 3..0, ma[17:16]}), read at
// the CPU address every clock; pc_we writes the filled word + updated tag
logic        pc_we;
logic [15:0] pc_d;
logic  [7:0] pc_t;
wire   [7:0] pc_tq  = pr_o[15].a_q;
wire   [3:0] pc_wb  = 4'd1 << ma[2:1];
wire         pc_hit = pc_tq[1:0] == ma[17:16] && |(pc_tq[5:2] & pc_wb);

// The ROM cache is this board's own: the bus FSM drives rc_req / rc_bank / rc_a directly (no arbiter)
always_ff @(posedge clk) begin
    m_we  <= 1'b0;
    pc_we <= 1'b0;
    {m_ev_ack, m_ev_unlock, m_ev_eewr, oki_wr} <= 4'd0;
    if (cpu_rst) begin
        mbst   <= B_IDLE;
        rc_req <= 1'b0;
    end
    else case (mbst)
        B_IDLE:
            if (m_as && !m_iack && m_ds) begin
                if (m_reg == R_ROM && m_rw) mbst <= B_PC;          // word cache: q at ma next clock
                else begin
                    m_we <= !m_rw && m_reg != R_EE;
                    if (!m_rw) begin
                        if (m_reg == R_EE && ee_unl && !m68k_0_o.lds_n) begin m_we <= 1'b1; m_ev_eewr <= 1'b1; end
                        if (m_reg == R_UNL) m_ev_unlock <= 1'b1;
                        if (m_reg == R_ACK) m_ev_ack <= 1'b1;
                        if (m_reg == R_OKI && !m68k_0_o.lds_n) begin oki_wr <= 1'b1; oki_d <= md[7:0]; end
                    end
                    mbst <= m_rw ? B_RAM : B_DONE;                   // a write ends at once (the pool write follows)
                end
            end
        B_PC:
            if (pc_hit) begin
                mrd  <= {pr_o[1].a_q, pr_o[2].a_q};
                mbst <= B_DONE;
            end
            else begin
                rc_bank <= 3'd0;
                rc_a    <= mhi_base + {5'd0, ma[17:1]};
                rc_req  <= 1'b1;
                pc_t    <= pc_tq[1:0] == ma[17:16] ? (pc_tq | {2'b00, pc_wb, 2'b00}) : {2'b00, pc_wb, ma[17:16]};
                mbst    <= B_ROMHI;
            end
        B_ROMHI:
            if (rc_ack) begin
                mrd[15:8] <= rc_d;
                rc_req    <= 1'b0;
                mbst      <= B_ROMGAP;
            end
        B_ROMGAP: begin                                  // rc_req low for this clock (cache handshake)
            rc_bank <= 3'd1;
            rc_a    <= mlo_base + {5'd0, ma[17:1]};
            rc_req  <= 1'b1;
            mbst    <= B_ROMLO;
        end
        B_ROMLO:
            if (rc_ack) begin
                mrd[7:0] <= rc_d;
                rc_req   <= 1'b0;
                pc_we    <= 1'b1;                                    // fill the word cache
                pc_d     <= {mrd[15:8], rc_d};
                mbst     <= B_DONE;
            end
        B_RAM: mbst <= B_RAM2;
        B_RAM2: begin
            case (m_reg)
                R_EE:  mrd <= {8'h00, ee_unl ? 8'h00 : pr_o[0].a_q};
                R_IN:  mrd <= ma[1] ? in_p2 : in_p1;
                R_OKI: mrd <= {8'h00, oki_0_o.dout};
                R_PAL: mrd <= {ma[1] ? pr_o[10].a_q : pr_o[9].a_q, 8'h00};
                R_PF:  mrd <= {pr_o[3].a_q, pr_o[4].a_q};
                R_PFX: mrd <= {pr_o[7].a_q, pr_o[8].a_q};
                R_MO:  mrd <= {pr_o[5].a_q, pr_o[6].a_q};
                R_RAM: mrd <= {pr_o[11].a_q, pr_o[12].a_q};
                default: mrd <= 16'h0000;
            endcase
            mbst <= B_DONE;
        end
        // end of access = data strobes released (not AS): TAS holds AS low across its read and write
        B_DONE: if (!m_as || !m_ds) mbst <= B_IDLE;
        default: mbst <= B_IDLE;
    endcase
end

always_comb begin
    m68k_0_i         = '0;
    m68k_0_i.d       = {16'd0, mrd};
    m68k_0_i.dtack_n = mbst != B_DONE;
    m68k_0_i.dsack_n = 2'b11;
    m68k_0_i.sterm_n = 1'b1;
    m68k_0_i.berr_n  = 1'b1;
    m68k_0_i.halt_n  = ~cpu_rst;                 // external reset = RESET + HALT together (68000 / 68010)
    m68k_0_i.reset_n = ~cpu_rst;
    m68k_0_i.vpa_n   = ~(m_iack && m_as);
    m68k_0_i.avec_n  = 1'b1;
    m68k_0_i.cdis_n  = 1'b1;
    m68k_0_i.ipl_n   = irq4 ? 3'b011 : 3'b111;
    m68k_0_i.br_n    = 1'b1;
    m68k_0_i.bgack_n = 1'b1;
    m68k_0_i.mode    = 1'b0;
end

/////////////////////////////  Interrupts, EEPROM lock  /////////////////////////////

// IRQ4: the 32V timer at scanlines 0 / 64 / 128 / 192 (scanline & 32 == 0, not in VBLANK) and VBLANK start (240), at
// hpos 0; held until a write to 360000. The EEPROM locks at reset and after every write (lock_after_write).
always_ff @(posedge clk) begin
    if (cpu_rst) begin
        irq4   <= 1'b0;
        ee_unl <= 1'b0;
    end
    else begin
        if (ph == 3'd0 && hc == 9'd0 && (vc[5:0] == 6'd0 && !vc[8] || vc == 9'd240)) irq4 <= 1'b1;
        if (m_ev_ack) irq4 <= 1'b0;
        if (m_ev_unlock) ee_unl <= 1'b1;
        if (m_ev_eewr) ee_unl <= 1'b0;
    end
end

/////////////////////////////  OKI M6295 and audio  /////////////////////////////

always_comb begin
    oki_0_i       = '0;
    oki_0_i.reset = cpu_rst;
    oki_0_i.cen   = oki_cen;
    oki_0_i.pin7  = 1'b1;
    oki_0_i.vrst  = 1'b0;
    oki_0_i.wr    = oki_wr;
    oki_0_i.din   = oki_d;
end

// OKI -> mono speaker at 1.0: the chip's output is sample / 65536 of full scale; 16-bit audio = sample / 2
always_ff @(posedge clk) begin
    audio_l <= sat16($signed(oki_0_o.sample) >>> 1);
    audio_r <= sat16($signed(oki_0_o.sample) >>> 1);
end

function automatic [15:0] sat16(input signed [19:0] v);
    sat16 = v > 20'sd32767 ? 16'h7FFF : v < -20'sd32768 ? 16'h8000 : v[15:0];
endfunction

/////////////////////////////  Video engine glue  /////////////////////////////

// The shared video engine (dispatcher, rtl/dispatcher/atari_video.sv) renders the playfield and motion objects into
// block 13 (render-ahead ring, slot = display line & 7; no alpha on this board):
//   block 13 {0, slot, x}: playfield {colour4, pen4} (palette 0x100 + entry; opaque, all 336 pixels)
//   block 13 {1, slot, x}: motion objects {colour4, pen4}, 0 = none (cleared by the display as it reads)
// Per line: SLIP entry of band y / 8 (playfield RAM word 0x7C0 + band, read through the playfield port), the 42
// playfield tiles (column c, row y / 8: word c * 32 + row; code = word & 0x1FFF, hflip = bit 15, colour =
// playfield_ext high byte & 15), then the band's MO list (all linked entries, each once), drawn in list order, last
// wins. Tile row y of a packed 4 bpp tile (code c): bytes {_hi[16c + 2y], _lo[16c + 2y], _hi[16c + 2y + 1],
// _lo[16c + 2y + 1]}, pixel 0 = high nibble of the first byte. This glue gives the engine the tile addresses and the
// MO entry decode (4 consecutive words: w0 link [7:0], w1 code [11:0], w2 x [15:7] / colour [3:0], w3 y [15:7] /
// width - 1 [6:4] / hflip [3] / height - 1 [2:0]).

// tile row r of a motion object x its width in tiles (w + 1), as shifted adds: at most 15 x 8 = 120
function automatic [6:0] rowk(input [3:0] r, input [2:0] w);
    logic [6:0] k;
    k = {4'd0, w} + 7'd1;
    rowk = (r[0] ? k : 7'd0) + (r[1] ? {k[5:0], 1'b0} : 7'd0) + (r[2] ? {k[4:0], 2'b00} : 7'd0)
         + (r[3] ? {k[3:0], 3'b000} : 7'd0);
endfunction

wire [15:0] pfq   = {pr_o[3].b_q, pr_o[4].b_q};
wire [15:0] mw0   = ve_o.w0, mw1 = ve_o.w1, mw2 = ve_o.w2, mw3 = ve_o.w3;
wire  [3:0] m_h1  = {1'b0, mw3[2:0]} + 4'd1;
wire  [8:0] m_row = {1'b0, ve_o.gy} + mw3[15:7] + {2'b00, m_h1, 3'b000};
wire [11:0] m_tc  = ve_o.t_code[11:0] + {9'd0, ve_o.m_tx};

always_comb begin
    ve_i            = '0;
    ve_i.en         = ee_done;
    ve_i.vc         = vc;
    ve_i.line_start = line_start;
    ve_i.k_slip     = 2'd1;
    ve_i.k_slip_pf  = 1'b1;
    ve_i.k_pf42     = 1'b1;
    ve_i.k_packed   = 1'b1;
    ve_i.k_wait     = 1'b1;
    ve_i.pf_tk_a    = tiles_base + {5'd0, pfq[12:0], ve_o.gy[2], 3'b000};
    ve_i.pf_tk_s    = 20'h20000;
    ve_i.pf_attr    = {ve_o.pfx[3:0], 4'd0};
    ve_i.t_tk_a     = obj_base + {6'd0, m_tc, ve_o.t_row[2], 3'b000};
    ve_i.t_tk_s     = 20'h10000;
    ve_i.m_vis      = m_row < {2'b00, m_h1, 3'b000};
    ve_i.m_r        = m_row[2:0];
    ve_i.m_code     = {3'd0, mw1[11:0] + {5'd0, rowk({1'b0, m_row[5:3]}, mw3[6:4])}};
    ve_i.m_w        = mw3[6:4];
    ve_i.m_x9       = mw2[15:7];
    ve_i.m_hf       = mw3[3];
    ve_i.m_attr     = {mw2[3:0], 4'd0};
    ve_i.m_link     = {2'b00, mw0[7:0]};
end
assign tk_dsc_en   = 1'b0;
assign tk_dsc_base = 22'd0;

/////////////////////////////  Display  /////////////////////////////

// per pixel (ph): 0 playfield address, 1 MO address, 2 playfield data, 3 MO data -> merge -> palette address (MO
// entry cleared), 5 RGB out. Merge (klax.cpp screen_update): MO pixel unless the playfield colour is 15.
// Palette entry = {block 9, block 10} (bytes 2n / 2n + 1 of the 8-bit palette RAM, big endian): IRGB_1555, each
// component pal6bit({C5, I}).
logic [8:0] lb_rx;
logic       lb_mo;
logic [7:0] pf8;
logic [8:0] pal_a;
logic       mo_clr;

wire  [7:0] mo8    = pr_o[13].b_q;
wire        mo_v   = mo8[3:0] != 4'd0;
wire [15:0] pal_q  = {pr_o[9].b_q, pr_o[10].b_q};

always_ff @(posedge clk) begin
    ce_pix <= ph == 3'd5;
    mo_clr <= 1'b0;
    case (ph)
        3'd0: begin lb_rx <= crt_flip ? 9'd335 - hc : hc; lb_mo <= 1'b0; end
        3'd1: lb_mo <= 1'b1;
        3'd2: pf8 <= pr_o[13].b_q;
        3'd3: begin
            pal_a  <= (mo_v && pf8[7:4] != 4'hF) ? {1'b0, mo8} : {1'b1, pf8};
            mo_clr <= !vblank && hc < 9'd336;            // visible only: vblank lines alias slots being rendered ahead
        end
        3'd5: begin
            video_hblank <= hc >= 9'd336;
            video_vblank <= vblank;
            video_hs     <= hc >= hs_at && hc < hs_at + 9'd32;
            video_vs     <= vc >= vs_at && vc < vs_at + 9'd3;
            if (hc >= 9'd336 || vblank) {video_r, video_g, video_b} <= 24'd0;
            else begin
                video_r <= {pal_q[14:10], pal_q[15], pal_q[14:13]};
                video_g <= {pal_q[9:5],   pal_q[15], pal_q[9:8]};
                video_b <= {pal_q[4:0],   pal_q[15], pal_q[4:3]};
            end
        end
        default: ;
    endcase
end

/////////////////////////////  RAM pool  /////////////////////////////

wire m_we_hi = m_we && !m68k_0_o.uds_n;
wire m_we_lo = m_we && !m68k_0_o.lds_n;
always_comb begin
    pr_i = '0;
    // 0: EEPROM 2816 2 KB (low byte lane)
    pr_i[0].a_addr = {5'd0, ee_fill ? ee_i[10:0] : ma[11:1]};
    pr_i[0].a_d    = ee_fill ? 8'hFF : md[7:0];
    pr_i[0].a_we   = ee_fill ? 1'b1 : (m_we && m_reg == R_EE);
    // 1 / 2: program word cache data (hi / lo) at ma[15:1]; 15: its line tags at ma[15:3] (cleared after reset)
    pr_i[1].a_addr  = {1'b0, ma[15:1]};  pr_i[1].a_d  = pc_d[15:8];  pr_i[1].a_we  = pc_we;
    pr_i[2].a_addr  = {1'b0, ma[15:1]};  pr_i[2].a_d  = pc_d[7:0];   pr_i[2].a_we  = pc_we;
    pr_i[15].a_addr = {3'd0, ee_done ? ma[15:3] : ee_i};
    pr_i[15].a_d    = ee_done ? pc_t : 8'h00;
    pr_i[15].a_we   = ee_done ? pc_we : 1'b1;
    // 3 / 4: playfield 60 x 32 + spare + SLIP (words 7C0-7FF); B = video engine (SLIP in its S0 state, else playfield)
    pr_i[3].a_addr = {5'd0, ma[11:1]};  pr_i[3].a_d = md[15:8];  pr_i[3].a_we = m_we_hi && m_reg == R_PF;
    pr_i[4].a_addr = {5'd0, ma[11:1]};  pr_i[4].a_d = md[7:0];   pr_i[4].a_we = m_we_lo && m_reg == R_PF;
    pr_i[3].b_addr = ve_o.slip_s0 ? {5'd0, 6'b111110, ve_o.gy[7:3]} : {5'd0, ve_o.pf_col, ve_o.pf_row[4:0]};   // engine
    pr_i[4].b_addr = ve_o.slip_s0 ? {5'd0, 6'b111110, ve_o.gy[7:3]} : {5'd0, ve_o.pf_col, ve_o.pf_row[4:0]};
    // 5 / 6: motion objects (256 x 4 words)
    pr_i[5].a_addr = {6'd0, ma[10:1]};  pr_i[5].a_d = md[15:8];  pr_i[5].a_we = m_we_hi && m_reg == R_MO;
    pr_i[6].a_addr = {6'd0, ma[10:1]};  pr_i[6].a_d = md[7:0];   pr_i[6].a_we = m_we_lo && m_reg == R_MO;
    pr_i[5].b_addr = {6'd0, ve_o.mo_l[7:0], ve_o.mo_w};                // engine: entry = 4 consecutive words
    pr_i[6].b_addr = {6'd0, ve_o.mo_l[7:0], ve_o.mo_w};
    // 7 / 8: playfield_ext (colour in the high byte); B = video engine
    pr_i[7].a_addr = {5'd0, ma[11:1]};  pr_i[7].a_d = md[15:8];  pr_i[7].a_we = m_we_hi && m_reg == R_PFX;
    pr_i[8].a_addr = {5'd0, ma[11:1]};  pr_i[8].a_d = md[7:0];   pr_i[8].a_we = m_we_lo && m_reg == R_PFX;
    pr_i[7].b_addr = {5'd0, ve_o.pf_col, ve_o.pf_row[4:0]};
    // 9 / 10: palette, 8-bit RAM on the high byte lane: byte k = word ma[10:1]; entry k / 2, block 9 = even byte
    // (entry high byte), block 10 = odd byte; B = display
    pr_i[9].a_addr  = {7'd0, ma[10:2]};  pr_i[9].a_d  = md[15:8];  pr_i[9].a_we  = m_we_hi && m_reg == R_PAL && !ma[1];
    pr_i[10].a_addr = {7'd0, ma[10:2]};  pr_i[10].a_d = md[15:8];  pr_i[10].a_we = m_we_hi && m_reg == R_PAL && ma[1];
    pr_i[9].b_addr  = {7'd0, pal_a};
    pr_i[10].b_addr = {7'd0, pal_a};
    // 11 / 12: RAM 3F2800-3F3FFF (word offset 0x1400-0x1FFF)
    pr_i[11].a_addr = {3'd0, ma[13:1]};  pr_i[11].a_d = md[15:8];  pr_i[11].a_we = m_we_hi && m_reg == R_RAM;
    pr_i[12].a_addr = {3'd0, ma[13:1]};  pr_i[12].a_d = md[7:0];   pr_i[12].a_we = m_we_lo && m_reg == R_RAM;
    // 13: playfield + MO line buffers {layer, slot, x}; A = video engine draw stage, B = display (clears MO entries)
    pr_i[13].a_addr = {3'd0, ve_o.lb_a[9], ve_o.slot, ve_o.lb_a[8:0]};  pr_i[13].a_d = ve_o.lb_d;  pr_i[13].a_we = ve_o.lb_we;
    pr_i[13].b_addr = {3'd0, lb_mo, vc[2:0], lb_rx};          pr_i[13].b_d = 8'd0;  pr_i[13].b_we = mo_clr;
end

/* verilator lint_off UNUSED */
wire unused = ^{game_cfg, in_ports, m68k_0_o, pr_o, mw0[15:8], mw1[15:12], mw2[6:4], ve_o, oki_0_o.idle,
                oki_0_o.rom_addr, oki_0_o.rom_rd, oki_0_o.sample_ce};
/* verilator lint_on UNUSED */

endmodule
