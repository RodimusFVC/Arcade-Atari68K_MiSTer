//============================================================================
//  sys1_board.sv - Atari System 1 (Marble Madness, Peter Pack Rat, Indiana Jones, Road Runner, Road Blasters,
//  Relief Pitcher) on the Atari68K pools
//  Copyright (C) 2026 Rodimus
//  Based on MAME atari/atarisy1.cpp, atari/atarisy1_v.cpp, atari/atarimo.cpp (Aaron Giles, BSD-3-Clause)
//
//  Boards never instantiate a CPU, sound chip, ROM store or board RAM: this board drives the pool ports
//  (rtl/atari68k_dispatcher.sv, Pool contract in Claude/atari68k_core_2026-11-22.md).
//
//  Clock: clock set 0 = 42.954545 MHz = 3 x 14.318181 MHz. ph = clk / 6: 68010 7.16 MHz (cen_p ph 0, cen_n ph 3),
//  pixel 7.16 MHz; clk / 24 = 1.79 MHz (6502 cycle minimum, POKEY); clk / 12 = 3.58 MHz (YM2151); ADC0809
//  14.318181 / 16 MHz (pool slot). Raster 456 x 262, visible 336 x 240.
//  game_cfg: byte 0 = slapstic (0 137412-103, 1 -107, 2 -105, 3 -108, 4 -109, 5 -110, 6 none); bytes 1-22 ROM role
//  bases; byte 23 = tile banks present (tiles region / 0x80000); byte 24 = input mode (0 none, 1 trackball, 2
//  digital stick through the ADC, 3 analog stick P1 on ADC 6 / 7, 4 steering + pedal on ADC 2, 5 analog sticks P1 / P2
//  on ADC 4-7); byte 25 = flags (bit 0 speech board: 6522 VIA + TMS5220C, bit 1 MO timer interrupts (IRQ3), bit 2 ADC,
//  bit 3 alpha ROM 16 KB).
//  analog = {IN3, IN2, IN1, IN0}: the analog port values (trackball counters, sticks, steering, pedal).
//  Pools used:
//    m68k_0           68010 main, autovectored interrupts (VPA on IACK): IRQ2 ADC, IRQ3 MO timer, IRQ4 VBLANK,
//                     IRQ6 sound response
//    t65_0            6502 sound CPU; its enable is held back until the cycle's data is ready (ROM cache misses)
//    ym2151_0, pokey_0, tms5220rsws_0, via6522_0, adc_0
//    slapstic_2 (107), slapstic_4..8 (103 / 105 / 108 / 109 / 110): the set's chip sees every main CPU access
//    ROM cache        68010 program misses (banks 0 / 1 = maincpu_hi / _lo), 6502 program (bank 2 = snd); one board
//                     arbiter in front of it (68010 first)
//    tile cache       playfield + MO tiles ("tiles" role, packed: bank b plane p at ((b - 1) * 6 + p) * 0x8200)
//    gfx window       alpha chars at window 0x0000 (port B), graphics PROMs at the "proms" role (port A)
//    RAM blocks       0 EEPROM 2804, 1/2 + 16 program word cache (data hi / lo, line tags), 3/4 playfield,
//                     5/6 motion objects, 7/8 alpha, 9/10 palette, 11/12 RAM 400000, 13 playfield + MO line buffers,
//                     14 alpha line buffers, 15 6502 RAM
//  Bus timing (as the Klax board): writes end at once, RAM / IO reads after 3 clocks, program reads through a
//  board-local word cache (64 KB direct-mapped on the physical program address, the slapstic bank included).
//============================================================================

module sys1_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    input  logic [255:0] game_cfg,
    output logic        ce_pix,

    input  logic [47:0] in_ports,          // F60000 low byte / 1820 / IN0 / F60000 high byte (gen_mra PORTS_BY_MACHINE)
    input  logic [31:0] analog,            // {IN3, IN2, IN1, IN0} analog port values

    output chip_pool_pkg::m68k_i_t         m68k_0_i,
    input  chip_pool_pkg::m68k_o_t         m68k_0_o,
    output logic        m68k_0_cen_p,
    output logic        m68k_0_cen_n,

    output logic        rc_req,
    output logic  [2:0] rc_bank,
    output logic [21:0] rc_a,
    input  logic  [7:0] rc_d,
    input  logic        rc_ack,

    output logic [14:0] gw_a0,             // gfx window port B (alpha chars), read by the video engine
    output logic [14:0] gw_a1,             // gfx window port A: PROM scan, video engine lookups
    input  logic  [7:0] gw_q1,

    output logic         tk_dsc_en,        // tile cache: no address scramble on this board
    output logic  [21:0] tk_dsc_base,

    output atari_video_pkg::ve_i_t         ve_i,       // shared video engine (dispatcher): timing, knobs, glue
    input  atari_video_pkg::ve_o_t         ve_o,
    input  logic [10:0] ve_al_rb,          // engine's alpha RAM port B address

    output chip_pool_pkg::t65_i_t          t65_0_i,
    input  chip_pool_pkg::t65_o_t          t65_0_o,
    output chip_pool_pkg::ym2151_i_t         ym2151_0_i,
    input  chip_pool_pkg::ym2151_o_t         ym2151_0_o,
    output chip_pool_pkg::pokey_i_t        pokey_0_i,
    input  chip_pool_pkg::pokey_o_t        pokey_0_o,
    output chip_pool_pkg::tms5220rsws_i_t  tms5220rsws_0_i,
    input  chip_pool_pkg::tms5220rsws_o_t  tms5220rsws_0_o,
    output chip_pool_pkg::via6522_i_t      via6522_0_i,
    input  chip_pool_pkg::via6522_o_t      via6522_0_o,
    output chip_pool_pkg::adc0808_i_t      adc_0_i,
    input  chip_pool_pkg::adc0808_o_t      adc_0_o,
    output chip_pool_pkg::slapstic_i_t     slapstic_2_i,
    input  chip_pool_pkg::slapstic_o_t     slapstic_2_o,
    output chip_pool_pkg::slapstic_i_t     slapstic_4_i,
    input  chip_pool_pkg::slapstic_o_t     slapstic_4_o,
    output chip_pool_pkg::slapstic_i_t     slapstic_5_i,
    input  chip_pool_pkg::slapstic_o_t     slapstic_5_o,
    output chip_pool_pkg::slapstic_i_t     slapstic_6_i,
    input  chip_pool_pkg::slapstic_o_t     slapstic_6_o,
    output chip_pool_pkg::slapstic_i_t     slapstic_7_i,
    input  chip_pool_pkg::slapstic_o_t     slapstic_7_o,
    output chip_pool_pkg::slapstic_i_t     slapstic_8_i,
    input  chip_pool_pkg::slapstic_o_t     slapstic_8_o,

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

wire [2:0] slap_sel = game_cfg[2:0];
wire [2:0] nbanks   = game_cfg[186:184];               // byte 23: tile banks present
wire [2:0] in_mode  = game_cfg[194:192];               // byte 24
wire       has_sp   = game_cfg[200];                   // byte 25 bit 0: speech board (VIA + TMS5220C)
wire       has_tmr  = game_cfg[201];                   // bit 1: MO timer interrupts
wire       has_adc  = game_cfg[202];                   // bit 2: ADC0809
wire       al16     = game_cfg[203];                   // bit 3: 16 KB alpha ROM (1024 chars; else 512)
wire       has_slap = slap_sel != 3'd6;

/////////////////////////////  Clock enables  /////////////////////////////

logic [2:0] ph = 3'd0;
logic [4:0] div24 = 5'd0;
always_ff @(posedge clk) begin
    ph    <= ph == 3'd5 ? 3'd0 : ph + 3'd1;
    div24 <= div24 == 5'd23 ? 5'd0 : div24 + 5'd1;
end

wire run    = ~pause;
wire ce_179 = run && div24 == 5'd0;                          // POKEY
wire ce_358 = run && (div24 == 5'd0 || div24 == 5'd12);      // YM2151 cen
assign m68k_0_cen_p = run && ph == 3'd0;
assign m68k_0_cen_n = run && ph == 3'd3;

/////////////////////////////  Reset-time init  /////////////////////////////

// After reset, with the CPUs held: EEPROM (block 0, 512 B) filled with 0xFF (a blank 2804) unless a saved NVRAM was
// loaded; the program word cache tags (block 16, 8K lines) cleared; the graphics PROMs scanned for the first playfield
// lookup entry with a bank present (graphics element 1: playfield entries whose bank is absent use it)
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
wire ee_fill = !ee_done && !nv_loaded && ee_i[12:9] == 4'd0;
wire cpu_rst = reset | ~ee_done;

wire [14:0] prom_w = {game_cfg[106:104], 12'h000};       // proms role base (index-0 page, inside the gfx window)

// PROM decode (atarisy1_v.cpp decode_gfx / get_bank): bpp, tile offset, bank 1-7 (0 = none)
function automatic [2:0] g_bpp(input [7:0] p2);
    g_bpp = p2[4] ? (p2[5] ? 3'd6 : 3'd5) : 3'd4;
endfunction
function automatic [2:0] g_bank(input [7:0] p1, input [7:0] p2);
    g_bank = !p1[4] ? 3'd1 : !p1[5] ? 3'd2 : !p1[6] ? 3'd3 : !p1[7] ? 3'd4 : !p2[6] ? 3'd5
           : !p2[7] ? (!p2[3] ? 3'd7 : 3'd6) : 3'd0;
endfunction

logic  [7:0] sc_p1;
logic        fb_found;
logic  [2:0] fb_bank, fb_bpp;
wire   [7:0] sc_e  = ee_i[11:4];
wire  [14:0] sc_a  = prom_w + {6'd0, ee_i[0], sc_e};       // phase 0: PROM1[e], phase 1: PROM2[e]
wire   [2:0] sc_bk = g_bank(sc_p1, gw_q1);
always_ff @(posedge clk) begin
    if (reset) begin
        fb_found <= 1'b0;
        fb_bank  <= 3'd1;
        fb_bpp   <= 3'd4;
    end
    else if (!ee_done && !ee_i[12]) begin
        if (ee_i[3:0] == 4'd1) sc_p1 <= gw_q1;
        if (ee_i[3:0] == 4'd2 && !fb_found && sc_bk != 3'd0 && sc_bk <= nbanks) begin
            fb_found <= 1'b1;
            fb_bank  <= sc_bk;
            fb_bpp   <= g_bpp(gw_q1);
        end
    end
end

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

// display beam = game beam - 7 lines (engine k_lcap): Road Blasters writes the scroll on every line, so a line is
// rendered only after the game beam has started it (its scroll final) and the 8-slot ring keeps its 7-line lead for
// the DDR3 tile fetches. The game side (interrupts, VBLANK input, scroll model, timers) stays on vc; the picture, the
// sync pulses and the line-buffer reads use dvc (7 lines of latency, nothing moves on screen).
wire [8:0] dvc     = vc >= 9'd7 ? vc - 9'd7 : vc + 9'd255;
wire       dvblank = dvc >= 9'd240;

wire [8:0] hs_at = 9'd360 + {{5{h_adj[3]}}, h_adj};
wire [8:0] vs_at = 9'd250 + {{5{v_adj[3]}}, v_adj};

/////////////////////////////  68010 address decode  /////////////////////////////

// main_map: 000000-07FFFF ROM, 080000-087FFF slapstic window (8 KB bank, mirror 6000), 2E0000 IRQ3 state,
// 400000-401FFF RAM, 800000 xscroll, 820000 yscroll, 840000 priority pens, 860001 bank select, 880001 watchdog,
// 8A0001 IRQ4 ack, 8C0001 EEPROM unlock, 900000-9FFFFF cartridge RAM (unused: no access seen in any game), A00000
// playfield, A02000 MO, A03000 alpha, B00000 palette, F00000-F003FF EEPROM (low byte), F20000-F20007 trackball,
// F40000-F4001F ADC (low byte), F60000-F60003 switches, F80001 / FE0001 sound command, FC0001 sound response
localparam [4:0] R_NONE = 5'd0, R_ROM = 5'd1, R_SLAP = 5'd2, R_INT3 = 5'd3, R_RAM = 5'd4, R_XS = 5'd5, R_YS = 5'd6,
                 R_PRI = 5'd7, R_BANK = 5'd8, R_ACK = 5'd9, R_UNL = 5'd10, R_PF = 5'd11, R_MO = 5'd12, R_AL = 5'd13,
                 R_PAL = 5'd14, R_EE = 5'd15, R_TB = 5'd16, R_ADC = 5'd17, R_SW = 5'd18, R_SL = 5'd19, R_ML = 5'd20;
function automatic [4:0] decode(input [23:1] a, input slap);
    decode = R_NONE;
    if (a[23:19] == 5'd0)                         decode = R_ROM;
    else if (a[23:15] == 9'h010 && slap)          decode = R_SLAP;
    else if (a[23:1] == 23'h170000)               decode = R_INT3;    // 2E0000
    else if (a[23:13] == 11'h200)                 decode = R_RAM;     // 400000-401FFF
    else if (a[23:1] == 23'h400000)               decode = R_XS;      // 800000
    else if (a[23:1] == 23'h410000)               decode = R_YS;      // 820000
    else if (a[23:1] == 23'h420000)               decode = R_PRI;     // 840000
    else if (a[23:1] == 23'h430000)               decode = R_BANK;    // 860000
    else if (a[23:1] == 23'h450000)               decode = R_ACK;     // 8A0000
    else if (a[23:1] == 23'h460000)               decode = R_UNL;     // 8C0000
    else if (a[23:13] == 11'h500)                 decode = R_PF;      // A00000-A01FFF
    else if (a[23:12] == 12'hA02)                 decode = R_MO;      // A02000-A02FFF
    else if (a[23:12] == 12'hA03)                 decode = R_AL;      // A03000-A03FFF
    else if (a[23:11] == 13'h1600)                decode = R_PAL;     // B00000-B007FF
    else if (a[23:10] == 14'h3C00)                decode = R_EE;      // F00000-F003FF
    else if (a[23:3] == 21'h1E4000)               decode = R_TB;      // F20000-F20007
    else if (a[23:5] == 19'h7A000)                decode = R_ADC;     // F40000-F4001F
    else if (a[23:2] == 22'h3D8000)               decode = R_SW;      // F60000-F60003
    else if (a[23:1] == 23'h7C0000 || a[23:1] == 23'h7F0000) decode = R_SL;   // F80000 / FE0000
    else if (a[23:1] == 23'h7E0000)               decode = R_ML;      // FC0000
endfunction

wire [21:0] hi_base  = {game_cfg[17:8], 12'h000};            // maincpu_hi page (game_cfg bytes 1-2)
wire [21:0] lo_base  = {game_cfg[33:24], 12'h000};           // maincpu_lo page (bytes 3-4)
wire [21:0] snd_base = {game_cfg[81:72], 12'h000};           // snd page (bytes 9-10)

/////////////////////////////  Main CPU bus  /////////////////////////////

wire [23:1] ma     = m68k_0_o.a[23:1];
wire        m_as   = !m68k_0_o.as_n;
wire        m_ds   = !m68k_0_o.uds_n || !m68k_0_o.lds_n;
wire        m_rw   = m68k_0_o.rw;
wire [15:0] md     = m68k_0_o.d[15:0];
wire        m_iack = m68k_0_o.fc == 3'b111;
wire  [4:0] m_reg  = decode(ma, has_slap);

// slapstic: the set's chip banks 080000-081FFF (mirrored over 080000-087FFF) among the four 8 KB banks at 0x80000
logic [1:0] sbank;
always_comb
    case (slap_sel)
        3'd0:    sbank = slapstic_4_o.bank;
        3'd1:    sbank = slapstic_2_o.bank;
        3'd2:    sbank = slapstic_5_o.bank;
        3'd3:    sbank = slapstic_6_o.bank;
        3'd4:    sbank = slapstic_7_o.bank;
        default: sbank = slapstic_8_o.bank;
    endcase
// physical program word address (maincpu region / 2): ROM = a[18:1], slapstic window = 0x40000 + bank * 0x1000 + a[12:1]
wire [18:0] pw = m_reg == R_SLAP ? {1'b1, 4'b0000, sbank, ma[12:1]} : {1'b0, ma[18:1]};

localparam [2:0] B_IDLE = 3'd0, B_ROMHI = 3'd1, B_ROMGAP = 3'd2, B_ROMLO = 3'd3, B_RAM = 3'd4, B_RAM2 = 3'd5,
                 B_PC = 3'd6, B_DONE = 3'd7;
logic  [2:0] bst = B_IDLE;
logic [15:0] rd;
logic        m_we;                               // pool write, the clock after the write was seen
logic        m_req, m_ack;
logic  [2:0] m_bank;
logic [21:0] m_a;
logic  [7:0] arb_d;

// program word cache (blocks 1 / 2 data at pw[14:0], block 16 tag at pw[14:2] = {valid word 3..0, pw[18:15]}), read
// at the CPU address every clock; pc_we writes the filled word + updated tag
logic        pc_we;
logic [15:0] pc_d;
logic  [7:0] pc_t;
wire   [7:0] pc_tq  = pr_o[16].a_q;
wire   [3:0] pc_wb  = 4'd1 << pw[1:0];
wire         pc_hit = pc_tq[3:0] == pw[18:15] && |(pc_tq[7:4] & pc_wb);

// word cache prefetch state used by the bus FSM (prefetcher below the ROM cache arbiter)
logic [18:0] pf_w;
logic  [7:0] pf_t;
logic        pf_wr;                                                  // P_NX writes (not a skip)
logic  [2:0] pfst_q;                                                 // = pfst
wire         pf_we   = pfst_q == 3'd7 && pf_wr;                      // P_NX
wire         pf_line = pw[14:2] == pf_w[14:2];
logic        pc_conf;                                                // a prefetch wrote the CPU fill's tag line

// events into the shared latch / interrupt block below
logic        ev_snd_wr, ev_main_rd, ev_vbl_ack, ev_ee_unlock, ev_ee_wr, ev_slap, ev_ys, ev_adc, ev_bank;
logic  [7:0] ev_snd_d;
logic [23:1] slap_a;
logic        slap_cs;
logic  [2:0] adc_ch;
logic        adc_a4;

logic  [7:0] bsel;                               // 860001: 7 sound run, 5:3 MO bank, 2 playfield tile bank
wire   [2:0] mo_bank = bsel[5:3];
wire         tbank   = bsel[2];
logic [15:0] xscroll, yscroll, prio_pens;
logic        ee_unl;
logic        snd_pend, main_pend, irq4, irq3, ajs_en;
logic  [7:0] snd_latch, main_latch;
logic  [7:0] tb_cur [0:3];                       // trackball: {P1 x + y, P1 x - y, P2 x + y, P2 x - y}

wire  [7:0] in_sw  = {snd_pend, in_ports[6], 1'b1, ~vblank, in_ports[3:0]};      // F60000 low byte
wire  [7:0] an0 = analog[7:0], an1 = analog[15:8], an2 = analog[23:16], an3 = analog[31:24];

always_ff @(posedge clk) begin
    m_we  <= 1'b0;
    pc_we <= 1'b0;
    {ev_snd_wr, ev_main_rd, ev_vbl_ack, ev_ee_unlock, ev_ee_wr, ev_slap, ev_ys, ev_adc, ev_bank} <= 9'd0;
    if (cpu_rst) begin
        bst       <= B_IDLE;
        m_req     <= 1'b0;
        bsel      <= 8'd0;                        // machine_reset: bankselect_w(0) (sound CPU held in reset)
        xscroll   <= 16'd0;
        yscroll   <= 16'd0;
        prio_pens <= 16'd0;
        tb_cur[0] <= 8'd0; tb_cur[1] <= 8'd0; tb_cur[2] <= 8'd0; tb_cur[3] <= 8'd0;
    end
    else case (bst)
        B_IDLE:
            if (m_as && !m_iack && m_ds) begin
                slap_a  <= ma;
                slap_cs <= ma[23:15] == 9'h010;
                if ((m_reg == R_ROM || m_reg == R_SLAP) && m_rw) bst <= B_PC;     // word cache: q at pw next clock
                else begin
                    m_we <= !m_rw && m_reg != R_EE;
                    if (!m_rw) begin
                        if (m_reg == R_EE && ee_unl && !m68k_0_o.lds_n) begin m_we <= 1'b1; ev_ee_wr <= 1'b1; end
                        if (m_reg == R_UNL) ev_ee_unlock <= 1'b1;
                        if (m_reg == R_ACK) ev_vbl_ack <= 1'b1;
                        if (m_reg == R_BANK && !m68k_0_o.lds_n) begin bsel <= md[7:0]; ev_bank <= 1'b1; end
                        if (m_reg == R_SL && !m68k_0_o.lds_n) begin ev_snd_wr <= 1'b1; ev_snd_d <= md[7:0]; end
                        if (m_reg == R_XS) begin
                            if (!m68k_0_o.uds_n) xscroll[15:8] <= md[15:8];
                            if (!m68k_0_o.lds_n) xscroll[7:0]  <= md[7:0];
                        end
                        if (m_reg == R_YS) begin
                            if (!m68k_0_o.uds_n) yscroll[15:8] <= md[15:8];
                            if (!m68k_0_o.lds_n) yscroll[7:0]  <= md[7:0];
                            ev_ys <= 1'b1;
                        end
                        if (m_reg == R_PRI) begin
                            if (!m68k_0_o.uds_n) prio_pens[15:8] <= md[15:8];
                            if (!m68k_0_o.lds_n) prio_pens[7:0]  <= md[7:0];
                        end
                        if (m_reg == R_ADC && has_adc && !m68k_0_o.lds_n) begin
                            ev_adc <= 1'b1; adc_ch <= ma[3:1]; adc_a4 <= ma[4];
                        end
                    end
                    else begin
                        if (m_reg == R_ML) ev_main_rd <= 1'b1;
                        if (m_reg == R_ADC && has_adc) begin ev_adc <= 1'b1; adc_ch <= ma[3:1]; adc_a4 <= ma[4]; end
                        if (m_reg == R_TB && !ma[1]) begin                          // even ports: sample the axes
                            tb_cur[{ma[2], 1'b0}] <= ma[2] ? an2 + an3 : an0 + an1;
                            tb_cur[{ma[2], 1'b1}] <= ma[2] ? an2 - an3 : an0 - an1;
                        end
                    end
                    bst <= m_rw ? B_RAM : B_DONE;                                   // a write ends at once
                end
            end
        B_PC:
            if (pc_hit) begin
                rd  <= {pr_o[1].a_q, pr_o[2].a_q};
                bst <= B_DONE;
            end
            else begin
                m_bank <= 3'd0;
                m_a    <= hi_base + {3'd0, pw};
                m_req  <= 1'b1;
                pc_t   <= pc_tq[3:0] == pw[18:15] ? (pc_tq | {pc_wb, 4'b0000}) : {pc_wb, pw[18:15]};
                bst    <= B_ROMHI;
            end
        B_ROMHI:
            if (m_ack) begin
                rd[15:8] <= arb_d;
                m_req    <= 1'b0;
                bst      <= B_ROMGAP;
            end
        B_ROMGAP: begin
            m_bank <= 3'd1;
            m_a    <= lo_base + {3'd0, pw};
            m_req  <= 1'b1;
            bst    <= B_ROMLO;
        end
        B_ROMLO:
            if (m_ack) begin
                rd[7:0] <= arb_d;
                m_req   <= 1'b0;
                pc_we   <= 1'b1;                                                    // fill the word cache
                pc_d    <= {rd[15:8], arb_d};
                if (pc_conf || (pf_we && pf_line)) pc_t <= {pc_wb, pw[18:15]};      // a prefetch wrote the line
                bst     <= B_DONE;
            end
        B_RAM: bst <= B_RAM2;
        B_RAM2: begin
            case (m_reg)
                R_INT3: rd <= {8'h00, irq3, 7'd0};
                R_RAM:  rd <= {pr_o[11].a_q, pr_o[12].a_q};
                R_PF:   rd <= {pr_o[3].a_q, pr_o[4].a_q};
                R_MO:   rd <= {pr_o[5].a_q, pr_o[6].a_q};
                R_AL:   rd <= {pr_o[7].a_q, pr_o[8].a_q};
                R_PAL:  rd <= {pr_o[9].a_q, pr_o[10].a_q};
                R_EE:   rd <= {8'h00, pr_o[0].a_q};
                R_TB:   rd <= {8'h00, in_mode == 3'd1 ? tb_cur[ma[2:1]] : in_mode == 3'd4 ? {1'b0, an0[6:0]} : 8'hFF};
                R_ADC:  rd <= {8'h00, has_adc ? adc_0_o.dout : 8'hFF};
                R_SW:   rd <= {in_ports[31:24], in_sw};                     // high byte: indytempc flip setting
                R_ML:   rd <= {8'h00, main_latch};
                default: rd <= 16'h0000;
            endcase
            bst <= B_DONE;
        end
        // end of access = data strobes released (not AS): TAS holds AS low across its read and write
        B_DONE:
            if (!m_as || !m_ds) begin
                ev_slap <= 1'b1;                                                    // slapstic strobe: end of access
                bst     <= B_IDLE;
            end
        default: bst <= B_IDLE;
    endcase
end

wire       irq2 = has_adc && ajs_en && adc_0_o.eoc;
wire [2:0] ipl  = main_pend ? 3'd6 : irq4 ? 3'd4 : irq3 ? 3'd3 : irq2 ? 3'd2 : 3'd0;

always_comb begin
    m68k_0_i         = '0;
    m68k_0_i.d       = {16'd0, rd};
    m68k_0_i.dtack_n = bst != B_DONE;
    m68k_0_i.dsack_n = 2'b11;
    m68k_0_i.sterm_n = 1'b1;
    m68k_0_i.berr_n  = 1'b1;
    m68k_0_i.halt_n  = ~cpu_rst;                // external reset = RESET + HALT together (68000 / 68010)
    m68k_0_i.reset_n = ~cpu_rst;
    m68k_0_i.vpa_n   = ~(m_iack && m_as);
    m68k_0_i.avec_n  = 1'b1;
    m68k_0_i.cdis_n  = 1'b1;
    m68k_0_i.ipl_n   = ~ipl;
    m68k_0_i.br_n    = 1'b1;
    m68k_0_i.bgack_n = 1'b1;
    m68k_0_i.mode    = 1'b0;
end

// slapstic slots: the set's chip sees every main CPU access; the others stay in reset
always_comb begin
    slapstic_4_i        = '0;
    slapstic_4_i.rst    = cpu_rst || slap_sel != 3'd0;
    slapstic_4_i.access = ev_slap;
    slapstic_4_i.cs     = slap_cs;
    slapstic_4_i.a      = slap_a[14:1];
    slapstic_2_i        = slapstic_4_i;
    slapstic_2_i.rst    = cpu_rst || slap_sel != 3'd1;
    slapstic_5_i        = slapstic_4_i;
    slapstic_5_i.rst    = cpu_rst || slap_sel != 3'd2;
    slapstic_6_i        = slapstic_4_i;
    slapstic_6_i.rst    = cpu_rst || slap_sel != 3'd3;
    slapstic_7_i        = slapstic_4_i;
    slapstic_7_i.rst    = cpu_rst || slap_sel != 3'd4;
    slapstic_8_i        = slapstic_4_i;
    slapstic_8_i.rst    = cpu_rst || slap_sel != 3'd5;
end

/////////////////////////////  ADC0809  /////////////////////////////

// adc_w: start a conversion on channel a[3:1]; A4 = a[4] high disables the IRQ2 path. adc_r returns the result and
// restarts the same channel (adc_w(offset, 0)). Inputs by mode: 2 digital stick (ch0 R, ch1 L, ch2 D, ch3 U: 0xF0 /
// 0x00), 3 analog stick P1 (ch6 Y, ch7 X), 4 pedal (ch2), 5 analog sticks (ch4 P1 Y, ch5 P1 X, ch6 P2 Y, ch7 P2 X)
wire [7:0] dj_r = in_ports[23] ? 8'hF0 : 8'h00;
wire [7:0] dj_l = in_ports[22] ? 8'hF0 : 8'h00;
wire [7:0] dj_d = in_ports[21] ? 8'hF0 : 8'h00;
wire [7:0] dj_u = in_ports[20] ? 8'hF0 : 8'h00;
always_comb begin
    adc_0_i       = '0;
    adc_0_i.reset = cpu_rst || !has_adc;
    adc_0_i.aos   = ev_adc;
    adc_0_i.rd    = ev_adc;
    adc_0_i.addr  = adc_ch;
    case (in_mode)
        3'd2:    adc_0_i.vin = {32'hFFFFFFFF, dj_u, dj_d, dj_l, dj_r};
        3'd3:    adc_0_i.vin = {an1, an0, 48'hFFFFFFFFFFFF};
        3'd4:    adc_0_i.vin = {40'hFFFFFFFFFF, an1, 16'hFFFF};
        3'd5:    adc_0_i.vin = {an3, an2, an1, an0, 32'hFFFFFFFF};
        default: adc_0_i.vin = {64{1'b1}};
    endcase
end

/////////////////////////////  Sound CPU (6502)  /////////////////////////////

wire        snd_rst = cpu_rst | ~bsel[7];
wire [15:0] sa  = t65_0_o.a;
wire        srw = t65_0_o.rw;
wire        s_rom = sa[15:14] != 2'b00;                      // 4000-FFFF
wire        s_ram = !s_rom && !sa[12];                       // 0000-0FFF, mirror 2000
wire        s_via = !s_rom && sa[12] && !sa[11] && has_sp;   // 1000-100F, mirror 27F0 (speech boards)
wire        s_io  = !s_rom && sa[12] && sa[11];              // 1800-1FFF: sa[6:4] = device
wire  [2:0] s_dev = sa[6:4];

logic  [4:0] s_cnt;                              // clocks since the last enable
logic        s_have, s_req, s_ack;
logic  [7:0] s_di, s_q;
logic        s_en;
logic  [7:0] outl;                               // LS259 15H / 14F: Q0 YM2151 reset, Q4 / Q5 LEDs, Q6 / Q7 counters
logic        pk_wpend;
logic  [3:0] pk_wa;
logic  [7:0] pk_wd;
logic        ym_wr;
logic        ev_s_snd_rd, ev_s_main_wr;
logic  [7:0] ev_s_main_d;

// 1820: coins (active low), 68K command pending, response pending, self-test (bit 7 flips while F60000 bit 6 is low)
wire [7:0] s_sw   = {in_ports[15] ^ ~in_ports[6], in_ports[14:13], main_pend, snd_pend, in_ports[10:8]};
wire [7:0] s_io_d = s_dev == 3'd0 ? ym2151_0_o.dout : s_dev == 3'd1 ? snd_latch : s_dev == 3'd2 ? s_sw
                  : s_dev == 3'd7 ? pokey_0_o.dout : 8'h00;

always_ff @(posedge clk) begin
    s_en         <= 1'b0;
    ym_wr        <= 1'b0;
    ev_s_snd_rd  <= 1'b0;
    ev_s_main_wr <= 1'b0;
    if (ce_179) pk_wpend <= 1'b0;                // a pending POKEY write is taken on this POKEY clock
    if (s_cnt != 5'd31) s_cnt <= s_cnt + 5'd1;
    if (snd_rst) begin
        s_req    <= 1'b0;
        s_have   <= 1'b1;
        outl     <= 8'd0;
        pk_wpend <= 1'b0;
        if (s_cnt >= 5'd23 && run) begin s_en <= 1'b1; s_cnt <= 5'd0; end      // keep the core clocked in reset
    end
    else begin
        // cycle start: fetch this cycle's read data
        if (s_cnt == 5'd1) begin
            s_have <= 1'b0;
            if (srw && s_rom) s_req <= 1'b1;
        end
        if (s_cnt == 5'd3 && !(srw && s_rom)) begin
            s_di   <= s_ram ? pr_o[15].a_q : s_via ? via6522_0_o.dout : s_io ? s_io_d : 8'h00;
            s_have <= 1'b1;
        end
        if (s_ack) begin
            s_di   <= s_q;
            s_req  <= 1'b0;
            s_have <= 1'b1;
        end
        // cycle end: writes and read side effects, then the next enable
        if (s_cnt >= 5'd23 && s_have && !s_req && run) begin
            s_en  <= 1'b1;
            s_cnt <= 5'd0;
            if (srw) begin
                if (s_io && s_dev == 3'd1) ev_s_snd_rd <= 1'b1;                     // 1810 command read
            end
            else if (s_io) begin
                if (s_dev == 3'd0) ym_wr <= 1'b1;
                if (s_dev == 3'd1) begin ev_s_main_wr <= 1'b1; ev_s_main_d <= t65_0_o.dout; end
                if (s_dev == 3'd2 && !sa[3]) outl[sa[2:0]] <= t65_0_o.dout[0];
                if (s_dev == 3'd7) begin pk_wpend <= 1'b1; pk_wa <= sa[3:0]; pk_wd <= t65_0_o.dout; end
            end
        end
    end
end

// the 6502 write strobe for its RAM: on the enable that ends the cycle
wire s_ram_we = s_en && !snd_rst && !srw && s_ram;

always_comb begin
    t65_0_i        = '0;
    t65_0_i.res_n  = ~snd_rst;
    t65_0_i.enable = s_en;
    t65_0_i.rdy    = 1'b1;
    t65_0_i.irq_n  = ym2151_0_o.irq_n;            // YM2151 timer interrupt
    t65_0_i.nmi_n  = ~snd_pend;                 // command latch full
    t65_0_i.di     = s_di;
end

/////////////////////////////  ROM cache arbiter  /////////////////////////////

// 68010 first, then the 6502, then the word cache prefetch; a grant runs one cache read, then a clock with rc_req low
logic [2:0] arb;                                 // 0 idle, 1 main, 2 sound, 4 prefetch, 3 gap
logic       p_req, p_ack;
logic [2:0] p_bank;
logic [21:0] p_a;
always_ff @(posedge clk) begin
    m_ack <= 1'b0;
    s_ack <= 1'b0;
    p_ack <= 1'b0;
    if (reset) begin
        arb    <= 3'd0;
        rc_req <= 1'b0;
    end
    else case (arb)
        3'd0:
            if (m_req) begin
                rc_req <= 1'b1; rc_bank <= m_bank; rc_a <= m_a; arb <= 3'd1;
            end
            else if (s_req) begin
                rc_req <= 1'b1; rc_bank <= 3'd2; rc_a <= snd_base + {6'd0, sa}; arb <= 3'd2;
            end
            else if (p_req) begin
                rc_req <= 1'b1; rc_bank <= p_bank; rc_a <= p_a; arb <= 3'd4;
            end
        3'd1, 3'd2, 3'd4:
            if (rc_ack) begin
                rc_req <= 1'b0;
                arb_d  <= rc_d;
                s_q    <= rc_d;
                if (arb == 3'd1) m_ack <= 1'b1; else if (arb == 3'd2) s_ack <= 1'b1; else p_ack <= 1'b1;
                arb    <= 3'd3;
            end
        default: arb <= 3'd0;
    endcase
end

// Word cache prefetch: after a miss fill at word W, the rest of W's 8-word group (the ROM cache lines W's two bytes
// just came from) and the next group are filled through port B of blocks 1 / 2 / 16 while the 68010 runs (lowest
// priority on the ROM cache).
// A word already valid is skipped; a CPU fill of the same tag line meanwhile makes the prefetch re-read the tag.
//
// *** TODO / KNOWN BUG: THE PREFETCHER IS SWITCHED OFF (PREFETCH = 0) AND NEEDS FIXING. ***
// With PREFETCH = 1 every System 1 game crashes on real hardware, differently on each run; the simulation does not
// reproduce it and the cause has NOT been found. Off, the logic below never starts (Quartus removes it) and every
// System 1 game, Road Blasters included, plays correctly, just without the prefetch speed-up. Do not set PREFETCH = 1
// until the crash is understood and fixed.
localparam bit PREFETCH = 1'b0;
localparam [2:0] P_IDLE = 3'd0, P_RD = 3'd1, P_CK = 3'd2, P_HI = 3'd3, P_GAP = 3'd4, P_LO = 3'd5, P_WR = 3'd6,
                 P_NX = 3'd7;
logic  [2:0] pfst = P_IDLE;
logic [18:0] pf_go_w;
logic  [3:0] pf_n;
logic  [7:0] pf_hi, pf_lo;
logic        pf_conf, pf_go;
wire   [7:0] pf_tq   = pr_o[16].b_q;
wire   [3:0] pf_wb   = 4'd1 << pf_w[1:0];
wire         pc_soon = (bst == B_ROMLO && m_ack) || pc_we;              // a CPU fill now or next clock
always_ff @(posedge clk) begin
    pf_conf <= (pfst == P_RD ? 1'b0 : pf_conf) | (pc_we && pf_line);
    if (cpu_rst) begin
        pfst  <= P_IDLE;
        p_req <= 1'b0;
        pf_go <= 1'b0;
    end
    else begin
        if (PREFETCH && bst == B_ROMLO && m_ack) begin pf_go <= 1'b1; pf_go_w <= pw; end   // off: see KNOWN BUG above
        case (pfst)
            P_IDLE:
                if (pf_go) begin
                    pf_go <= 1'b0;
                    pf_w  <= pf_go_w + 19'd1;
                    pf_n  <= 4'd14 - {1'b0, pf_go_w[2:0]};               // words after the next one, to the next group's end
                    pfst  <= P_RD;
                end
            P_RD: pfst <= P_CK;                                           // tag at pf_w on port B next clock
            P_CK:
                if (pf_go) pfst <= P_IDLE;                                // a newer miss: restart there
                else if (pf_tq[3:0] == pf_w[18:15] && |(pf_tq[7:4] & pf_wb)) begin pf_wr <= 1'b0; pfst <= P_NX; end
                else begin
                    pf_t   <= pf_tq[3:0] == pf_w[18:15] ? (pf_tq | {pf_wb, 4'b0000}) : {pf_wb, pf_w[18:15]};
                    p_bank <= 3'd0;
                    p_a    <= hi_base + {3'd0, pf_w};
                    p_req  <= 1'b1;
                    pfst   <= P_HI;
                end
            P_HI:
                if (p_ack) begin
                    pf_hi <= arb_d;
                    p_req <= 1'b0;
                    pfst  <= P_GAP;
                end
            P_GAP: begin
                p_bank <= 3'd1;
                p_a    <= lo_base + {3'd0, pf_w};
                p_req  <= 1'b1;
                pfst   <= P_LO;
            end
            P_LO:
                if (p_ack) begin
                    p_req <= 1'b0;
                    pf_lo <= arb_d;
                    pfst  <= P_WR;
                end
            P_WR:                                                         // the tag changed / a CPU fill: check again
                if (pf_conf || (pc_soon && pf_line)) pfst <= P_RD;
                else begin pf_wr <= 1'b1; pfst <= P_NX; end               // P_NX writes word + tag (pf_we)
            P_NX:
                if (pf_n == 4'd0) pfst <= P_IDLE;
                else begin pf_w <= pf_w + 19'd1; pf_n <= pf_n - 4'd1; pfst <= P_RD; end
            default: pfst <= P_IDLE;
        endcase
    end
end
assign pfst_q = pfst;
always_ff @(posedge clk) pc_conf <= (bst == B_PC ? 1'b0 : pc_conf) | (pf_we && pf_line);

/////////////////////////////  Latches and interrupts  /////////////////////////////

always_ff @(posedge clk) begin
    if (cpu_rst) begin
        snd_pend  <= 1'b0;
        main_pend <= 1'b0;
        irq4      <= 1'b0;
        ee_unl    <= 1'b0;
        ajs_en    <= 1'b0;
    end
    else begin
        if (ph == 3'd0 && hc == 9'd0 && vc == 9'd240) irq4 <= 1'b1;
        if (ev_vbl_ack) irq4 <= 1'b0;
        if (ev_ee_unlock) ee_unl <= 1'b1;
        if (ev_ee_wr) ee_unl <= 1'b0;                                           // 2804: locks after a write
        if (ev_adc) ajs_en <= !adc_a4;
        if (ev_snd_wr) begin snd_latch <= ev_snd_d; snd_pend <= 1'b1; end
        if (ev_s_snd_rd) snd_pend <= 1'b0;
        if (ev_s_main_wr) begin main_latch <= ev_s_main_d; main_pend <= 1'b1; end
        if (ev_main_rd || snd_rst) main_pend <= 1'b0;                          // read, or sound reset acknowledge
    end
end

// MO timer interrupts (IRQ3, Road Runner / Road Blasters / Relief Pitcher: atarisy1r_state update_timers). Timers =
// entries of the selected MO bank's list (from link 0, each once) whose word 1 is 0xFFFF; a timer's line is
// (255 - word0 Y - 8 x height) & 0x1FF. The next timer line is recomputed on a 860001 write, on a write that changes a
// timer in the selected bank (word 0 of an entry whose word 1 is 0xFFFF, or word 1 to / from 0xFFFF) and when IRQ3
// fires, with the reference choice rule relative to the current line (list order matters). IRQ3 is held for one line. The
// walk reads a shadow copy of the MO RAM (blocks 17 / 18, written with blocks 5 / 6).
logic [511:0] tm_ff;                             // word 1 == 0xFFFF per {bank, entry}
logic         tm_trig, tm_busy, tm_vld, ev_tmr;
logic   [8:0] tm_s, tm_best, tm_next;
logic   [5:0] tm_link;
logic  [63:0] tm_vis;
logic         tm_found, tm_ff_q;
logic   [2:0] tm_st;
logic  [10:0] tm_ra;
logic  [15:0] tm_w0;
logic   [2:0] tm_bank;
wire   [15:0] tm_q    = {pr_o[17].b_q, pr_o[18].b_q};
wire   [15:0] mo_old  = {pr_o[5].a_q, pr_o[6].a_q};                 // CPU port: the old word in the write's m_we clock
wire   [15:0] mo_new  = {m68k_0_o.uds_n ? mo_old[15:8] : md[15:8], m68k_0_o.lds_n ? mo_old[7:0] : md[7:0]};
wire          mo_wr   = m_we && m_reg == R_MO;
wire    [8:0] tm_ent  = {ma[11:9], ma[6:1]};
wire    [4:0] tm_vs   = {1'b0, tm_w0[3:0]} + 5'd1;
wire    [8:0] tm_ypos = 9'd255 - tm_w0[13:5] - {1'b0, tm_vs, 3'b000};

always_ff @(posedge clk) begin
    ev_tmr <= 1'b0;
    if (mo_wr) begin
        if (ma[8:7] == 2'd1) tm_ff[tm_ent] <= mo_new == 16'hFFFF;
        if (ma[11:9] == mo_bank && mo_old != mo_new &&
            ((ma[8:7] == 2'd0 && tm_ff[tm_ent]) || (ma[8:7] == 2'd1 && (mo_old == 16'hFFFF || mo_new == 16'hFFFF))))
            ev_tmr <= 1'b1;
    end
    if (cpu_rst) tm_ff <= '0;
end

localparam [2:0] T_IDLE = 3'd0, T_W1 = 3'd1, T_W0 = 3'd2, T_W3 = 3'd3, T_GO = 3'd4, T_END = 3'd5;
wire [8:0] tm_ln = vc == 9'd261 ? 9'd0 : vc + 9'd1;                 // the line starting at line_start
wire tm_fire = line_start && tm_vld && tm_ln == tm_next;
always_ff @(posedge clk) begin
    if (cpu_rst || !has_tmr) begin
        tm_st   <= T_IDLE;
        tm_trig <= 1'b0;
        tm_vld  <= 1'b0;
        irq3    <= 1'b0;
    end
    else begin
        if (line_start) irq3 <= 1'b0;                                   // int3off: one scan period later
        if (tm_fire) begin
            irq3   <= 1'b1;
            tm_vld <= 1'b0;
        end
        if (ev_bank || ev_tmr || tm_fire) begin                          // update_timers(current line)
            tm_trig <= 1'b1;
            tm_s    <= tm_fire ? tm_ln : vc;
        end
        case (tm_st)
            T_IDLE:
                if (tm_trig) begin
                    tm_trig  <= 1'b0;
                    tm_bank  <= mo_bank;
                    tm_link  <= 6'd0;
                    tm_vis   <= '0;
                    tm_found <= 1'b0;
                    tm_best  <= tm_s;
                    tm_ra    <= {mo_bank, 2'd1, 6'd0};
                    tm_st    <= T_W1;
                end
            T_W1: begin tm_ra <= {tm_bank, 2'd0, tm_link}; tm_st <= T_W0; end          // q: word 1 next clock
            T_W0: begin tm_ff_q <= tm_q == 16'hFFFF; tm_ra <= {tm_bank, 2'd3, tm_link}; tm_st <= T_W3; end
            T_W3: begin tm_w0 <= tm_q; tm_st <= T_GO; end
            T_GO: begin                                                  // q: word 3 (link)
                if (tm_ff_q) begin
                    tm_found <= 1'b1;
                    if (tm_best <= tm_s) begin
                        if ((tm_ypos <= tm_s && tm_ypos < tm_best) || tm_ypos > tm_s) tm_best <= tm_ypos;
                    end
                    else if (tm_ypos < tm_best) tm_best <= tm_ypos;
                end
                tm_vis[tm_link] <= 1'b1;
                if (tm_vis[tm_q[5:0]] || tm_q[5:0] == tm_link) tm_st <= T_END;
                else begin
                    tm_link <= tm_q[5:0];
                    tm_ra   <= {tm_bank, 2'd1, tm_q[5:0]};
                    tm_st   <= T_W1;
                end
            end
            T_END: begin
                // rescheduled only when the line changes; the timer fires at the line's next start
                if (!tm_found) tm_vld <= 1'b0;
                else if (!tm_vld || tm_best != tm_next) begin tm_vld <= 1'b1; tm_next <= tm_best; end
                tm_st <= T_IDLE;
            end
            default: tm_st <= T_IDLE;
        endcase
    end
end

/////////////////////////////  Sound chips, speech board and mixer  /////////////////////////////

// speech board: 6522 VIA at 1000 (ce = the 6502 cycle), port A = TMS5220C data, port B = {LED, frequency select,
// INT, READY, RS, WS}; RES from the sound reset
always_comb begin
    via6522_0_i       = '0;
    via6522_0_i.rst   = cpu_rst;
    via6522_0_i.ce    = s_en && has_sp;
    via6522_0_i.res   = snd_rst;
    via6522_0_i.cs    = s_via && !snd_rst;
    via6522_0_i.rw    = srw;
    via6522_0_i.rs    = sa[3:0];
    via6522_0_i.din   = t65_0_o.dout;
    via6522_0_i.pa_i  = tms5220rsws_0_o.d_out | via6522_0_o.pa_oe;
    via6522_0_i.pb_i  = {4'd0, tms5220rsws_0_o.int_n, tms5220rsws_0_o.ready_n, 2'd0};
    via6522_0_i.ca1   = 1'b1;
    via6522_0_i.ca2_i = 1'b1;
    via6522_0_i.cb1_i = 1'b1;
    via6522_0_i.cb2_i = 1'b1;
end

always_comb begin
    ym2151_0_i        = '0;
    ym2151_0_i.rst    = reset;
    ym2151_0_i.ce     = ce_358;
    ym2151_0_i.cs_n   = ~ym_wr;
    ym2151_0_i.we_n   = ~ym_wr;
    ym2151_0_i.rd_n   = 1'b1;
    ym2151_0_i.a0     = sa[0];
    ym2151_0_i.din    = t65_0_o.dout;
    ym2151_0_i.ic_n   = outl[0];         // /IC (YM2151 reset, low = reset): writes ignored while low

    pokey_0_i         = '0;
    pokey_0_i.reset_n = ~snd_rst;
    pokey_0_i.ce      = ce_179;
    pokey_0_i.wr_en   = pk_wpend;
    pokey_0_i.addr    = pk_wpend ? pk_wa : sa[3:0];
    pokey_0_i.din     = pk_wd;

    tms5220rsws_0_i       = '0;
    tms5220rsws_0_i.reset = snd_rst || !has_sp;
    tms5220rsws_0_i.pause = pause;
    tms5220rsws_0_i.ws_n  = via6522_0_o.pb_o[0];             // PB0: write strobe, active low
    tms5220rsws_0_i.rs_n  = via6522_0_o.pb_o[1];             // PB1: read strobe, active low
    tms5220rsws_0_i.d_in  = via6522_0_o.pa_o;
end

// speaker (stereo): YM2151 left / right x 0.48, POKEY x 0.24 and TMS5220C x 0.6 on both; coefficients / 4096:
// 0.48 = 1966; POKEY sum 0-60 = full scale: 0.24 x 32768 / 60 = 131 per step; 0.6 = 2458.
// Constant coefficients: every product is a few shifted adds (no multiplier).
wire [5:0]  pk_sum = {2'd0, pokey_0_o.ch0} + {2'd0, pokey_0_o.ch1} + {2'd0, pokey_0_o.ch2} + {2'd0, pokey_0_o.ch3};
logic signed [31:0] ym_l, ym_r, pk_m, tm_m;
always_ff @(posedge clk) begin
    ym_l <= k1966(ym2151_0_o.left);
    ym_r <= k1966(ym2151_0_o.right);
    pk_m <= k131(pk_sum);
    tm_m <= has_sp ? k2458(tms5220rsws_0_o.audio) : 32'sd0;
    audio_l <= sat16(tz12(ym_l + tm_m + (pk_m <<< 12)));
    audio_r <= sat16(tz12(ym_r + tm_m + (pk_m <<< 12)));
end

// / 4096 rounded toward zero (a float mix converted to 16 bits truncates: an idle TMS5220C at -1 gives 0, not -1)
function automatic signed [31:0] tz12(input signed [31:0] v);
    tz12 = v < 0 ? -((-v) >>> 12) : v >>> 12;
endfunction

function automatic [15:0] sat16(input signed [31:0] v);
    sat16 = v > 32'sd32767 ? 16'h7FFF : v < -32'sd32768 ? 16'h8000 : v[15:0];
endfunction

// x * 1966 = x * (2048 - 64 - 16 - 2)
function automatic signed [31:0] k1966(input signed [15:0] v);
    logic signed [26:0] x, p;
    x = $signed({{11{v[15]}}, v});
    p = (x <<< 11) - (x <<< 6) - (x <<< 4) - (x <<< 1);
    k1966 = $signed({{5{p[26]}}, p});
endfunction

// x * 2458 = x * (2048 + 3 x 128 + 3 x 8 + 2)
function automatic signed [31:0] k2458(input signed [15:0] v);
    logic signed [27:0] x, x3, p;
    x  = $signed({{12{v[15]}}, v});
    x3 = x + (x <<< 1);
    p  = (x <<< 11) + (x3 <<< 7) + (x3 <<< 3) + (x <<< 1);
    k2458 = $signed({{4{p[27]}}, p});
endfunction

// POKEY sum x 131 = x * (128 + 2 + 1)
function automatic signed [31:0] k131(input [5:0] p);
    logic [14:0] x, q;
    x = {9'd0, p};
    q = (x << 7) + (x << 1) + x;
    k131 = $signed({17'd0, q});
endfunction

/////////////////////////////  Video engine glue  /////////////////////////////

// The shared video engine (dispatcher, rtl/dispatcher/atari_video.sv) renders the playfield, motion objects and alpha
// into the line buffers (render-ahead ring, slot = display line & 7):
//   block 13 {0, slot, x}: playfield, palette index - 0x200 (opaque, all 336 pixels)
//   block 13 {1, slot, x}: motion objects {priority, palette index - 0x100 (7 bits)}, 0 = none (cleared by the display)
//   block 14 {slot, x}: alpha {0, present, 0, colour3, pen2}
// Per line: the 43 playfield tiles (64 x 64 map scanned by rows; tile word = hflip 15, lookup 14:8, code 7:0; the
// lookup entry {bank / tile bank 860001 bit 2, word 14:8} comes from the graphics PROMs: bank, tile offset, bpp 4 / 5 /
// 6, colour), then the selected MO bank's list from link 0 (up to 56 entries, stops on a repeated link; list order,
// last wins). A 5 / 6 bpp tile takes a second tile cache request for planes 4 / 5. Graphics bytes inverted
// (ROMREGION_INVERT); plane p = pen bit p. Playfield vertical scroll: the row counter loads yscroll at line 0, and on a
// write during visible line s the new value applies from line s + 1. This glue gives the engine the lookup decode,
// the tile addresses and the MO entry decode (split entry, word n of entry L at bank * 256 + n * 64 + L: w0 hflip 15 /
// y 13:5 / height - 1 3:0, w1 code (lookup 15:8, code 7:0; 0xFFFF = timer, not drawn), w2 priority 15 / x 13:5,
// w3 link 5:0).

wire [21:0] tiles_base = {game_cfg[177:168], 12'h000};             // tiles page (game_cfg bytes 21-22)
wire [14:0] chars_w    = {game_cfg[90:88], 12'h000};               // chars page (bytes 11-12, gfx window)

// playfield row base: row(y) = ys_base + y - ys_y0; from VBLANK on, the next frame's lines use yscroll + y
logic [8:0] ys_base, ys_y0;
always_ff @(posedge clk) begin
    if (line_start && vc == 9'd239) begin ys_base <= yscroll[8:0]; ys_y0 <= 9'd0; end
    if (ev_ys) begin
        if (!vblank) begin ys_base <= yscroll[8:0]; ys_y0 <= vc + 9'd1; end
        else         begin ys_base <= yscroll[8:0]; ys_y0 <= 9'd0;      end
    end
end

wire [15:0] mw0   = ve_o.w0, mw1 = ve_o.w1, mw2 = ve_o.w2, mw3 = ve_o.w3;
wire  [4:0] m_h1  = {1'b0, mw0[3:0]} + 5'd1;                         // height in tiles
wire  [8:0] m_row = {1'b0, ve_o.gy} + mw0[13:5] + 9'd256 + {1'b0, m_h1, 3'b000};

// lookup entry decode (PROM1 = engine lp1, PROM2 = gw_q1 in state L2)
wire  [7:0] lp1    = ve_o.lp1;
wire  [2:0] l_bpp  = g_bpp(gw_q1);
wire  [2:0] l_bk   = g_bank(lp1, gw_q1);
wire        l_ok   = l_bk != 3'd0 && l_bk <= nbanks;
wire  [3:0] l_pfc  = ~gw_q1[3:0] >> (l_bpp - 3'd4);
wire  [3:0] l_moc  = {1'b0, ~gw_q1[2:0]} >> (l_bpp - 3'd4);

// tile plane address: slot ((bank - 1) * 6 + plane) * 0x8200 + code * 8
wire  [5:0] t_bm1  = {3'd0, ve_o.t_bank} - 6'd1;
wire  [5:0] t_slot = {t_bm1[3:0], 2'b00} + {t_bm1[4:0], 1'b0};               // (bank - 1) x 6 = x 4 + x 2
wire [21:0] t_addr = tiles_base + {1'b0, t_slot, 15'd0} + {7'd0, t_slot, 9'd0} + {7'd0, ve_o.t_code[11:0], 3'b000};
wire  [3:0] t_col  = ve_o.t_col;
wire  [9:0] a_code = al16 ? ve_o.aw[9:0] : {1'b0, ve_o.aw[8:0]};    // modulo the char count (512 / 1024)

always_comb begin
    ve_i            = '0;
    ve_i.en         = ee_done;
    ve_i.vc         = dvc;                                   // display line (picture 7 lines behind the game)
    ve_i.line_start = line_start;
    ve_i.k_lcap     = 2'b11;                                 // x / y scroll captured per game line
    ve_i.lcap_k     = 3'd7;
    ve_i.k_alpha    = 1'b1;
    ve_i.k_look     = 1'b1;
    ve_i.k_max56    = 1'b1;
    ve_i.xscr       = xscroll[8:0];
    ve_i.yb         = ys_base - ys_y0;
    ve_i.pf_attr    = ve_o.t_bpp == 3'd4 ? {t_col, 4'd0} : ve_o.t_bpp == 3'd5 ? {t_col[2:0], 5'd0} : {t_col[1:0], 6'd0};
    ve_i.t_tk_a     = t_addr;
    ve_i.t_tk_a2    = t_addr + 22'h20800;
    ve_i.t_tk_s     = 20'h08200;
    ve_i.m_vis      = m_row < {1'b0, m_h1, 3'b000} && mw1 != 16'hFFFF;
    ve_i.m_x9       = mw2[13:5];
    ve_i.m_hf       = mw0[15];
    ve_i.m_attr     = {mw2[15], t_col[2:0], 4'd0};
    ve_i.m_link     = {4'd0, mw3[5:0]};
    if (!ve_o.is_mo) begin                                           // playfield: an absent bank uses the fallback
        ve_i.lk_go   = 1'b1;
        ve_i.lk_bank = l_ok ? l_bk : fb_bank;
        ve_i.lk_bpp  = l_ok ? l_bpp : fb_bpp;
        ve_i.lk_code = {3'd0, l_ok ? lp1[3:0] : 4'd0, ve_o.pfw[7:0]};
        ve_i.lk_col  = l_ok ? l_pfc : 4'd0;
    end
    else begin                                                       // MO lookup without a bank: not drawn
        ve_i.lk_go   = l_ok;
        ve_i.lk_bank = l_bk;
        ve_i.lk_bpp  = l_bpp;
        ve_i.lk_code = {3'd0, {lp1[3:0], mw1[7:0]} + {7'd0, m_row[7:3]}};
        ve_i.lk_col  = l_moc;
        ve_i.lk_row  = m_row[2:0];
    end
    ve_i.a_opq      = ve_o.aw[13];
    ve_i.a_col      = {1'b0, ve_o.aw[12:10]};
end
assign tk_dsc_en   = 1'b0;
assign tk_dsc_base = 22'd0;

// gfx window: port A = reset-time PROM scan, else the lookup (PROM1 in L0, PROM2 in L1; PF entry {tile bank,
// word 14:8}, MO entry 256 + w1 15:8); port B = alpha char row bytes (code * 16 + 2 y (+ 1))
wire [8:0] l_ent = ve_o.is_mo ? {1'b1, mw1[15:8]} : {1'b0, tbank, ve_o.pfw[14:8]};
always_comb gw_a1 = !ee_done ? sc_a : prom_w + {5'd0, ve_o.lk_l1, l_ent};
always_comb gw_a0 = chars_w + {1'b0, a_code, ve_o.agy[2:0], ve_o.a_lo};

/////////////////////////////  Display  /////////////////////////////

// per pixel (ph): 0 playfield + alpha addresses, 1 MO address, 2 playfield / alpha data, 3 MO data -> merge ->
// palette address (MO entry cleared), 5 RGB out. Merge (atarisy1_v.cpp screen_update): an MO pixel with the priority
// bit and pen != 1 -> translucency palette 0x300 + (playfield pen 3:0 << 4) + MO pen 3:0; without the priority bit
// the MO replaces the playfield unless the playfield index bits 7:3 are 0 and its priority pen (bits 2:0) is set in
// 840000; alpha drawn on top.
logic [8:0] lb_rx;
logic       lb_mo;
logic [7:0] pf8, al8;
logic [9:0] pal_a;
logic       mo_clr;

wire [7:0] mo8   = pr_o[13].b_q;
wire       mo_lo = pf8[7:3] != 5'd0 || !prio_pens[pf8[2:0]];
wire [9:0] idx   = al8[6] ? {5'b00000, al8[4:0]}
                 : mo8 == 8'd0 ? {2'b10, pf8}
                 : mo8[7] ? (mo8[3:0] != 4'd1 ? {2'b11, pf8[3:0], mo8[3:0]} : {2'b10, pf8})
                 : mo_lo ? {2'b01, 1'b0, mo8[6:0]} : {2'b10, pf8};

always_ff @(posedge clk) begin
    ce_pix <= ph == 3'd5;
    mo_clr <= 1'b0;
    case (ph)
        3'd0: begin lb_rx <= crt_flip ? 9'd335 - hc : hc; lb_mo <= 1'b0; end
        3'd1: lb_mo <= 1'b1;
        3'd2: begin pf8 <= pr_o[13].b_q; al8 <= pr_o[14].b_q; end
        3'd3: begin pal_a <= idx; mo_clr <= !dvblank && hc < 9'd336; end   // visible only: vblank lines alias slots
                                                                             // being rendered ahead
        3'd5: begin
            video_hblank <= hc >= 9'd336;
            video_vblank <= dvblank;
            video_hs     <= hc >= hs_at && hc < hs_at + 9'd32;
            video_vs     <= dvc >= vs_at && dvc < vs_at + 9'd3;
            if (hc >= 9'd336 || dvblank) {video_r, video_g, video_b} <= 24'd0;
            else begin
                video_r <= irgb(pr_o[9].b_q[7:4], pr_o[9].b_q[3:0]);
                video_g <= irgb(pr_o[9].b_q[7:4], pr_o[10].b_q[7:4]);
                video_b <= irgb(pr_o[9].b_q[7:4], pr_o[10].b_q[3:0]);
            end
        end
        default: ;
    endcase
end

// IRGB 4444: (intensity x 17) x (component x 17) >> 8  (each 4-bit value expanded to 8 bits by repetition)
// = n + (33 n >> 8) with n = intensity x component (17 x 17 = 289 = 256 + 33), as shifted adds
function automatic [7:0] irgb(input [3:0] i, input [3:0] c);
    logic  [7:0] n;
    logic [12:0] t;
    n = (c[0] ? {4'd0, i} : 8'd0) + (c[1] ? {3'd0, i, 1'b0} : 8'd0) + (c[2] ? {2'd0, i, 2'b00} : 8'd0)
      + (c[3] ? {1'b0, i, 3'b000} : 8'd0);
    t = {n, 5'd0} + {5'd0, n};
    irgb = n + {3'd0, t[12:8]};
endfunction

/////////////////////////////  RAM pool  /////////////////////////////

wire cpu_we_hi = m_we && !m68k_0_o.uds_n;
wire cpu_we_lo = m_we && !m68k_0_o.lds_n;

// Palette, two copies in blocks 9 / 10 (2048 entries, the game uses 1024): the CPU reads and writes the game copy
// (entries 1024-2047), the display reads the display copy (0-1023). The picture runs 7 lines behind the game beam, so a
// write must reach the screen 7 lines later too: writes during the game's VBLANK (the palette cycling, game lines
// 242-258) go to the game copy only, and the whole game copy is moved to the display copy during game line 0 (display
// line 255, still blank). Writes during the game's visible lines (rare: 4 frames in 1000 of attract) also go straight to
// the display copy through port B, outside the display's palette read (ph 4); they show up to 7 lines early. The copy
// runs every frame, so a direct write lost to a busy port B is restored by the next copy.
logic       pc_run = 1'b0;                         // copying game copy -> display copy
logic       pc_ph  = 1'b0;                         // 0 = read the game entry, 1 = write it to the display copy
logic [9:0] pc_e   = 10'd0;
logic       pw_pend = 1'b0;                        // visible-line CPU write waiting for port B
logic [9:0] pw_a;
logic [7:0] pw_hi, pw_lo;
logic       pw_whi, pw_wlo;
wire        pal_cpu_we = (cpu_we_hi || cpu_we_lo) && m_reg == R_PAL;
wire        pw_slot    = !pc_run && pw_pend && (ph == 3'd0 || ph == 3'd1);
always_ff @(posedge clk) begin
    if (line_start && vc == 9'd261) begin pc_run <= 1'b1; pc_ph <= 1'b0; pc_e <= 10'd0; end    // game line 0 starts
    else if (pc_run) begin
        pc_ph <= ~pc_ph;
        if (pc_ph) begin
            pc_e <= pc_e + 10'd1;
            if (pc_e == 10'd1023) pc_run <= 1'b0;
        end
    end
    if (pal_cpu_we && !vblank) begin
        pw_pend <= 1'b1;
        pw_a    <= ma[10:1];
        pw_hi   <= md[15:8];
        pw_lo   <= md[7:0];
        pw_whi  <= cpu_we_hi;
        pw_wlo  <= cpu_we_lo;
    end
    else if (pw_slot) pw_pend <= 1'b0;
end

always_comb begin
    pr_i = '0;
    // 0: EEPROM 2804 512 B (low byte lane); 0xFF fill after reset
    pr_i[0].a_addr = {7'd0, ee_fill ? ee_i[8:0] : ma[9:1]};
    pr_i[0].a_d    = ee_fill ? 8'hFF : md[7:0];
    pr_i[0].a_we   = ee_fill ? 1'b1 : (m_we && m_reg == R_EE);
    // 1 / 2: program word cache data (hi / lo) at pw[14:0]; 16: its line tags at pw[14:2] (cleared after reset)
    pr_i[1].a_addr  = {1'b0, pw[14:0]};  pr_i[1].a_d  = pc_d[15:8];  pr_i[1].a_we  = pc_we;
    pr_i[2].a_addr  = {1'b0, pw[14:0]};  pr_i[2].a_d  = pc_d[7:0];   pr_i[2].a_we  = pc_we;
    pr_i[16].a_addr = {3'd0, ee_done ? pw[14:2] : ee_i};
    pr_i[16].a_d    = ee_done ? pc_t : 8'h00;
    pr_i[16].a_we   = ee_done ? pc_we : 1'b1;
    // prefetch: port B reads the tag at pf_w (P_RD), writes the word + tag in P_NX
    pr_i[1].b_addr  = {1'b0, pf_w[14:0]};  pr_i[1].b_d  = pf_hi;  pr_i[1].b_we  = pf_we;
    pr_i[2].b_addr  = {1'b0, pf_w[14:0]};  pr_i[2].b_d  = pf_lo;  pr_i[2].b_we  = pf_we;
    pr_i[16].b_addr = {3'd0, pf_w[14:2]};  pr_i[16].b_d = pf_t;   pr_i[16].b_we = pf_we;
    // 3 / 4: playfield 64 x 64; B = renderer
    pr_i[3].a_addr = {4'd0, ma[12:1]};   pr_i[3].a_d = md[15:8];   pr_i[3].a_we = cpu_we_hi && m_reg == R_PF;
    pr_i[4].a_addr = {4'd0, ma[12:1]};   pr_i[4].a_d = md[7:0];    pr_i[4].a_we = cpu_we_lo && m_reg == R_PF;
    pr_i[3].b_addr = {4'd0, ve_o.pf_row, ve_o.pf_col};                 // engine: map scanned by rows
    pr_i[4].b_addr = {4'd0, ve_o.pf_row, ve_o.pf_col};
    // 5 / 6: motion objects (8 banks x 4 words x 64 entries)
    pr_i[5].a_addr = {5'd0, ma[11:1]};   pr_i[5].a_d = md[15:8];   pr_i[5].a_we = cpu_we_hi && m_reg == R_MO;
    pr_i[6].a_addr = {5'd0, ma[11:1]};   pr_i[6].a_d = md[7:0];    pr_i[6].a_we = cpu_we_lo && m_reg == R_MO;
    pr_i[5].b_addr = {5'd0, mo_bank, ve_o.mo_w, ve_o.mo_l[5:0]};       // engine: split entry {bank, word, link}
    pr_i[6].b_addr = {5'd0, mo_bank, ve_o.mo_w, ve_o.mo_l[5:0]};
    // 7 / 8: alpha 64 x 32; B = alpha renderer
    pr_i[7].a_addr = {5'd0, ma[11:1]};   pr_i[7].a_d = md[15:8];   pr_i[7].a_we = cpu_we_hi && m_reg == R_AL;
    pr_i[8].a_addr = {5'd0, ma[11:1]};   pr_i[8].a_d = md[7:0];    pr_i[8].a_we = cpu_we_lo && m_reg == R_AL;
    pr_i[7].b_addr = {5'd0, ve_al_rb};
    pr_i[8].b_addr = {5'd0, ve_al_rb};
    // 9 / 10: palette 1024 x IRGB; B = display
    // 9 / 10: palette hi / lo; A = CPU on the game copy (1024+), B = display copy (0-1023): display read, the game-line-0
    // copy (read 1024 + e, then write e), visible-line CPU writes
    pr_i[9].a_addr  = {5'd0, 1'b1, ma[10:1]};  pr_i[9].a_d  = md[15:8];  pr_i[9].a_we  = cpu_we_hi && m_reg == R_PAL;
    pr_i[10].a_addr = {5'd0, 1'b1, ma[10:1]};  pr_i[10].a_d = md[7:0];   pr_i[10].a_we = cpu_we_lo && m_reg == R_PAL;
    pr_i[9].b_addr  = pc_run ? {5'd0, ~pc_ph, pc_e} : pw_slot ? {6'd0, pw_a} : {6'd0, pal_a};
    pr_i[10].b_addr = pc_run ? {5'd0, ~pc_ph, pc_e} : pw_slot ? {6'd0, pw_a} : {6'd0, pal_a};
    pr_i[9].b_d     = pc_run ? pr_o[9].b_q  : pw_hi;
    pr_i[10].b_d    = pc_run ? pr_o[10].b_q : pw_lo;
    pr_i[9].b_we    = pc_run ? pc_ph : pw_slot && pw_whi;
    pr_i[10].b_we   = pc_run ? pc_ph : pw_slot && pw_wlo;
    // 11 / 12: RAM 400000-401FFF
    pr_i[11].a_addr = {4'd0, ma[12:1]};  pr_i[11].a_d = md[15:8];  pr_i[11].a_we = cpu_we_hi && m_reg == R_RAM;
    pr_i[12].a_addr = {4'd0, ma[12:1]};  pr_i[12].a_d = md[7:0];   pr_i[12].a_we = cpu_we_lo && m_reg == R_RAM;
    // 13: line buffers {layer (0 playfield, 1 MO), slot, x}; A = draw stage, B = display (clears MO entries)
    pr_i[13].a_addr = {3'd0, ve_o.lb_a[9], ve_o.slot, ve_o.lb_a[8:0]};  pr_i[13].a_d = ve_o.lb_d;  pr_i[13].a_we = ve_o.lb_we;
    pr_i[13].b_addr = {3'd0, lb_mo, dvc[2:0], lb_rx};         pr_i[13].b_d = 8'd0;  pr_i[13].b_we = mo_clr;
    // 14: alpha line buffers {slot, x}; A = alpha renderer, B = display
    pr_i[14].a_addr = {4'd0, ve_o.slot, ve_o.al_x};  pr_i[14].a_d = ve_o.al_d;  pr_i[14].a_we = ve_o.al_we;
    pr_i[14].b_addr = {4'd0, dvc[2:0], lb_rx};
    // 17 / 18: MO RAM shadow (CPU writes as blocks 5 / 6); B = MO timer walk
    pr_i[17].a_addr = {5'd0, ma[11:1]};  pr_i[17].a_d = md[15:8];  pr_i[17].a_we = cpu_we_hi && m_reg == R_MO;
    pr_i[18].a_addr = {5'd0, ma[11:1]};  pr_i[18].a_d = md[7:0];   pr_i[18].a_we = cpu_we_lo && m_reg == R_MO;
    pr_i[17].b_addr = {5'd0, tm_ra};
    pr_i[18].b_addr = {5'd0, tm_ra};
    // 15: 6502 RAM 4 KB
    pr_i[15].a_addr = {4'd0, sa[11:0]};  pr_i[15].a_d = t65_0_o.dout;  pr_i[15].a_we = s_ram_we;
end

/* verilator lint_off UNUSED */
wire unused = ^{game_cfg, in_ports, analog, m68k_0_o, mw0[14], mw2[14], mw3[15:6], ve_o, t65_0_o.sync, outl, xscroll[15:9],
                yscroll[15:9], prio_pens[15:8], has_tmr, pokey_0_o.pot_count, via6522_0_o, adc_0_o.eoc_ff, pr_o,
                slapstic_2_o, slapstic_4_o, slapstic_5_o, slapstic_6_o, slapstic_7_o, slapstic_8_o, fb_found};
/* verilator lint_on UNUSED */

endmodule
