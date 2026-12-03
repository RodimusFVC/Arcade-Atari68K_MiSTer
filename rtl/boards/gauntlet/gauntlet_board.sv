//============================================================================
//  gauntlet_board.sv - Atari Gauntlet / Gauntlet II / Vindicators Part II board on the Atari68K pools
//  Copyright (C) 2026 Rodimus
//  Based on MAME atari/gauntlet.cpp (Aaron Giles, BSD-3-Clause)
//
//  Boards never instantiate a CPU, sound chip, ROM store or board RAM: this board drives the pool ports
//  (rtl/atari68k_dispatcher.sv, Pool contract in Claude/atari68k_core_2026-11-22.md).
//
//  Clock: clock set 0 = 42.954545 MHz = 3 x 14.318181 MHz. ph = clk / 6: 68010 7.16 MHz (cen_p ph 0, cen_n ph 3),
//  pixel 7.16 MHz; clk / 24 = 1.79 MHz (6502 cycle minimum, POKEY); clk / 12 = 3.58 MHz (YM2151).
//  Raster 456 x 262, visible 336 x 240.
//  Submodel (game_cfg[7:0]) = slapstic slot: 0 137412-104 (gauntlet), 1 -106 (gauntlet2), 2 -107 (gaunt2p),
//  3 -118 (vindctr2).
//  Pools used:
//    m68k_0           68010 main, autovectored interrupts (VPA on IACK): IRQ4 VBLANK, IRQ6 sound response
//    t65_0            6502 sound CPU; its enable is held back until the cycle's data is ready (ROM cache misses)
//    ym2151_0, pokey_0, tms5220rsws_0, slapstic_0..3
//    ROM cache        68010 program (banks 0 / 1 = maincpu_hi / _lo), 6502 program (bank 2 = snd); one board
//                     arbiter in front of it (68010 first)
//    gfx window       alpha chars at window 0x0000 (index-0 packed chars first)
//    RAM blocks       0 EEPROM 2804, 1/2 work RAM, 3/4 playfield, 5/6 motion objects, 7/8 alpha + SLIP, 9/10 palette,
//                     11/12 spare video RAM, 13 playfield + MO line buffers, 14 alpha line buffers, 15 6502 RAM
//  Graphics: rendered by the shared video engine (dispatcher): playfield + motion objects from the tile cache
//  (DDR3), alpha from the gfx window; this board supplies its glue (tile addresses, MO entry decode) and the display.
//  TMS5220 squeak (soundctl Q3, 650 / 795 kHz) not modelled: the pool slot runs at 650.826 kHz.
//============================================================================

module gauntlet_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    input  logic [255:0] game_cfg,
    output logic        ce_pix,

    input  logic [47:0] in_ports,          // 803000 / 803002 / 803004 / 803006 / 803008 / COIN (gen_mra _G)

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

    output logic         tk_dsc_en,        // tile cache: Vindicators II ROM 2J address scramble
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
    output chip_pool_pkg::slapstic_i_t     slapstic_0_i,
    input  chip_pool_pkg::slapstic_o_t     slapstic_0_o,
    output chip_pool_pkg::slapstic_i_t     slapstic_1_i,
    input  chip_pool_pkg::slapstic_o_t     slapstic_1_o,
    output chip_pool_pkg::slapstic_i_t     slapstic_2_i,
    input  chip_pool_pkg::slapstic_o_t     slapstic_2_o,
    output chip_pool_pkg::slapstic_i_t     slapstic_3_i,
    input  chip_pool_pkg::slapstic_o_t     slapstic_3_o,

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

wire [1:0] submodel = game_cfg[1:0];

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

/////////////////////////////  EEPROM init  /////////////////////////////

// After reset: EEPROM (block 0) filled with 0xFF (a blank 2804), main CPU held until done; skipped when a saved NVRAM
// was loaded (nv_loaded; the dispatcher saves block 0 as the MRA's index-4 NVRAM)
logic       ee_done = 1'b0;
logic [9:0] ee_i;
always_ff @(posedge clk) begin
    if (reset) begin
        ee_done <= nv_loaded;
        ee_i    <= 10'd0;
    end
    else if (!ee_done) begin
        ee_i <= ee_i + 10'd1;
        if (ee_i == 10'd511) ee_done <= 1'b1;
    end
end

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

/////////////////////////////  Main CPU bus  /////////////////////////////

wire [23:1] ca    = m68k_0_o.a[23:1];
wire        as_n  = m68k_0_o.as_n;
wire        uds_n = m68k_0_o.uds_n;
wire        lds_n = m68k_0_o.lds_n;
wire        rw    = m68k_0_o.rw;
wire [15:0] cd    = m68k_0_o.d[15:0];
wire        iack  = m68k_0_o.fc == 3'b111;

// memory map (gauntlet.cpp main_map, mirrors applied)
wire r_rom   = ca[23:22] == 2'b00 && !ca[20];                // 000000-07FFFF, mirror 280000
wire r_slap  = r_rom && ca[18:15] == 4'b0111;                // 038000-03FFFF slapstic window
wire r_mbus  = ca[23:22] == 2'b10 && !ca[20];                // 800000-803FFF, mirror 2FC000
wire r_ram   = r_mbus && !ca[13];                            // 800000-801FFF work RAM
wire r_ee    = r_mbus && ca[13:12] == 2'b10;                 // 802000-8023FF EEPROM (low byte)
wire r_mio   = r_mbus && ca[13:12] == 2'b11;                 // 803000-8031FF I/O
wire r_vbus  = ca[23:22] == 2'b10 && ca[20];                 // 900000-93FFFF, mirror 2C8000
wire r_vram  = r_vbus && ca[17:16] == 2'b00;
wire r_pf    = r_vram && ca[14:13] == 2'b00;                 // 900000-901FFF playfield
wire r_mo    = r_vram && ca[14:13] == 2'b01;                 // 902000-903FFF motion objects
wire r_spare = r_vram && ca[14:12] == 3'b100;                // 904000-904FFF
wire r_alpha = r_vram && ca[14:12] == 3'b101;                // 905000-905FFF alpha + yscroll + SLIP
wire r_pal   = r_vbus && ca[17:16] == 2'b01;                 // 910000-9107FF palette
wire r_xscr  = r_vbus && ca[17:16] == 2'b11;                 // 930000 xscroll

wire [21:0] hi_base  = {game_cfg[17:8], 12'h000};            // maincpu_hi page (game_cfg bytes 1-2)
wire [21:0] lo_base  = {game_cfg[33:24], 12'h000};           // maincpu_lo page (bytes 3-4)
wire [21:0] snd_base = {game_cfg[81:72], 12'h000};           // snd page (bytes 9-10)

// slapstic: the selected chip banks 038000-039FFF (mirrored over 038000-03FFFF) among the four 8 KB banks at 038000
logic [1:0] sbank;
always_comb
    case (submodel)
        2'd0:    sbank = slapstic_0_o.bank;
        2'd1:    sbank = slapstic_1_o.bank;
        2'd2:    sbank = slapstic_2_o.bank;
        default: sbank = slapstic_3_o.bank;
    endcase
wire [17:0] rom_w = r_slap ? {4'b0111, sbank, ca[12:1]} : ca[18:1];   // word index in the maincpu region

localparam [2:0] B_IDLE = 3'd0, B_ROMHI = 3'd1, B_ROMGAP = 3'd2, B_ROMLO = 3'd3, B_RAM = 3'd4, B_RAM2 = 3'd5,
                 B_DONE = 3'd7;
logic  [2:0] bst = B_IDLE;
logic [15:0] rd;
logic        ram_we;
logic        m_req, m_ack;
logic  [2:0] m_bank;
logic [21:0] m_a;
logic  [7:0] arb_d;

// events into the shared latch / interrupt block below
logic        ev_snd_wr, ev_main_rd, ev_vbl_ack, ev_ee_unlock, ev_ee_wr, ev_slap;
logic  [7:0] ev_snd_d;
logic [23:1] slap_a;
logic        slap_cs;

logic  [7:0] outl;                               // LS259 14A: Q7 = sound CPU run
logic [15:0] xscroll, yscroll;
logic        ee_unl;
logic        snd_pend, main_pend, vbl_irq, s_irq;
logic  [7:0] snd_latch, main_latch;

wire [2:0] port_n = ca[3:1];
wire [7:0] status = {1'b0, ~vblank, snd_pend, main_pend, in_ports[35], 3'b000};    // 803008

always_ff @(posedge clk) begin
    ram_we       <= 1'b0;
    ev_snd_wr    <= 1'b0;
    ev_main_rd   <= 1'b0;
    ev_vbl_ack   <= 1'b0;
    ev_ee_unlock <= 1'b0;
    ev_ee_wr     <= 1'b0;
    ev_slap      <= 1'b0;
    if (cpu_rst) begin
        bst     <= B_IDLE;
        m_req   <= 1'b0;
        outl    <= 8'd0;
        xscroll <= 16'd0;
        yscroll <= 16'd0;
    end
    else case (bst)
        B_IDLE:
            if (!as_n && !iack && (!uds_n || !lds_n)) begin
                slap_a  <= ca;
                slap_cs <= r_slap;
                if (r_rom && rw) begin
                    m_bank <= 3'd0;
                    m_a    <= hi_base + {4'd0, rom_w};
                    m_req  <= 1'b1;
                    bst    <= B_ROMHI;
                end
                else begin
                    ram_we <= ~rw && !r_ee;
                    if (!rw) begin
                        if (r_ee && ee_unl && !lds_n) begin ram_we <= 1'b1; ev_ee_wr <= 1'b1; end
                        if (r_mio && ca[8]) begin
                            if (ca[6:4] == 3'b010 && !lds_n) outl[ca[3:1]] <= cd[0];
                            if (ca[6:4] == 3'b100) ev_vbl_ack <= 1'b1;
                            if (ca[6:4] == 3'b101) ev_ee_unlock <= 1'b1;
                            if (ca[6:4] == 3'b111 && !lds_n) begin ev_snd_wr <= 1'b1; ev_snd_d <= cd[7:0]; end
                        end
                        if (r_alpha && ca[11:1] == 11'h7B7) begin                  // 905F6E yscroll / tile bank
                            if (!uds_n) yscroll[15:8] <= cd[15:8];
                            if (!lds_n) yscroll[7:0]  <= cd[7:0];
                        end
                        if (r_xscr) begin
                            if (!uds_n) xscroll[15:8] <= cd[15:8];
                            if (!lds_n) xscroll[7:0]  <= cd[7:0];
                        end
                    end
                    else if (r_mio && !ca[8] && port_n == 3'd7) ev_main_rd <= 1'b1;   // 80300F response read
                    bst <= B_RAM;
                end
            end
        B_ROMHI:
            if (m_ack) begin
                rd[15:8] <= arb_d;
                m_req    <= 1'b0;
                bst      <= B_ROMGAP;
            end
        B_ROMGAP: begin
            m_bank <= 3'd1;
            m_a    <= lo_base + {4'd0, rom_w};
            m_req  <= 1'b1;
            bst    <= B_ROMLO;
        end
        B_ROMLO:
            if (m_ack) begin
                rd[7:0] <= arb_d;
                m_req   <= 1'b0;
                bst     <= B_DONE;
            end
        B_RAM: bst <= B_RAM2;
        B_RAM2: begin
            rd  <= r_ram   ? {pr_o[1].a_q, pr_o[2].a_q}
                 : r_ee    ? {8'hFF, pr_o[0].a_q}
                 : r_pf    ? {pr_o[3].a_q, pr_o[4].a_q}
                 : r_mo    ? {pr_o[5].a_q, pr_o[6].a_q}
                 : r_spare ? {pr_o[11].a_q, pr_o[12].a_q}
                 : r_alpha ? {pr_o[7].a_q, pr_o[8].a_q}
                 : r_pal   ? {pr_o[9].a_q, pr_o[10].a_q}
                 : (r_mio && !ca[8] && port_n < 3'd4) ? {8'hFF, in_ports[{port_n[1:0], 3'b000} +: 8]}
                 : (r_mio && !ca[8] && port_n == 3'd4) ? {8'h00, status}
                 : (r_mio && !ca[8] && port_n == 3'd7) ? {8'hFF, main_latch}
                 : 16'hFFFF;
            bst <= B_DONE;
        end
        // end of access = data strobes released (not AS): TAS holds AS low across its read and write, and the
        // write half must start a new access
        B_DONE:
            if (as_n || (uds_n && lds_n)) begin
                ev_slap <= 1'b1;                                                    // slapstic strobe: end of access
                bst     <= B_IDLE;
            end
        default: bst <= B_IDLE;
    endcase
end

wire [2:0] ipl = main_pend ? 3'd6 : vbl_irq ? 3'd4 : 3'd0;

always_comb begin
    m68k_0_i         = '0;
    m68k_0_i.d       = {16'd0, rd};
    m68k_0_i.dtack_n = bst != B_DONE;
    m68k_0_i.dsack_n = 2'b11;
    m68k_0_i.sterm_n = 1'b1;
    m68k_0_i.berr_n  = 1'b1;
    m68k_0_i.halt_n  = ~cpu_rst;                // external reset = RESET + HALT together (68000 / 68010)
    m68k_0_i.reset_n = ~cpu_rst;
    m68k_0_i.vpa_n   = ~(iack && !as_n);
    m68k_0_i.avec_n  = 1'b1;
    m68k_0_i.cdis_n  = 1'b1;
    m68k_0_i.ipl_n   = ~ipl;
    m68k_0_i.br_n    = 1'b1;
    m68k_0_i.bgack_n = 1'b1;
    m68k_0_i.mode    = 1'b0;
end

// slapstic slots: the submodel's chip sees every main CPU access; the others stay in reset
always_comb begin
    slapstic_0_i        = '0;
    slapstic_0_i.rst    = cpu_rst || submodel != 2'd0;
    slapstic_0_i.access = ev_slap;
    slapstic_0_i.cs     = slap_cs;
    slapstic_0_i.a      = slap_a[14:1];
    slapstic_1_i        = slapstic_0_i;
    slapstic_1_i.rst    = cpu_rst || submodel != 2'd1;
    slapstic_2_i        = slapstic_0_i;
    slapstic_2_i.rst    = cpu_rst || submodel != 2'd2;
    slapstic_3_i        = slapstic_0_i;
    slapstic_3_i.rst    = cpu_rst || submodel != 2'd3;
end

/////////////////////////////  Sound CPU (6502)  /////////////////////////////

wire        snd_rst = cpu_rst | ~outl[7];
wire [15:0] sa  = t65_0_o.a;
wire        srw = t65_0_o.rw;
wire        s_rom = sa[15:14] != 2'b00;                      // 4000-FFFF
wire        s_ram = !s_rom && !sa[12];                       // 0000-0FFF, mirror 2000
wire        s_io1 = !s_rom && sa[12] && !sa[11];             // 1000-17FF (mirror 27C0): sa[5:4] register
wire        s_io2 = !s_rom && sa[12] &&  sa[11];             // 1800-1FFF

logic  [4:0] s_cnt;                              // clocks since the last enable
logic        s_go, s_have, s_req, s_ack;
logic  [7:0] s_di, s_q;
logic        s_en;
logic  [7:0] soundctl;                           // LS259 16T/U
logic  [7:0] mixer;
logic  [7:0] tms_d;
logic        pk_wpend;
logic  [3:0] pk_wa;
logic  [7:0] pk_wd;
logic        ym_wr;
logic        ev_s_snd_rd, ev_s_main_wr, ev_s_irq_ack;
logic  [7:0] ev_s_main_d;

wire [7:0] s_status = {snd_pend, main_pend, tms5220rsws_0_o.ready_n, in_ports[35], 4'd0};   // 1030
wire [7:0] s_io_d   = s_io1 ? (sa[5:4] == 2'd1 ? snd_latch : sa[5:4] == 2'd2 ? in_ports[47:40]
                                : sa[5:4] == 2'd3 ? s_status : 8'hFF)
                            : (sa[5:4] == 2'd0 ? pokey_0_o.dout : sa[5:4] == 2'd1 ? ym2151_0_o.dout : 8'hFF);

always_ff @(posedge clk) begin
    s_en         <= 1'b0;
    ym_wr        <= 1'b0;
    ev_s_snd_rd  <= 1'b0;
    ev_s_main_wr <= 1'b0;
    ev_s_irq_ack <= 1'b0;
    if (ce_179) pk_wpend <= 1'b0;                // a pending POKEY write is taken on this POKEY clock
    if (s_cnt != 5'd31) s_cnt <= s_cnt + 5'd1;
    if (snd_rst) begin
        s_req    <= 1'b0;
        s_have   <= 1'b1;
        soundctl <= 8'd0;
        mixer    <= 8'd0;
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
            s_di   <= s_ram ? pr_o[15].a_q : s_io_d;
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
                if (s_io1 && sa[5:4] == 2'd1) ev_s_snd_rd  <= 1'b1;              // 1010 command read
                if (s_io2 && sa[5:4] == 2'd3) ev_s_irq_ack <= 1'b1;              // 1830 IRQ acknowledge
            end
            else begin
                if (s_io1 && sa[5:4] == 2'd0) begin ev_s_main_wr <= 1'b1; ev_s_main_d <= t65_0_o.dout; end
                if (s_io1 && sa[5:4] == 2'd2) mixer <= t65_0_o.dout;
                if (s_io1 && sa[5:4] == 2'd3) soundctl[sa[2:0]] <= t65_0_o.dout[7];
                if (s_io2 && sa[5:4] == 2'd0) begin pk_wpend <= 1'b1; pk_wa <= sa[3:0]; pk_wd <= t65_0_o.dout; end
                if (s_io2 && sa[5:4] == 2'd1) ym_wr <= 1'b1;
                if (s_io2 && sa[5:4] == 2'd2) tms_d <= t65_0_o.dout;
                if (s_io2 && sa[5:4] == 2'd3) ev_s_irq_ack <= 1'b1;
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
    t65_0_i.irq_n  = ~s_irq;
    t65_0_i.nmi_n  = ~snd_pend;                 // command latch full
    t65_0_i.di     = s_di;
end

/////////////////////////////  ROM cache arbiter  /////////////////////////////

// 68010 first; a grant runs one cache read, then a clock with rc_req low
logic [1:0] arb;                                 // 0 idle, 1 main, 2 sound, 3 gap
always_ff @(posedge clk) begin
    m_ack <= 1'b0;
    s_ack <= 1'b0;
    if (reset) begin
        arb    <= 2'd0;
        rc_req <= 1'b0;
    end
    else case (arb)
        2'd0:
            if (m_req) begin
                rc_req <= 1'b1; rc_bank <= m_bank; rc_a <= m_a; arb <= 2'd1;
            end
            else if (s_req) begin
                rc_req <= 1'b1; rc_bank <= 3'd2; rc_a <= snd_base + {6'd0, sa}; arb <= 2'd2;
            end
        2'd1, 2'd2:
            if (rc_ack) begin
                rc_req <= 1'b0;
                arb_d  <= rc_d;
                s_q    <= rc_d;
                if (arb == 2'd1) m_ack <= 1'b1; else s_ack <= 1'b1;
                arb    <= 2'd3;
            end
        default: arb <= 2'd0;
    endcase
end

/////////////////////////////  Latches and interrupts  /////////////////////////////

always_ff @(posedge clk) begin
    if (cpu_rst) begin
        snd_pend  <= 1'b0;
        main_pend <= 1'b0;
        vbl_irq   <= 1'b0;
        ee_unl    <= 1'b0;
    end
    else begin
        if (ph == 3'd0 && hc == 9'd0 && vc == 9'd240) vbl_irq <= 1'b1;
        if (ev_vbl_ack) vbl_irq <= 1'b0;
        if (ev_ee_unlock) ee_unl <= 1'b1;
        if (ev_ee_wr) ee_unl <= 1'b0;                                           // 2804: locks after a write
        if (ev_snd_wr) begin snd_latch <= ev_snd_d; snd_pend <= 1'b1; end
        if (ev_s_snd_rd) snd_pend <= 1'b0;
        if (ev_s_main_wr) begin main_latch <= ev_s_main_d; main_pend <= 1'b1; end
        if (ev_main_rd || snd_rst) main_pend <= 1'b0;                          // read, or sound reset acknowledge
    end
end

// 6502 IRQ on 32V (lines 32 / 96 / 160 / 224), cleared by 1830
always_ff @(posedge clk) begin
    if (snd_rst) s_irq <= 1'b0;
    else begin
        if (ph == 3'd0 && hc == 9'd0 && vc[5:0] == 6'd32) s_irq <= 1'b1;
        if (ev_s_irq_ack) s_irq <= 1'b0;
    end
end

/////////////////////////////  Sound chips and mixer  /////////////////////////////

always_comb begin
    ym2151_0_i        = '0;
    ym2151_0_i.rst    = reset;
    ym2151_0_i.ce     = ce_358;
    ym2151_0_i.cs_n   = ~ym_wr;
    ym2151_0_i.we_n   = ~ym_wr;
    ym2151_0_i.rd_n   = 1'b1;
    ym2151_0_i.a0     = sa[0];
    ym2151_0_i.din    = t65_0_o.dout;
    ym2151_0_i.ic_n   = soundctl[0];     // /IC (YM2151 reset, low = reset): writes ignored while low

    pokey_0_i         = '0;
    pokey_0_i.reset_n = ~snd_rst;
    pokey_0_i.ce      = ce_179;
    pokey_0_i.wr_en   = pk_wpend;
    pokey_0_i.addr    = pk_wpend ? pk_wa : sa[3:0];
    pokey_0_i.din     = pk_wd;

    tms5220rsws_0_i       = '0;
    tms5220rsws_0_i.reset = snd_rst;
    tms5220rsws_0_i.pause = pause;
    tms5220rsws_0_i.ws_n  = soundctl[1];                     // Q1: speech write, active low
    tms5220rsws_0_i.rs_n  = soundctl[2];                     // Q2: speech read, active low
    tms5220rsws_0_i.d_in  = tms_d;
end

// mixer (1020): YM2151 (d & 7) / 7 x 0.48, POKEY ((d >> 3) & 3) / 3 x 0.32, TMS5220 ((d >> 5) & 7) / 7 x 0.80;
// coefficients / 4096: 0.48 / 7 = 281, 0.32 / 3 = 437 (POKEY sum 0-60 x 546 = full scale), 0.80 / 7 = 468.
// The gains are 2 / 3 bits and the coefficients constant, so every product is a few shifted adds (no multiplier).
wire [5:0]  pk_sum = {2'd0, pokey_0_o.ch0} + {2'd0, pokey_0_o.ch1} + {2'd0, pokey_0_o.ch2} + {2'd0, pokey_0_o.ch3};
logic signed [31:0] mix_l, mix_r, ym_l, ym_r, pk_m, tm_m;
always_ff @(posedge clk) begin
    ym_l <= k281(gain3(ym2151_0_o.left,  mixer[2:0]));
    ym_r <= k281(gain3(ym2151_0_o.right, mixer[2:0]));
    pk_m <= kpk(pk_sum, mixer[4:3]);
    tm_m <= k468(gain3(tms5220rsws_0_o.audio, mixer[7:5]));
    mix_l <= (ym_l + tm_m) >>> 12;
    mix_r <= (ym_r + tm_m) >>> 12;
    audio_l <= sat16(mix_l + (pk_m >>> 12));
    audio_r <= sat16(mix_r + (pk_m >>> 12));
end

function automatic [15:0] sat16(input signed [31:0] v);
    sat16 = v > 32'sd32767 ? 16'h7FFF : v < -32'sd32768 ? 16'h8000 : v[15:0];
endfunction

// x * g for a 3-bit gain g (0-7): at most 7 x 32768 = 229376
function automatic signed [18:0] gain3(input signed [15:0] x, input [2:0] g);
    logic signed [18:0] a;
    a = $signed({{3{x[15]}}, x});
    gain3 = (g[0] ? a : 19'sd0) + (g[1] ? a <<< 1 : 19'sd0) + (g[2] ? a <<< 2 : 19'sd0);
endfunction

// x * 281 = x * (256 + 16 + 8 + 1)
function automatic signed [31:0] k281(input signed [18:0] v);
    logic signed [27:0] x, p;
    x = $signed({{9{v[18]}}, v});
    p = (x <<< 8) + (x <<< 4) + (x <<< 3) + x;
    k281 = $signed({{4{p[27]}}, p});
endfunction

// x * 468 = x * (512 - 32 - 8 - 4)
function automatic signed [31:0] k468(input signed [18:0] v);
    logic signed [27:0] x, p;
    x = $signed({{9{v[18]}}, v});
    p = (x <<< 9) - (x <<< 5) - (x <<< 3) - (x <<< 2);
    k468 = $signed({{4{p[27]}}, p});
endfunction

// POKEY: sum x 2-bit gain x 437 x 546; 437 x 546 = 238602 = 2^18 - 2^15 + 2^13 + 2^10 + 2^3 + 2^1
function automatic signed [31:0] kpk(input [5:0] s, input [1:0] g);
    logic [27:0] x, p;
    x = (g[0] ? {22'd0, s} : 28'd0) + (g[1] ? {21'd0, s, 1'b0} : 28'd0);
    p = (x << 18) - (x << 15) + (x << 13) + (x << 10) + (x << 3) + (x << 1);    // at most 189 x 238602 < 2^26
    kpk = $signed({4'd0, p});
endfunction

/////////////////////////////  Video engine glue  /////////////////////////////

// The shared video engine (dispatcher, rtl/dispatcher/atari_video.sv) renders the playfield, motion objects and alpha
// into the line buffers (render-ahead ring, slot = display line & 7):
//   block 13 {0, 0, slot, x}: playfield {colour bank, colour3, pen4} (opaque, all 336 pixels)
//   block 13 {0, 1, slot, x}: motion objects {colour4, pen4}, 0 = none (cleared by the display as it reads)
//   block 14 {0, slot, x}: alpha {colour[5], present, colour[3:0], pen2} (colour[4] is always 0; bit 6 = drawn)
// Per line: SLIP entry of the line's band (alpha word 0x7C0 + ((y + yscroll - 1) & 511) / 8, registered address),
// the 43 playfield tiles (64 x 64 map scanned by columns), then the band's MO list. Planes a quarter region apart,
// plane 3 = pen bit 3 (ROMREGION_INVERT: bytes inverted). This glue gives the engine the tile addresses and the MO
// entry decode (split entry: w0 code, w1 x / colour, w2 y / hflip / size, w3 link) and maps its RAM indices.

wire  [8:0] xscr9 = xscroll[8:0];
wire  [8:0] yscr9 = yscroll[15:7];
wire  [1:0] tbank = yscroll[1:0];
wire        vind  = submodel == 2'd3;
wire        cbank = ~vind;                       // playfield colours 0x18-0x1F (Vindicators II: 0x10-0x17)
wire [21:0] obj_base = {game_cfg[161:152], 12'h000};                // obj page (game_cfg bytes 19-20)
logic [19:0] q_stride;                           // plane stride = region / 4
always_comb
    case (submodel)
        2'd1:    q_stride = 20'h18000;
        2'd3:    q_stride = 20'h30000;
        default: q_stride = 20'h10000;
    endcase

// tile code modulo the tile count (region / 32: 8192, 12288 or 24576)
function automatic [14:0] modt(input [14:0] c, input [1:0] sm);
    case (sm)
        2'd1:    modt = c >= 15'd24576 ? c - 15'd24576 : c >= 15'd12288 ? c - 15'd12288 : c;
        2'd3:    modt = c >= 15'd24576 ? c - 15'd24576 : c;
        default: modt = {2'b00, c[12:0]};
    endcase
endfunction

// tile row r of a motion object x its width in tiles (w + 1), as shifted adds: at most 15 x 8 = 120
function automatic [6:0] rowk(input [3:0] r, input [2:0] w);
    logic [6:0] k;
    k = {4'd0, w} + 7'd1;
    rowk = (r[0] ? k : 7'd0) + (r[1] ? {k[5:0], 1'b0} : 7'd0) + (r[2] ? {k[4:0], 2'b00} : 7'd0)
         + (r[3] ? {k[3:0], 3'b000} : 7'd0);
endfunction

wire [15:0] pfq  = {pr_o[3].b_q, pr_o[4].b_q};
wire [15:0] mw0  = ve_o.w0, mw1 = ve_o.w1, mw2 = ve_o.w2, mw3 = ve_o.w3;
wire  [3:0] m_h1  = {1'b0, mw2[2:0]} + 4'd1;                         // height in tiles
wire  [8:0] m_row = {1'b0, ve_o.gy} + mw2[15:7] + yscr9 + {2'b00, m_h1, 3'b000};

always_comb begin
    ve_i            = '0;
    ve_i.en         = ee_done;
    ve_i.vc         = vc;
    ve_i.line_start = line_start;
    ve_i.k_alpha    = 1'b1;
    ve_i.k_slip     = 2'd2;
    ve_i.xscr       = xscr9;
    ve_i.yb         = yscr9;
    ve_i.pf_tk_a    = obj_base + {4'd0, modt({1'b0, tbank, pfq[11:0]} ^ 15'h0800, submodel), 3'b000};
    ve_i.pf_tk_s    = q_stride;
    ve_i.pf_attr    = {cbank, ve_o.pfw[14:12], 4'd0};
    ve_i.t_tk_a     = obj_base + {4'd0, modt(ve_o.t_code + {12'd0, ve_o.m_tx}, submodel), 3'b000};
    ve_i.t_tk_s     = q_stride;
    ve_i.m_vis      = m_row < {2'b00, m_h1, 3'b000};
    ve_i.m_r        = m_row[2:0];
    ve_i.m_code     = (mw0[14:0] ^ 15'h0800) + {8'd0, rowk({1'b0, m_row[5:3]}, mw2[5:3])};
    ve_i.m_w        = mw2[5:3];
    ve_i.m_x9       = mw1[15:7] - xscr9;
    ve_i.m_hf       = mw2[6];
    ve_i.m_attr     = {mw1[3:0], 4'd0};
    ve_i.m_link     = mw3[9:0];
    ve_i.a_hi       = ve_o.aw[14];
    ve_i.a_opq      = ve_o.aw[15];
    ve_i.a_col      = ve_o.aw[13:10];
end
assign tk_dsc_en   = vind;
assign tk_dsc_base = obj_base + 22'h88000;
always_comb gw_a0 = {1'b0, ve_o.aw[9:0], ve_o.agy[2:0], ve_o.a_lo};    // alpha char row byte: code * 16 + 2 y (+ 1)

/////////////////////////////  Display  /////////////////////////////

// per pixel (ph): 0 playfield + alpha addresses, 1 MO address, 2 playfield / alpha data, 3 MO data -> merge ->
// palette address (MO entry cleared), 5 RGB out. Merge: alpha drawn on top; MO pen 2-15 replaces the playfield;
// MO pen 1 flips playfield colour bit 0x80 (Vindicators II: only for MO colour != 0).
logic [8:0] lb_rx;
logic       lb_mo;
logic [7:0] pf8, al8;
logic [9:0] pal_a;
logic       mo_clr;

wire [7:0] mo8    = pr_o[13].b_q;
wire       shadow = mo8[3:0] == 4'd1 && (!vind || mo8[7:4] != 4'd0);
wire [9:0] idx    = al8[6] ? {2'b00, al8[7], 1'b0, al8[5:0]}
                  : (mo8[3:0] != 4'd0 && mo8[3:0] != 4'd1) ? {2'b01, mo8}
                  : {2'b10, pf8 ^ {shadow, 7'd0}};

always_ff @(posedge clk) begin
    ce_pix <= ph == 3'd5;
    mo_clr <= 1'b0;
    case (ph)
        3'd0: begin lb_rx <= crt_flip ? 9'd335 - hc : hc; lb_mo <= 1'b0; end
        3'd1: lb_mo <= 1'b1;
        3'd2: begin pf8 <= pr_o[13].b_q; al8 <= pr_o[14].b_q; end
        3'd3: begin pal_a <= idx; mo_clr <= !vblank && hc < 9'd336; end    // visible only: vblank lines alias slots
                                                                             // being rendered ahead
        3'd5: begin
            video_hblank <= hc >= 9'd336;
            video_vblank <= vblank;
            video_hs     <= hc >= hs_at && hc < hs_at + 9'd32;
            video_vs     <= vc >= vs_at && vc < vs_at + 9'd3;
            if (hc >= 9'd336 || vblank) {video_r, video_g, video_b} <= 24'd0;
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

wire cpu_we_hi = ram_we && !uds_n;
wire cpu_we_lo = ram_we && !lds_n;
always_comb begin
    pr_i = '0;
    // 0: EEPROM 2804 512 B (low byte lane); 0xFF fill after reset
    pr_i[0].a_addr = {7'd0, ee_done ? ca[9:1] : ee_i[8:0]};
    pr_i[0].a_d    = ee_done ? cd[7:0] : 8'hFF;
    pr_i[0].a_we   = ee_done ? (ram_we && r_ee) : 1'b1;
    // 1 / 2: work RAM 800000
    pr_i[1].a_addr = {4'd0, ca[12:1]};   pr_i[1].a_d = cd[15:8];   pr_i[1].a_we = cpu_we_hi && r_ram;
    pr_i[2].a_addr = {4'd0, ca[12:1]};   pr_i[2].a_d = cd[7:0];    pr_i[2].a_we = cpu_we_lo && r_ram;
    // 3 / 4: playfield 64 x 64
    pr_i[3].a_addr = {4'd0, ca[12:1]};   pr_i[3].a_d = cd[15:8];   pr_i[3].a_we = cpu_we_hi && r_pf;
    pr_i[4].a_addr = {4'd0, ca[12:1]};   pr_i[4].a_d = cd[7:0];    pr_i[4].a_we = cpu_we_lo && r_pf;
    pr_i[3].b_addr = {4'd0, ve_o.pf_col, ve_o.pf_row};                 // engine: map scanned by columns
    pr_i[4].b_addr = {4'd0, ve_o.pf_col, ve_o.pf_row};
    // 5 / 6: motion objects (4 x 1024 words)
    pr_i[5].a_addr = {4'd0, ca[12:1]};   pr_i[5].a_d = cd[15:8];   pr_i[5].a_we = cpu_we_hi && r_mo;
    pr_i[6].a_addr = {4'd0, ca[12:1]};   pr_i[6].a_d = cd[7:0];    pr_i[6].a_we = cpu_we_lo && r_mo;
    pr_i[5].b_addr = {4'd0, ve_o.mo_w, ve_o.mo_l};                     // engine: split entry {word, link}
    pr_i[6].b_addr = {4'd0, ve_o.mo_w, ve_o.mo_l};
    // 7 / 8: alpha 64 x 31 + yscroll + SLIP; B = renderer
    pr_i[7].a_addr = {5'd0, ca[11:1]};   pr_i[7].a_d = cd[15:8];   pr_i[7].a_we = cpu_we_hi && r_alpha;
    pr_i[8].a_addr = {5'd0, ca[11:1]};   pr_i[8].a_d = cd[7:0];    pr_i[8].a_we = cpu_we_lo && r_alpha;
    pr_i[7].b_addr = {5'd0, ve_al_rb};
    pr_i[8].b_addr = {5'd0, ve_al_rb};
    // 9 / 10: palette 1024 x IRGB; B = display
    pr_i[9].a_addr  = {6'd0, ca[10:1]};  pr_i[9].a_d  = cd[15:8];  pr_i[9].a_we  = cpu_we_hi && r_pal;
    pr_i[10].a_addr = {6'd0, ca[10:1]};  pr_i[10].a_d = cd[7:0];   pr_i[10].a_we = cpu_we_lo && r_pal;
    pr_i[9].b_addr  = {6'd0, pal_a};
    pr_i[10].b_addr = {6'd0, pal_a};
    // 11 / 12: spare video RAM 904000
    pr_i[11].a_addr = {5'd0, ca[11:1]};  pr_i[11].a_d = cd[15:8];  pr_i[11].a_we = cpu_we_hi && r_spare;
    pr_i[12].a_addr = {5'd0, ca[11:1]};  pr_i[12].a_d = cd[7:0];   pr_i[12].a_we = cpu_we_lo && r_spare;
    // 13: line buffers {layer (0 playfield, 1 MO), slot, x}; A = engine draw stage, B = display (clears MO entries)
    pr_i[13].a_addr = {3'd0, ve_o.lb_a[9], ve_o.slot, ve_o.lb_a[8:0]};  pr_i[13].a_d = ve_o.lb_d;  pr_i[13].a_we = ve_o.lb_we;
    pr_i[13].b_addr = {3'd0, lb_mo, vc[2:0], lb_rx};          pr_i[13].b_d = 8'd0;  pr_i[13].b_we = mo_clr;
    // 14: alpha line buffers {slot, x}; A = engine alpha renderer, B = display
    pr_i[14].a_addr = {4'd0, ve_o.slot, ve_o.al_x};  pr_i[14].a_d = ve_o.al_d;  pr_i[14].a_we = ve_o.al_we;
    pr_i[14].b_addr = {4'd0, vc[2:0], lb_rx};
    // 15: 6502 RAM 4 KB
    pr_i[15].a_addr = {4'd0, sa[11:0]};  pr_i[15].a_d = t65_0_o.dout;  pr_i[15].a_we = s_ram_we;
end

/* verilator lint_off UNUSED */
wire unused = ^{game_cfg, in_ports, xscroll, yscroll, m68k_0_o, mw3[15:10], ve_o, t65_0_o.sync,
                ym2151_0_o.irq_n, pokey_0_o.pot_count, tms5220rsws_0_o.d_out, tms5220rsws_0_o.int_n, pr_o,
                slapstic_0_o, slapstic_1_o, slapstic_2_o, slapstic_3_o};
/* verilator lint_on UNUSED */

endmodule
