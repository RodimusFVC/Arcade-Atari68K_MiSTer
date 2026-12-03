//============================================================================
//  badlands_board.sv - Atari Bad Lands on the Atari68K pools
//  Copyright (C) 2026 Rodimus
//  Based on MAME atari/badlands.cpp, atari/badlands_v.cpp and atari/atarimo.cpp (Aaron Giles, BSD-3-Clause)
//
//  Boards never instantiate a CPU, sound chip, ROM store or board RAM: this board drives the pool ports
//  (rtl/atari68k_dispatcher.sv, Pool contract in Claude/atari68k_core_2026-11-22.md).
//
//  Clock: clock set 0 = 42.954545 MHz = 3 x 14.318181 MHz. ph = clk / 6: 68000 7.16 MHz (cen_p ph 0, cen_n ph 3),
//  pixel 7.16 MHz; clk / 24 = 1.79 MHz (6502 cycle), clk / 12 = 3.58 MHz (YM2151). Raster 456 x 262, visible 336 x 240.
//  Main board: 68000, EEPROM 2816 (2 KB, low byte, unlock FEE000, locks after a write; reads 0 while unlocked),
//  IRQ1 = VBLANK (acknowledged at FE2000), IRQ2 = sound response latch full (cleared by reading it at FEA000).
//  Sound section on the same board: 6502 + YM2151 (no POKEY, no speech); NMI = command latch full, IRQ = timer at
//  scanlines 0 / 64 / 128 / 192 (acknowledged at 2806; the YM2151 IRQ is not wired); WRIO 2A04 bits 7:6 = ROM bank
//  at 3000-3FFF, bit 0 = YM2151 reset (low). FC0000 write resets the 6502 (and clears WRIO); FC0000 read bit 8 =
//  command latch full. Two steering wheels (FE6000 / FE6002, free-running 8-bit counters from the top level's dial
//  inputs) and two gas pedals (FE6004 / FE6006: a counter per pedal, 0x80 at reset, one step down at every VBLANK
//  while the pedal is up).
//  Video: one 64 x 32 playfield (8 x 8, no scroll; code = word & 0x1FFF, + bank * 0x1000 when bit 12 is set (bank =
//  FEC000 bit 0), colour 15:13), Atari motion objects (64 entries, not linked: entries 0-63 in order, last wins;
//  split tables: word k of entry e at MO RAM word k * 64 + e; 16 x 8 tiles, height 1-16 tiles), 4 bpp packed tiles
//  in 8-bit regions, graphics bytes inverted; palette 256 x IRGB_1555 (8-bit RAM on the high byte lane), MO at 0x80.
//  Merge: the MO pixel shows if its priority bit is set or the playfield pen bit 3 is clear.
//  Pools used:
//    m68k_0           68000 main (68010 build); autovector IRQ1 / IRQ2
//    t65_0, ym2151_0    6502 sound CPU, YM2151
//    ROM cache        banks 0 / 1 main hi / lo, 2 6502 (main word-cache misses first)
//    tile cache       playfield ("tiles" role): one request = the whole 32-byte tile (stride 8, rows 4 bytes);
//                     MO ("obj" role): a 16 x 8 tile is 64 bytes, one request = rows 0-3 or 4-7 of both halves
//    RAM blocks       0 EEPROM 2816, 1/2 + 16 program word cache (data hi / lo, line tags), 3/4 playfield,
//                     5/6 motion objects, 9/10 palette (entry high / low byte), 11/12 RAM FFF200-FFFFFF,
//                     13 PF + MO line buffers, 15 6502 RAM 8 KB
//  Bus timing as the Klax board: writes end at once, RAM / IO reads after 3 clocks, program reads through a 64 KB
//  word cache (hit in 2 clocks, a miss reads the word through the ROM cache).
//============================================================================

module badlands_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    input  logic [255:0] game_cfg,
    output logic        ce_pix,

    input  logic [47:0] in_ports,          // FE4000 low byte / sound board coins / pedals (gen_mra PORTS_BY_MACHINE)
    input  logic [31:0] analog,            // {-, -, P2 steering, P1 steering}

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

    output chip_pool_pkg::t65_i_t          t65_0_i,
    input  chip_pool_pkg::t65_o_t          t65_0_o,
    output chip_pool_pkg::ym2151_i_t         ym2151_0_i,
    input  chip_pool_pkg::ym2151_o_t         ym2151_0_o,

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
logic [4:0] div24 = 5'd0;
always_ff @(posedge clk) begin
    ph    <= ph == 3'd5 ? 3'd0 : ph + 3'd1;
    div24 <= div24 == 5'd23 ? 5'd0 : div24 + 5'd1;
end

wire run    = ~pause;
wire ce_179 = run && div24 == 5'd0;                          // 6502 cycle
wire ce_358 = run && (div24 == 5'd0 || div24 == 5'd12);      // YM2151 cen
assign m68k_0_cen_p = run && ph == 3'd0;
assign m68k_0_cen_n = run && ph == 3'd3;

/////////////////////////////  Reset-time init  /////////////////////////////

// After reset: EEPROM (block 0, 2 KB) filled with 0xFF (a blank 2816) unless a saved NVRAM was loaded, and the
// program word cache tags (block 16, 8K lines) cleared; CPUs held until done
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
wire vblank   = vc >= 9'd240;
wire vbl_tick = ph == 3'd0 && hc == 9'd0 && vc == 9'd240;      // VBLANK start

wire [8:0] hs_at = 9'd360 + {{5{h_adj[3]}}, h_adj};
wire [8:0] vs_at = 9'd250 + {{5{v_adj[3]}}, v_adj};

/////////////////////////////  68000 address decode  /////////////////////////////

// main map: 000000-03FFFF ROM, FC0000 sound busy (read) / sound reset (write), FD0000-FD1FFF EEPROM (low byte),
// FE0000 watchdog, FE2000 VBLANK IRQ ack, FE4000 switches, FE6000-FE6007 steering / pedals, FE8000 command latch
// (high byte), FEA000 response latch (high byte), FEC000 playfield tile bank, FEE000 EEPROM unlock,
// FFC000-FFC3FF palette (high byte), FFE000-FFEFFF playfield, FFF000-FFF1FF MO, FFF200-FFFFFF RAM
localparam [3:0] R_NONE = 4'd0, R_ROM = 4'd1, R_SND = 4'd2, R_EE = 4'd3, R_ACK = 4'd4, R_IN = 4'd5, R_AN = 4'd6,
                 R_SL = 4'd7, R_ML = 4'd8, R_PFB = 4'd9, R_UNL = 4'd10, R_PAL = 4'd11, R_PF = 4'd12, R_MO = 4'd13,
                 R_RAM = 4'd14;
function automatic [3:0] decode(input [23:1] a);
    decode = R_NONE;
    if (a[23:18] == 6'd0)                  decode = R_ROM;
    else if (a[23:13] == 11'h7E0)          decode = R_SND;     // FC0000-FC1FFF
    else if (a[23:13] == 11'h7E8)          decode = R_EE;      // FD0000-FD1FFF
    else if (a[23:13] == 11'h7F1)          decode = R_ACK;     // FE2000-FE3FFF
    else if (a[23:13] == 11'h7F2)          decode = R_IN;      // FE4000-FE5FFF
    else if (a[23:3] == 21'h1FCC00)        decode = R_AN;      // FE6000-FE6007
    else if (a[23:13] == 11'h7F4)          decode = R_SL;      // FE8000-FE9FFF
    else if (a[23:13] == 11'h7F5)          decode = R_ML;      // FEA000-FEBFFF
    else if (a[23:13] == 11'h7F6)          decode = R_PFB;     // FEC000-FEDFFF
    else if (a[23:13] == 11'h7F7)          decode = R_UNL;     // FEE000-FEFFFF
    else if (a[23:10] == 14'h3FF0)         decode = R_PAL;     // FFC000-FFC3FF
    else if (a[23:12] == 12'hFFE)          decode = R_PF;      // FFE000-FFEFFF
    else if (a[23:12] == 12'hFFF)          decode = a[11:9] == 3'd0 ? R_MO : R_RAM;   // FFF000-FFF1FF / FFF200-FFFFFF
endfunction

wire [21:0] mhi_base   = {game_cfg[17:8], 12'h000};        // maincpu_hi page (game_cfg bytes 1-2)
wire [21:0] mlo_base   = {game_cfg[33:24], 12'h000};       // maincpu_lo (bytes 3-4)
wire [21:0] snd_base   = {game_cfg[81:72], 12'h000};       // snd (bytes 9-10)
wire [21:0] obj_base   = {game_cfg[161:152], 12'h000};     // obj (bytes 19-20): MO tiles
wire [21:0] tiles_base = {game_cfg[177:168], 12'h000};     // tiles (bytes 21-22): playfield tiles

/////////////////////////////  Main CPU bus  /////////////////////////////

wire [23:1] ma   = m68k_0_o.a[23:1];
wire        m_as = !m68k_0_o.as_n;
wire        m_ds = !m68k_0_o.uds_n || !m68k_0_o.lds_n;
wire        m_rw = m68k_0_o.rw;
wire [15:0] md   = m68k_0_o.d[15:0];
wire        m_iack = m68k_0_o.fc == 3'b111;
wire  [3:0] m_reg  = decode(ma);

localparam [2:0] B_IDLE = 3'd0, B_ROMHI = 3'd1, B_ROMGAP = 3'd2, B_ROMLO = 3'd3, B_RAM = 3'd4, B_RAM2 = 3'd5,
                 B_PC = 3'd6, B_DONE = 3'd7;
logic  [2:0] bst = B_IDLE;
logic [15:0] mrd;
logic        m_we;                                       // pool write, the clock after the write was seen
logic        m_req, m_ack;
logic  [2:0] m_bank;
logic [21:0] m_a;
logic  [7:0] arb_d;

// program word cache (blocks 1 / 2 data at ma[15:1], block 16 tag at ma[15:3] = {valid word 3..0, ma[17:16]}), read at
// the CPU address every clock; pc_we writes the filled word + updated tag
logic        pc_we;
logic [15:0] pc_d;
logic  [7:0] pc_t;
wire   [7:0] pc_tq  = pr_o[16].a_q;
wire   [3:0] pc_wb  = 4'd1 << ma[2:1];
wire         pc_hit = pc_tq[1:0] == ma[17:16] && |(pc_tq[5:2] & pc_wb);

// events into the latch / interrupt block
logic        ev_ack, ev_unlock, ev_eewr, ev_sndrst, ev_cmd, ev_resp_rd;
logic  [7:0] ev_d;
logic        ee_unl;                                      // EEPROM /OE high: writes allowed, reads give 0
logic        pf_bank;                                     // FEC000 bit 0: playfield tile bank
logic        irq1, snd_pend, main_pend;
logic  [7:0] snd_latch, main_latch;
logic  [7:0] pedal0, pedal1;

// FE4000 low byte: 7 self test (active low, DIP), 6 VBLANK (active high), 5 / 4 P2 / P1 fire (active low), 3 freeze,
// 2:0 unused (1); high byte 0xFF
wire  [7:0] in_sw = {in_ports[7], vblank, in_ports[5:0]};

always_ff @(posedge clk) begin
    m_we  <= 1'b0;
    pc_we <= 1'b0;
    {ev_ack, ev_unlock, ev_eewr, ev_sndrst, ev_cmd, ev_resp_rd} <= 6'd0;
    if (cpu_rst) begin
        bst     <= B_IDLE;
        m_req   <= 1'b0;
        pf_bank <= 1'b0;
    end
    else case (bst)
        B_IDLE:
            if (m_as && !m_iack && m_ds) begin
                if (m_reg == R_ROM && m_rw) bst <= B_PC;           // word cache: q at ma next clock
                else begin
                    m_we <= !m_rw && m_reg != R_EE;
                    if (!m_rw) begin
                        if (m_reg == R_EE && ee_unl && !m68k_0_o.lds_n) begin m_we <= 1'b1; ev_eewr <= 1'b1; end
                        if (m_reg == R_UNL) ev_unlock <= 1'b1;
                        if (m_reg == R_ACK) ev_ack <= 1'b1;
                        if (m_reg == R_SND) ev_sndrst <= 1'b1;
                        if (m_reg == R_SL && !m68k_0_o.uds_n) begin ev_cmd <= 1'b1; ev_d <= md[15:8]; end
                        if (m_reg == R_PFB && !m68k_0_o.lds_n) pf_bank <= md[0];
                    end
                    else if (m_reg == R_ML && !m68k_0_o.uds_n) ev_resp_rd <= 1'b1;
                    bst <= m_rw ? B_RAM : B_DONE;                    // a write ends at once (the pool write follows)
                end
            end
        B_PC:
            if (pc_hit) begin
                mrd <= {pr_o[1].a_q, pr_o[2].a_q};
                bst <= B_DONE;
            end
            else begin
                m_bank <= 3'd0;
                m_a    <= mhi_base + {5'd0, ma[17:1]};
                m_req  <= 1'b1;
                pc_t   <= pc_tq[1:0] == ma[17:16] ? (pc_tq | {2'b00, pc_wb, 2'b00}) : {2'b00, pc_wb, ma[17:16]};
                bst    <= B_ROMHI;
            end
        B_ROMHI:
            if (m_ack) begin
                mrd[15:8] <= arb_d;
                m_req     <= 1'b0;
                bst       <= B_ROMGAP;
            end
        B_ROMGAP: begin
            m_bank <= 3'd1;
            m_a    <= mlo_base + {5'd0, ma[17:1]};
            m_req  <= 1'b1;
            bst    <= B_ROMLO;
        end
        B_ROMLO:
            if (m_ack) begin
                mrd[7:0] <= arb_d;
                m_req    <= 1'b0;
                pc_we    <= 1'b1;                                    // fill the word cache
                pc_d     <= {mrd[15:8], arb_d};
                bst      <= B_DONE;
            end
        B_RAM: bst <= B_RAM2;
        B_RAM2: begin
            case (m_reg)
                R_SND: mrd <= {7'h7F, snd_pend, 8'hFF};
                R_EE:  mrd <= {8'h00, ee_unl ? 8'h00 : pr_o[0].a_q};
                R_IN:  mrd <= {8'hFF, in_sw};
                R_AN:  case (ma[2:1])
                           2'd0: mrd <= {8'hFF, analog[7:0]};
                           2'd1: mrd <= {8'hFF, analog[15:8]};
                           2'd2: mrd <= {8'h00, pedal0};
                           default: mrd <= {8'h00, pedal1};
                       endcase
                R_ML:  mrd <= {main_latch, 8'h00};
                R_PAL: mrd <= {ma[1] ? pr_o[10].a_q : pr_o[9].a_q, 8'h00};
                R_PF:  mrd <= {pr_o[3].a_q, pr_o[4].a_q};
                R_MO:  mrd <= {pr_o[5].a_q, pr_o[6].a_q};
                R_RAM: mrd <= {pr_o[11].a_q, pr_o[12].a_q};
                default: mrd <= 16'h0000;
            endcase
            bst <= B_DONE;
        end
        // end of access = data strobes released (not AS): TAS holds AS low across its read and write
        B_DONE: if (!m_as || !m_ds) bst <= B_IDLE;
        default: bst <= B_IDLE;
    endcase
end

wire [2:0] ipl = main_pend ? 3'd2 : irq1 ? 3'd1 : 3'd0;

always_comb begin
    m68k_0_i         = '0;
    m68k_0_i.d       = {16'd0, mrd};
    m68k_0_i.dtack_n = bst != B_DONE;
    m68k_0_i.dsack_n = 2'b11;
    m68k_0_i.sterm_n = 1'b1;
    m68k_0_i.berr_n  = 1'b1;
    m68k_0_i.halt_n  = ~cpu_rst;                 // external reset = RESET + HALT together (68000 / 68010)
    m68k_0_i.reset_n = ~cpu_rst;
    m68k_0_i.vpa_n   = ~(m_iack && m_as);
    m68k_0_i.avec_n  = 1'b1;
    m68k_0_i.cdis_n  = 1'b1;
    m68k_0_i.ipl_n   = ~ipl;
    m68k_0_i.br_n    = 1'b1;
    m68k_0_i.bgack_n = 1'b1;
    m68k_0_i.mode    = 1'b0;
end

/////////////////////////////  Sound CPU (6502)  /////////////////////////////

// map: 0000-1FFF RAM, 2000-27FF YM2151 (A0), 2800 (mirror 05F9): 2802 command read, 2804 status, 2806 IRQ ack (read
// or write); 2A00 (mirror 05F9): 2A02 response write, 2A04 WRIO; 3000-3FFF ROM bank (WRIO 7:6) x 4 KB; 4000-FFFF ROM
logic        snd_reset_pulse;                    // stretched: the 6502 only samples reset on its enable
logic  [5:0] snd_rst_cnt;
wire        snd_rst = cpu_rst | snd_reset_pulse;
wire [15:0] sa   = t65_0_o.a;
wire        srw  = t65_0_o.rw;
wire        s_ram  = sa[15:13] == 3'd0;
wire        s_ym   = sa[15:11] == 5'b00100;                     // 2000-27FF
wire        s_io0  = sa[15:11] == 5'b00101 && !sa[9];           // 2800-29FF, 2C00-2DFF
wire        s_io1  = sa[15:11] == 5'b00101 && sa[9];            // 2A00-2BFF, 2E00-2FFF
wire        s_bank = sa[15:12] == 4'h3;
wire        s_rom  = sa[15:14] != 2'b00;

logic  [4:0] s_cnt;                              // clocks since the last enable
logic        s_have, s_req, s_ack;
logic  [7:0] s_di, s_q;
logic        s_en;
logic  [7:0] wrio;                               // 7:6 ROM bank, 5:4 coin counters, 0 YM2151 reset (low)
logic        ym_wr;
logic        timed_int;
logic        ev_s_cmd_rd, ev_s_resp_wr, ev_s_irq_ack;
logic  [7:0] ev_s_d;

// status 2804: 7 self test (active low), 6 command latch full (active low), 5 response latch full, 4 self test
// (active high), 3:2 0, 1 coin 1, 0 coin 2 (active high)
wire [7:0] s_stat = {in_ports[7], ~snd_pend, main_pend, ~in_ports[7], 2'b00, in_ports[9:8]};
wire [7:0] s_io_d = s_ym ? ym2151_0_o.dout
                  : s_io0 ? (sa[2:1] == 2'd1 ? snd_latch : sa[2:1] == 2'd2 ? s_stat : sa[2:1] == 2'd3 ? 8'hFF : 8'h00)
                  : 8'h00;
wire        s_romread = srw && (s_rom || s_bank);
wire [21:0] s_rom_a   = snd_base + (s_bank ? {8'd0, wrio[7:6], sa[11:0]} : {6'd0, sa});

always_ff @(posedge clk) begin
    s_en         <= 1'b0;
    ym_wr        <= 1'b0;
    ev_s_cmd_rd  <= 1'b0;
    ev_s_resp_wr <= 1'b0;
    ev_s_irq_ack <= 1'b0;
    if (s_cnt != 5'd31) s_cnt <= s_cnt + 5'd1;
    if (snd_rst) begin
        s_req  <= 1'b0;
        s_have <= 1'b1;
        wrio   <= 8'd0;                          // sound reset also clears WRIO: bank 0, YM2151 held in reset
        if (s_cnt >= 5'd23 && run) begin s_en <= 1'b1; s_cnt <= 5'd0; end      // keep the core clocked in reset
    end
    else begin
        // cycle start: fetch this cycle's read data
        if (s_cnt == 5'd1) begin
            s_have <= 1'b0;
            if (s_romread) s_req <= 1'b1;
        end
        if (s_cnt == 5'd3 && !s_romread) begin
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
                if (s_io0 && sa[2:1] == 2'd1) ev_s_cmd_rd  <= 1'b1;
                if (s_io0 && sa[2:1] == 2'd3) ev_s_irq_ack <= 1'b1;
            end
            else begin
                if (s_ym) ym_wr <= 1'b1;
                if (s_io0 && sa[2:1] == 2'd3) ev_s_irq_ack <= 1'b1;
                if (s_io1 && sa[2:1] == 2'd1) begin ev_s_resp_wr <= 1'b1; ev_s_d <= t65_0_o.dout; end
                if (s_io1 && sa[2:1] == 2'd2) wrio <= t65_0_o.dout;
            end
        end
    end
end

wire s_ram_we = s_en && !snd_rst && !srw && s_ram;

always_comb begin
    t65_0_i        = '0;
    t65_0_i.res_n  = ~snd_rst;
    t65_0_i.enable = s_en;
    t65_0_i.rdy    = 1'b1;
    t65_0_i.irq_n  = ~timed_int;                 // the YM2151 IRQ is not connected
    t65_0_i.nmi_n  = ~snd_pend;                  // command latch full
    t65_0_i.di     = s_di;
end

/////////////////////////////  ROM cache arbiter  /////////////////////////////

// 68000 first, then the 6502; a grant runs one cache read, then a clock with rc_req low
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
            if (m_req)      begin rc_req <= 1'b1; rc_bank <= m_bank; rc_a <= m_a;     arb <= 2'd1; end
            else if (s_req) begin rc_req <= 1'b1; rc_bank <= 3'd2;   rc_a <= s_rom_a; arb <= 2'd2; end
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

/////////////////////////////  Latches, interrupts, pedals  /////////////////////////////

// IRQ1 at VBLANK start until a write to FE2000; IRQ2 while the response latch is full. The 6502 timer IRQ at the start
// of scanlines 0 / 64 / 128 / 192, held until 2806 is accessed. The EEPROM locks at reset and after every write.
// Pedals: 0x80 at reset; at every VBLANK start a pedal that is up counts down by one (a held pedal keeps its value).
always_ff @(posedge clk) begin
    if (snd_rst_cnt != 6'd0) snd_rst_cnt <= snd_rst_cnt - 6'd1;
    snd_reset_pulse <= snd_rst_cnt != 6'd0;
    if (cpu_rst) begin
        irq1        <= 1'b0;
        snd_pend    <= 1'b0;
        main_pend   <= 1'b0;
        ee_unl      <= 1'b0;
        timed_int   <= 1'b0;
        snd_rst_cnt <= 6'd0;
        pedal0      <= 8'h80;
        pedal1      <= 8'h80;
    end
    else begin
        if (vbl_tick) begin
            irq1 <= 1'b1;
            if (!in_ports[16]) pedal0 <= pedal0 - 8'd1;
            if (!in_ports[17]) pedal1 <= pedal1 - 8'd1;
        end
        if (ev_ack) irq1 <= 1'b0;
        if (ev_unlock) ee_unl <= 1'b1;
        if (ev_eewr) ee_unl <= 1'b0;
        if (ev_cmd) begin snd_latch <= ev_d; snd_pend <= 1'b1; end
        if (ev_s_cmd_rd) snd_pend <= 1'b0;
        if (ev_s_resp_wr) begin main_latch <= ev_s_d; main_pend <= 1'b1; end
        if (ev_resp_rd) main_pend <= 1'b0;
        if (ev_sndrst) snd_rst_cnt <= 6'd63;                 // sound reset: 64-clock pulse to the 6502
        if (ph == 3'd0 && hc == 9'd0 && vc[5:0] == 6'd0 && vc < 9'd240) timed_int <= 1'b1;
        if (ev_s_irq_ack) timed_int <= 1'b0;
    end
end

/////////////////////////////  YM2151 and audio  /////////////////////////////

always_comb begin
    ym2151_0_i        = '0;
    ym2151_0_i.rst    = reset;
    ym2151_0_i.ce     = ce_358;
    ym2151_0_i.cs_n   = ~ym_wr;
    ym2151_0_i.we_n   = ~ym_wr;
    ym2151_0_i.rd_n   = 1'b1;
    ym2151_0_i.a0     = sa[0];
    ym2151_0_i.din    = t65_0_o.dout;
    ym2151_0_i.ic_n   = wrio[0];         // /IC (YM2151 reset, low = reset): writes ignored while low
end

// mono speaker: YM2151 left and right x 0.30 each = (L + R) x 1229 / 4096 (1024 + 128 + 64 + 8 + 4 + 1, shifted adds)
logic signed [31:0] ym_m;
always_ff @(posedge clk) begin
    ym_m    <= k1229($signed({ym2151_0_o.left[15], ym2151_0_o.left}) + $signed({ym2151_0_o.right[15], ym2151_0_o.right}));
    audio_l <= sat16(ym_m >>> 12);
    audio_r <= sat16(ym_m >>> 12);
end

function automatic signed [31:0] k1229(input signed [16:0] v);
    logic signed [31:0] x;
    x = $signed({{15{v[16]}}, v});
    k1229 = (x <<< 10) + (x <<< 7) + (x <<< 6) + (x <<< 3) + (x <<< 2) + x;
endfunction

function automatic [15:0] sat16(input signed [31:0] v);
    sat16 = v > 32'sd32767 ? 16'h7FFF : v < -32'sd32768 ? 16'h8000 : v[15:0];
endfunction

/////////////////////////////  Video engine glue  /////////////////////////////

// The shared video engine (dispatcher, rtl/dispatcher/atari_video.sv) renders the playfield and motion objects into
// block 13 (render-ahead ring, slot = display line & 7; no alpha on this board):
//   block 13 {0, slot, x}: playfield {0, colour3, pen4} (opaque, all 336 pixels)
//   block 13 {1, slot, x}: motion objects {priority, colour3, pen4}, pen 0 = none (cleared by the display as it reads)
// Per line: the 42 playfield tiles (column c, row y / 8: word row * 64 + c), then MO entries 0-63 (each entry's 4
// words from the split tables), drawn in order, last wins. Tile cache requests (k_pk8, stride 8): a playfield tile
// is 32 bytes (row r = bytes 4r..4r+3), one request = the whole tile; an MO tile is 16 x 8 = 64 bytes (row r = 8
// bytes, left half first), one request = rows (r & 4)..+3 of both halves (k_mo16: half = MO column m_tx).
// MO entry: w0 code [11:0], w1 y [15:7] / height - 1 [3:0], w3 x [15:7] / priority [3] / colour [2:0]; the entry
// covers line y iff d = (y + Y + 8h) & 511 < 8h (d = line within the object); tile code (w0 + d / 8) mod 3072.
wire [15:0] pfq    = {pr_o[3].b_q, pr_o[4].b_q};
wire [15:0] mw0    = ve_o.w0, mw1 = ve_o.w1, mw3 = ve_o.w3;
wire  [4:0] m_h    = {1'b0, mw1[3:0]} + 5'd1;
wire  [8:0] m_d    = {1'b0, ve_o.gy} + mw1[15:7] + {1'b0, m_h, 3'b000};
wire [12:0] m_c0   = {1'b0, mw0[11:0]} + {9'd0, m_d[6:3]};
wire [12:0] m_c    = m_c0 >= 13'd3072 ? m_c0 - 13'd3072 : m_c0;          // 3072 MO tiles: codes wrap
wire [13:0] pf_c   = {1'b0, pfq[12:0]} + {1'b0, pfq[12] && pf_bank, 12'd0};

always_comb begin
    ve_i            = '0;
    ve_i.en         = ee_done;
    ve_i.vc         = vc;
    ve_i.line_start = line_start;
    ve_i.k_pf42     = 1'b1;
    ve_i.k_packed   = 1'b1;
    ve_i.k_pk8      = 1'b1;
    ve_i.k_mo16     = 1'b1;
    ve_i.k_pkinv    = 1'b1;
    ve_i.pf_nohf    = 1'b1;
    ve_i.k_wait     = 1'b1;
    ve_i.pf_tk_a    = tiles_base + {3'd0, pf_c, 5'd0};
    ve_i.pf_tk_s    = 20'd8;
    ve_i.pf_attr    = {1'b0, ve_o.pfw[15:13], 4'd0};
    ve_i.t_tk_a     = obj_base + {4'd0, ve_o.t_code[11:0], ve_o.t_row[2], 5'd0};
    ve_i.t_tk_s     = 20'd8;
    ve_i.m_vis      = m_d < {1'b0, m_h, 3'b000};
    ve_i.m_r        = m_d[2:0];
    ve_i.m_code     = {3'd0, m_c[11:0]};
    ve_i.m_w        = 3'd1;
    ve_i.m_x9       = mw3[15:7];
    ve_i.m_attr     = {mw3[3], mw3[2:0], 4'd0};
    ve_i.m_link     = {4'd0, ve_o.mo_l[5:0] + 6'd1};
end
assign tk_dsc_en   = 1'b0;
assign tk_dsc_base = 22'd0;

/////////////////////////////  Display  /////////////////////////////

// per pixel (ph): 0 playfield address, 1 MO address, 2 playfield data, 3 MO data -> merge -> palette address (MO
// entry cleared), 5 RGB out. Merge: MO pixel if its priority bit is set or the playfield pen bit 3 is clear.
// Palette entry = {block 9, block 10} (bytes 2n / 2n + 1 of the 8-bit palette RAM, big endian): IRGB_1555, each
// component 6 bits {C5, I} -> 8 bits {C5, I, C5[4:3]}.
logic [8:0] lb_rx;
logic       lb_mo;
logic [7:0] pf8;
logic [7:0] pal_a;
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
            pal_a  <= (mo_v && (mo8[7] || !pf8[3])) ? {1'b1, mo8[6:0]} : {1'b0, pf8[6:0]};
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
    // 0: EEPROM 2816 2 KB (low byte lane; FD0000-FD1FFF mirrors it)
    pr_i[0].a_addr = {5'd0, ee_fill ? ee_i[10:0] : ma[11:1]};
    pr_i[0].a_d    = ee_fill ? 8'hFF : md[7:0];
    pr_i[0].a_we   = ee_fill ? 1'b1 : (m_we && m_reg == R_EE);
    // 1 / 2: program word cache data (hi / lo) at ma[15:1]; 16: its line tags at ma[15:3] (cleared after reset)
    pr_i[1].a_addr  = {1'b0, ma[15:1]};  pr_i[1].a_d  = pc_d[15:8];  pr_i[1].a_we  = pc_we;
    pr_i[2].a_addr  = {1'b0, ma[15:1]};  pr_i[2].a_d  = pc_d[7:0];   pr_i[2].a_we  = pc_we;
    pr_i[16].a_addr = {3'd0, ee_done ? ma[15:3] : ee_i};
    pr_i[16].a_d    = ee_done ? pc_t : 8'h00;
    pr_i[16].a_we   = ee_done ? pc_we : 1'b1;
    // 3 / 4: playfield 64 x 32 (row * 64 + column); B = video engine
    pr_i[3].a_addr = {5'd0, ma[11:1]};  pr_i[3].a_d = md[15:8];  pr_i[3].a_we = m_we_hi && m_reg == R_PF;
    pr_i[4].a_addr = {5'd0, ma[11:1]};  pr_i[4].a_d = md[7:0];   pr_i[4].a_we = m_we_lo && m_reg == R_PF;
    pr_i[3].b_addr = {5'd0, ve_o.pf_row[4:0], ve_o.pf_col};
    pr_i[4].b_addr = {5'd0, ve_o.pf_row[4:0], ve_o.pf_col};
    // 5 / 6: motion objects, 4 tables of 64 words (word k of entry e at k * 64 + e); B = video engine
    pr_i[5].a_addr = {8'd0, ma[8:1]};  pr_i[5].a_d = md[15:8];  pr_i[5].a_we = m_we_hi && m_reg == R_MO;
    pr_i[6].a_addr = {8'd0, ma[8:1]};  pr_i[6].a_d = md[7:0];   pr_i[6].a_we = m_we_lo && m_reg == R_MO;
    pr_i[5].b_addr = {8'd0, ve_o.mo_w, ve_o.mo_l[5:0]};
    pr_i[6].b_addr = {8'd0, ve_o.mo_w, ve_o.mo_l[5:0]};
    // 9 / 10: palette, 8-bit RAM on the high byte lane: byte k = word ma[9:1]; entry k / 2, block 9 = even byte
    // (entry high byte), block 10 = odd byte; B = display
    pr_i[9].a_addr  = {8'd0, ma[9:2]};  pr_i[9].a_d  = md[15:8];  pr_i[9].a_we  = m_we_hi && m_reg == R_PAL && !ma[1];
    pr_i[10].a_addr = {8'd0, ma[9:2]};  pr_i[10].a_d = md[15:8];  pr_i[10].a_we = m_we_hi && m_reg == R_PAL && ma[1];
    pr_i[9].b_addr  = {8'd0, pal_a};
    pr_i[10].b_addr = {8'd0, pal_a};
    // 11 / 12: RAM FFF200-FFFFFF (word offset 0x100-0x7FF of FFF000)
    pr_i[11].a_addr = {5'd0, ma[11:1]};  pr_i[11].a_d = md[15:8];  pr_i[11].a_we = m_we_hi && m_reg == R_RAM;
    pr_i[12].a_addr = {5'd0, ma[11:1]};  pr_i[12].a_d = md[7:0];   pr_i[12].a_we = m_we_lo && m_reg == R_RAM;
    // 13: playfield + MO line buffers {layer, slot, x}; A = video engine draw stage, B = display (clears MO entries)
    pr_i[13].a_addr = {3'd0, ve_o.lb_a[9], ve_o.slot, ve_o.lb_a[8:0]};  pr_i[13].a_d = ve_o.lb_d;  pr_i[13].a_we = ve_o.lb_we;
    pr_i[13].b_addr = {3'd0, lb_mo, vc[2:0], lb_rx};          pr_i[13].b_d = 8'd0;  pr_i[13].b_we = mo_clr;
    // 15: 6502 RAM 8 KB
    pr_i[15].a_addr = {3'd0, sa[12:0]};  pr_i[15].a_d = t65_0_o.dout;  pr_i[15].a_we = s_ram_we;
end

/* verilator lint_off UNUSED */
wire unused = ^{game_cfg, in_ports, analog, m68k_0_o, pr_o, mw1[6:4], mw3[6:4], ve_o, t65_0_o.sync, ym2151_0_o.ct1,
                ym2151_0_o.ct2, ym2151_0_o.irq_n, m_c[12]};
/* verilator lint_on UNUSED */

endmodule
