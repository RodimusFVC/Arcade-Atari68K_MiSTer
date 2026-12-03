//============================================================================
//  vindictr_board.sv - Atari Vindicators board on the Atari68K pools
//  Copyright (C) 2026 Rodimus
//  Based on MAME atari/vindictr.cpp, atari/atarimo.cpp and atari/atarijsa.cpp (Aaron Giles, BSD-3-Clause)
//
//  Boards never instantiate a CPU, sound chip, ROM store or board RAM: this board drives the pool ports
//  (rtl/atari68k_dispatcher.sv, Pool contract in Claude/atari68k_core_2026-11-22.md).
//
//  Clock: clock set 0 = 42.954545 MHz = 3 x 14.318181 MHz. ph = clk / 6: 68010 7.16 MHz (cen_p ph 0, cen_n ph 3),
//  pixel 7.16 MHz; clk / 24 = 1.79 MHz (6502 cycle minimum, POKEY), clk / 12 = 3.58 MHz (YM2151). Raster 456 x 262,
//  visible 336 x 240.
//  One 68010; IRQ4 = the scanline interrupt (/VIRQ command in the alpha RAM, acknowledged at 360000), IRQ6 = JSA
//  response pending; both autovectored. EEPROM 2804 at 0E0000 (unlock 1F0000, locks after a write; a read while
//  unlocked returns the open bus 0xFF). Sound: JSA I with POKEY (YM2151 + POKEY; the TMS5220C is not fitted), stereo.
//  Video: playfield 64 x 64 (8 x 8 tiles from the shared sprite / playfield ROMs, 8 tile banks), Atari motion objects
//  (linked, 8-line SLIP bands), alpha 64 x 32; palette 2048 x {intensity 4, R 4, G 4, B 4} with 8 intensity steps.
//  Pools used:
//    m68k_0           68010 main; autovector IRQ4 / IRQ6
//    t65_0, ym2151_0, pokey_0   JSA I sound board
//    ROM cache        banks 0 / 1 main hi / lo (program word cache misses), 2 6502; one board arbiter (main first)
//    gfx window       alpha chars at window 0x0000
//    tile cache       playfield + MO tiles ("obj" role = the sprites_pf region, 4 planes a quarter region apart)
//    RAM blocks       0 EEPROM 2804, 1/2 + 13 program word cache (data hi / lo, line tags), 3/4 playfield, 5/6 motion
//                     objects, 7/8 alpha + SLIP, 9/10 palette, 11/12 RAM 3F5000, 15 6502 RAM, 16 PF + MO line buffers,
//                     17 alpha line buffers, 18 {stain, MO priority} line buffers; 14 unused
//  Bus timing (as the Klax board): writes end at once, RAM / IO reads after 3 clocks, program reads through a 64 KB
//  direct-mapped word cache (line = 4 words, valid bit per word) on the 384 KB program ROM.
//  Per-band video parameters: the alpha RAM words of columns 42-63 carry commands ((data >> 9) & 7: 2 playfield tile
//  bank, 3 playfield x scroll, 4 MO x scroll, 6 scanline interrupt, 7 playfield / MO y scroll as data - line); row r is
//  read at line 8 (r + 1) (row 29 at line 240, row 30 at line 0 and 248), the values hold until changed.
//============================================================================

module vindictr_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    input  logic [255:0] game_cfg,
    output logic        ce_pix,

    input  logic [47:0] in_ports,          // 260000 hi / 260010 lo / 260010 hi / JSAI / 260020 hi (gen_mra)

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

    output logic         tk_dsc_en,        // tile cache: no address scramble on this board
    output logic  [21:0] tk_dsc_base,

    output atari_video_pkg::ve_i_t         ve_i,       // shared video engine (dispatcher): timing, knobs, glue
    input  atari_video_pkg::ve_o_t         ve_o,
    input  logic [10:0] ve_al_rb,          // engine's alpha RAM port B address
    input  logic  [3:0] ve_st_d,           // engine's stain pass write data

    output chip_pool_pkg::t65_i_t          t65_0_i,
    input  chip_pool_pkg::t65_o_t          t65_0_o,
    output chip_pool_pkg::ym2151_i_t         ym2151_0_i,
    input  chip_pool_pkg::ym2151_o_t         ym2151_0_o,
    output chip_pool_pkg::pokey_i_t        pokey_0_i,
    input  chip_pool_pkg::pokey_o_t        pokey_0_o,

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
wire ce_179 = run && div24 == 5'd0;
wire ce_358 = run && (div24 == 5'd0 || div24 == 5'd12);
assign m68k_0_cen_p = run && ph == 3'd0;
assign m68k_0_cen_n = run && ph == 3'd3;

/////////////////////////////  Reset-time init  /////////////////////////////

// After reset: EEPROM (block 0, 512 B) filled with 0xFF (a blank 2804) unless a saved NVRAM was loaded, and the program
// word cache tags (block 13, 8K lines) cleared; CPU held until done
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

/////////////////////////////  68010 address decode  /////////////////////////////

// Address bits 23-22 are not decoded. 000000-05FFFF ROM, 0E0000-0E03FF EEPROM (low byte), 1F0000-1FFFFF EEPROM unlock,
// 260000 / 260010 / 260020 inputs, 260031 JSA response, 2E0000 watchdog, 360000 IRQ4 acknowledge, 360010 (no effect),
// 360020 sound reset, 360031 JSA command, 3E0000-3E0FFF palette, 3F0000-3F7FFF (mirrored at 3F8000): 3F0000 playfield,
// 3F2000 MO, 3F4000 alpha (3F4F80 SLIP), 3F5000-3F7FFF RAM. Other reads give 0xFFFF.
localparam [3:0] R_NONE = 4'd0, R_ROM = 4'd1, R_EE = 4'd2, R_UNL = 4'd3, R_IN = 4'd4, R_CTL = 4'd5, R_PAL = 4'd6,
                 R_PF = 4'd7, R_MO = 4'd8, R_AL = 4'd9, R_RAM = 4'd10;
function automatic [3:0] decode(input [21:1] a);
    decode = R_NONE;
    if (a[21:19] == 3'd0 && a[18:17] != 2'b11)  decode = R_ROM;     // 000000-05FFFF
    else if (a[21:10] == 12'h380)              decode = R_EE;      // 0E0000-0E03FF
    else if (a[21:16] == 6'h1F)                decode = R_UNL;
    else if (a[21:6] == 16'h9800)              decode = R_IN;      // 260000-26003F
    else if (a[21:6] == 16'hD800)              decode = R_CTL;     // 360000-36003F
    else if (a[21:12] == 10'h3E0)              decode = R_PAL;     // 3E0000-3E0FFF
    else if (a[21:16] == 6'h3F)
        case (a[14:12])
            3'd0, 3'd1: decode = R_PF;
            3'd2, 3'd3: decode = R_MO;
            3'd4:       decode = R_AL;
            default:    decode = R_RAM;                                // 3F5000-3F7FFF
        endcase
endfunction

wire [21:0] mhi_base = {game_cfg[17:8], 12'h000};        // maincpu_hi page (game_cfg bytes 1-2)
wire [21:0] mlo_base = {game_cfg[33:24], 12'h000};       // maincpu_lo (bytes 3-4)
wire [21:0] snd_base = {game_cfg[81:72], 12'h000};       // snd (bytes 9-10)
wire [21:0] obj_base = {game_cfg[161:152], 12'h000};     // obj (bytes 19-20): sprites_pf

/////////////////////////////  Main CPU bus  /////////////////////////////

wire [23:1] ma   = m68k_0_o.a[23:1];
wire        m_as = !m68k_0_o.as_n;
wire        m_ds = !m68k_0_o.uds_n || !m68k_0_o.lds_n;
wire        m_rw = m68k_0_o.rw;
wire [15:0] md   = m68k_0_o.d[15:0];
wire        m_iack = m68k_0_o.fc == 3'b111;
wire  [3:0] m_reg  = decode(ma[21:1]);

logic        irq4;
logic        m2s_ready, s2m_ready;                       // JSA command (main -> 6502) / response (6502 -> main)
logic  [7:0] m2s_data, s2m_data;
logic        ee_unl;                                     // EEPROM /OE high: writes allowed, reads give the open bus
logic        m_ev_ack, m_ev_unlock, m_ev_eewr, m_ev_sndrst, m_ev_cmd, m_ev_resp_rd;
logic  [7:0] m_ev_d;

// 260010 low byte: VBLANK (active low), service, JSA response / command buffers full (active low), bit 4 = 1, bits 7:5
// unused (1)
wire [7:0] in_260010_lo = {in_ports[15:13], 1'b1, ~m2s_ready, ~s2m_ready, in_ports[9], ~vblank};

localparam [2:0] B_IDLE = 3'd0, B_ROMHI = 3'd1, B_ROMGAP = 3'd2, B_ROMLO = 3'd3, B_RAM = 3'd4, B_RAM2 = 3'd5,
                 B_PC = 3'd6, B_DONE = 3'd7;
logic  [2:0] mbst = B_IDLE;
logic [15:0] mrd;
logic        m_we;                                       // pool write, the clock after the write was seen
logic        m_req, m_ack;
logic  [2:0] m_bank;
logic [21:0] m_a;
logic  [7:0] arb_d;

// program word cache (blocks 1 / 2 data at ma[15:1], block 13 tag at ma[15:3] = {valid word 3..0, ma[18:16]}), read at
// the CPU address every clock; pc_we writes the filled word + updated tag
logic        pc_we;
logic [15:0] pc_d;
logic  [7:0] pc_t;
wire   [7:0] pc_tq  = pr_o[13].a_q;
wire   [3:0] pc_wb  = 4'd1 << ma[2:1];
wire         pc_hit = pc_tq[2:0] == ma[18:16] && |(pc_tq[6:3] & pc_wb);

always_ff @(posedge clk) begin
    m_we  <= 1'b0;
    pc_we <= 1'b0;
    {m_ev_ack, m_ev_unlock, m_ev_eewr, m_ev_sndrst, m_ev_cmd, m_ev_resp_rd} <= 6'd0;
    if (cpu_rst) begin
        mbst  <= B_IDLE;
        m_req <= 1'b0;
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
                        if (m_reg == R_CTL)
                            case (ma[5:1])
                                5'b00000: m_ev_ack <= 1'b1;                                  // 360000
                                5'b10000: m_ev_sndrst <= 1'b1;                               // 360020
                                5'b11000: if (!m68k_0_o.lds_n) begin m_ev_cmd <= 1'b1; m_ev_d <= md[7:0]; end   // 360031
                                default: ;
                            endcase
                    end
                    else if (m_reg == R_IN && ma[5:1] == 5'b11000) m_ev_resp_rd <= 1'b1;    // 260031
                    mbst <= m_rw ? B_RAM : B_DONE;                   // a write ends at once (the pool write follows)
                end
            end
        B_PC:
            if (pc_hit) begin
                mrd  <= {pr_o[1].a_q, pr_o[2].a_q};
                mbst <= B_DONE;
            end
            else begin
                m_bank <= 3'd0;
                m_a    <= mhi_base + {4'd0, ma[18:1]};
                m_req  <= 1'b1;
                pc_t   <= pc_tq[2:0] == ma[18:16] ? (pc_tq | {1'b0, pc_wb, 3'b000}) : {1'b0, pc_wb, ma[18:16]};
                mbst   <= B_ROMHI;
            end
        B_ROMHI:
            if (m_ack) begin
                mrd[15:8] <= arb_d;
                m_req     <= 1'b0;
                mbst      <= B_ROMGAP;
            end
        B_ROMGAP: begin
            m_bank <= 3'd1;
            m_a    <= mlo_base + {4'd0, ma[18:1]};
            m_req  <= 1'b1;
            mbst   <= B_ROMLO;
        end
        B_ROMLO:
            if (m_ack) begin
                mrd[7:0] <= arb_d;
                m_req    <= 1'b0;
                pc_we    <= 1'b1;                                    // fill the word cache
                pc_d     <= {mrd[15:8], arb_d};
                mbst     <= B_DONE;
            end
        B_RAM: mbst <= B_RAM2;
        B_RAM2: begin
            case (m_reg)
                R_EE:  mrd <= {8'hFF, ee_unl ? 8'hFF : pr_o[0].a_q};
                R_IN:
                    case (ma[5:4])
                        2'd0: mrd <= {in_ports[7:0], 8'hFF};
                        2'd1: mrd <= {in_ports[23:16], in_260010_lo};
                        2'd2: mrd <= {in_ports[39:32], 8'hFF};
                        default: mrd <= ma[3:1] == 3'd0 ? {8'hFF, s2m_data} : 16'hFFFF;
                    endcase
                R_PAL: mrd <= {pr_o[9].a_q, pr_o[10].a_q};
                R_PF:  mrd <= {pr_o[3].a_q, pr_o[4].a_q};
                R_MO:  mrd <= {pr_o[5].a_q, pr_o[6].a_q};
                R_AL:  mrd <= {pr_o[7].a_q, pr_o[8].a_q};
                R_RAM: mrd <= {pr_o[11].a_q, pr_o[12].a_q};
                default: mrd <= 16'hFFFF;
            endcase
            mbst <= B_DONE;
        end
        // end of access = data strobes released (not AS): TAS holds AS low across its read and write
        B_DONE: if (!m_as || !m_ds) mbst <= B_IDLE;
        default: mbst <= B_IDLE;
    endcase
end

wire [2:0] m_ipl = s2m_ready ? 3'd6 : irq4 ? 3'd4 : 3'd0;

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
    m68k_0_i.ipl_n   = ~m_ipl;
    m68k_0_i.br_n    = 1'b1;
    m68k_0_i.bgack_n = 1'b1;
    m68k_0_i.mode    = 1'b0;
end

/////////////////////////////  Per-band video parameters  /////////////////////////////

// The video parameters of a band (8 lines) are the commands of the alpha rows read up to its first line. Walk positions
// p = 0..30 in game order: p = 0 is row 30 (read at line 0), p = 1..30 are rows 0..29 (read at line 8p; row 29 at line
// 240, where the y scroll's line count restarts at 0). The parameters of band b = the last command of each kind over
// all 31 positions in the circular order b + 1, ..., 30, 0, ..., b (a kind that no row sets keeps its last value).
// Before the video engine starts the first line of a band (ve_o.nx_gy), the walker reads the 31 x 22 command words
// through alpha port A (the CPU has priority) and holds the engine (ve_i.en) until done; the engine latches the
// result at the line start (k_lpar). Every walk also refreshes the scanline interrupt bits: virq[p] = position p's row
// holds a /VIRQ command; IRQ4 is raised at line 8p (and at line 248 for row 30).
wire        cpu_al = m_as && m_reg == R_AL;              // the CPU owns alpha port A this clock
wire  [4:0] nb     = ve_o.nx_gy[7:3];
logic        wk_run, wk_iss, wk_v, wk_ld, wk_rv;
logic  [4:0] wk_band = 5'd31;
logic  [4:0] wk_p, wk_c, wk_n, wk_pd, wk_cd;
logic  [2:0] r_bank;
logic  [8:0] r_pfx, r_mox, r_ysc;
logic [30:0] virq;
wire  [4:0] wk_row = wk_p == 5'd0 ? 5'd30 : wk_p - 5'd1;
wire [10:0] wk_a   = {wk_row, 6'd42 + {1'b0, wk_c}};
wire [15:0] wd     = {pr_o[7].a_q, pr_o[8].a_q};
wire  [8:0] wk_s   = wk_pd == 5'd30 ? 9'd0 : {1'b0, wk_pd, 3'b000};     // line of the row's read (y scroll origin)
wire        wk_ok  = !wk_run && wk_band == nb;            // parameters of the next line's band are valid

always_ff @(posedge clk) begin
    wk_v <= wk_iss && !cpu_al;
    if (cpu_rst) begin
        wk_run  <= 1'b0;
        wk_iss  <= 1'b0;
        wk_v    <= 1'b0;
        wk_band <= 5'd31;
        r_bank  <= 3'd0;
        r_pfx   <= 9'd0;
        r_mox   <= 9'd0;
        r_ysc   <= 9'd0;
        virq    <= 31'd0;
    end
    else begin
        // issue: one read per clock while port A is free
        if (!wk_run) begin
            if (wk_band != nb) begin
                wk_run  <= 1'b1;
                wk_iss  <= 1'b1;
                wk_band <= nb;
                wk_p    <= nb == 5'd30 ? 5'd0 : nb + 5'd1;
                wk_c    <= 5'd0;
                wk_n    <= 5'd30;
                wk_rv   <= 1'b0;
            end
        end
        else if (wk_iss && !cpu_al) begin
            wk_pd <= wk_p;
            wk_cd <= wk_c;
            wk_ld <= wk_n == 5'd0 && wk_c == 5'd21;
            if (wk_c == 5'd21) begin
                wk_c <= 5'd0;
                wk_p <= wk_p == 5'd30 ? 5'd0 : wk_p + 5'd1;
                wk_n <= wk_n - 5'd1;
                if (wk_n == 5'd0) wk_iss <= 1'b0;
            end
            else wk_c <= wk_c + 5'd1;
        end
        // data: the word read last clock
        if (wk_v) begin
            case (wd[11:9])
                3'd2: r_bank <= wd[2:0];                                   // /PFB playfield tile bank
                3'd3: r_pfx  <= wd[8:0];                                   // /PFHSLD playfield x scroll
                3'd4: r_mox  <= wd[8:0];                                   // /MOHS MO x scroll
                3'd7: r_ysc  <= wd[8:0] - wk_s;                            // /PFVS y scroll (counter loaded at that line)
                default: ;
            endcase
            if (wk_cd == 5'd21) begin
                virq[wk_pd] <= wk_rv || wd[11:9] == 3'd6;
                wk_rv       <= 1'b0;
            end
            else if (wd[11:9] == 3'd6) wk_rv <= 1'b1;                     // /VIRQ
            if (wk_ld) wk_run <= 1'b0;
        end
    end
end

/////////////////////////////  Interrupts, EEPROM lock, JSA latches  /////////////////////////////

logic        snd_reset_pulse;                            // stretched: the 6502 only samples reset on its enable
logic  [5:0] snd_rst_cnt;
logic        s_ev_cmd_rd, s_ev_resp_wr;
logic  [7:0] s_ev_d;

wire virq_now = vc < 9'd248 ? (vc[2:0] == 3'd0 && virq[vc[7:3]]) : (vc == 9'd248 && virq[0]);

always_ff @(posedge clk) begin
    if (snd_rst_cnt != 6'd0) snd_rst_cnt <= snd_rst_cnt - 6'd1;
    snd_reset_pulse <= snd_rst_cnt != 6'd0;
    if (cpu_rst) begin
        irq4      <= 1'b0;
        m2s_ready <= 1'b0;
        s2m_ready <= 1'b0;
        ee_unl    <= 1'b0;
    end
    else begin
        if (ph == 3'd0 && hc == 9'd0 && virq_now) irq4 <= 1'b1;
        if (m_ev_ack) irq4 <= 1'b0;
        if (m_ev_unlock) ee_unl <= 1'b1;
        if (m_ev_eewr) ee_unl <= 1'b0;                     // 2804: locks after a write
        if (m_ev_cmd) begin m2s_data <= m_ev_d; m2s_ready <= 1'b1; end
        if (s_ev_cmd_rd) m2s_ready <= 1'b0;
        if (s_ev_resp_wr) begin s2m_data <= s_ev_d; s2m_ready <= 1'b1; end
        if (m_ev_resp_rd) s2m_ready <= 1'b0;
        if (m_ev_sndrst) begin                            // sound reset: 64-clock pulse to the 6502, clear the response
            snd_rst_cnt <= 6'd63;
            s2m_ready   <= 1'b0;
        end
    end
end

/////////////////////////////  JSA I sound board (6502)  /////////////////////////////

// 0000-1FFF RAM, 2000-2001 YM2151, 2800 (mirror 01F9): 2802 command read, 2804 RDIO, 2806 IRQ acknowledge; 2A00 (mirror
// 01F9): 2A00 TMS data (not fitted), 2A02 response write, 2A04 WRIO, 2A06 MIX; 2C00-2FFF POKEY; 3000-3FFF bank; 4000-FFFF ROM.
wire        snd_rst = cpu_rst | snd_reset_pulse;
wire [15:0] sa  = t65_0_o.a;
wire        srw = t65_0_o.rw;
wire        s_ram  = sa[15:13] == 3'd0;
wire        s_ym   = sa[15:11] == 5'b00100 && !sa[10];   // 2000-23FF (2000 / 2001)
wire        s_io0  = sa[15:9] == 7'b0010100;             // 2800-29FF
wire        s_io1  = sa[15:9] == 7'b0010101;             // 2A00-2BFF
wire        s_pk   = sa[15:10] == 6'b001011;             // 2C00-2FFF
wire        s_bank = sa[15:12] == 4'h3;
wire        s_rom  = sa[15:14] != 2'b00;

logic  [4:0] s_cnt;
logic        s_have, s_req, s_ack, s_en;
logic  [7:0] s_di, s_q;
logic  [7:0] wrio;                                       // 7:6 bank, 5:4 coin counters, 0 YM /reset
logic  [7:0] mix;                                        // 7:6 TMS vol, 5:4 POKEY vol, 3:1 YM vol, 0 LPF
logic        ym_wr;
logic        pk_wpend;
logic  [3:0] pk_wa;
logic  [7:0] pk_wd;
logic        timed_int;
logic [17:0] tint_cnt;
logic        s_ev_irq_ack;

// RDIO: 7 self test (0: the test line is inverted twice), 6 command pending (active low), 5 response full, 4 TMS ready
// (not fitted: 0), 3 unused (0), 2:0 coins
wire [7:0] s_rdio = {1'b0, ~m2s_ready, s2m_ready, 2'b00, in_ports[26:24]};
wire [7:0] s_io_d = s_ym ? ym2151_0_o.dout
                  : s_io0 ? (sa[2:1] == 2'd1 ? m2s_data : sa[2:1] == 2'd2 ? s_rdio : 8'h00)
                  : s_pk ? pokey_0_o.dout
                  : 8'hFF;
wire s_romread = srw && (s_rom || s_bank);
wire [21:0] s_rom_a = snd_base + (s_bank ? {8'd0, wrio[7:6], sa[11:0]} : {6'd0, sa});

always_ff @(posedge clk) begin
    s_en         <= 1'b0;
    ym_wr        <= 1'b0;
    s_ev_cmd_rd  <= 1'b0;
    s_ev_resp_wr <= 1'b0;
    s_ev_irq_ack <= 1'b0;
    if (ce_179) pk_wpend <= 1'b0;                        // a pending POKEY write is taken on this POKEY clock
    if (cpu_rst) begin
        wrio <= 8'd0;
        mix  <= 8'hFE;                                   // power-on: YM 7/7, TMS 3/3, POKEY 3/3
    end
    if (s_cnt != 5'd31) s_cnt <= s_cnt + 5'd1;
    if (snd_rst) begin
        s_req    <= 1'b0;
        s_have   <= 1'b1;
        pk_wpend <= 1'b0;
        if (s_cnt >= 5'd23 && run) begin s_en <= 1'b1; s_cnt <= 5'd0; end
    end
    else begin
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
        if (s_cnt >= 5'd23 && s_have && !s_req && run) begin
            s_en  <= 1'b1;
            s_cnt <= 5'd0;
            if (srw) begin
                if (s_io0 && sa[2:1] == 2'd1) s_ev_cmd_rd  <= 1'b1;
                if (s_io0 && sa[2:1] == 2'd3) s_ev_irq_ack <= 1'b1;
            end
            else begin
                if (s_ym) ym_wr <= 1'b1;
                if (s_io0 && sa[2:1] == 2'd3) s_ev_irq_ack <= 1'b1;
                if (s_pk) begin pk_wpend <= 1'b1; pk_wa <= sa[3:0]; pk_wd <= t65_0_o.dout; end
                if (s_io1)
                    case (sa[2:1])
                        2'd1: begin s_ev_resp_wr <= 1'b1; s_ev_d <= t65_0_o.dout; end
                        2'd2: wrio <= t65_0_o.dout;
                        2'd3: mix  <= t65_0_o.dout;
                        default: ;                                    // 2A00: TMS5220C data (not fitted)
                    endcase
            end
        end
    end
end

wire s_ram_we = s_en && !snd_rst && !srw && s_ram;

// timed IRQ: 3.579545 MHz / 4 / 16 / 16 / 14 = clk / 172032; ORed with the YM2151 IRQ; acknowledged at 2806
always_ff @(posedge clk) begin
    if (snd_rst) begin
        timed_int <= 1'b0;
        tint_cnt  <= 18'd0;
    end
    else begin
        if (run) tint_cnt <= tint_cnt == 18'd172031 ? 18'd0 : tint_cnt + 18'd1;
        if (run && tint_cnt == 18'd172031) timed_int <= 1'b1;
        if (s_ev_irq_ack) timed_int <= 1'b0;
    end
end

always_comb begin
    t65_0_i        = '0;
    t65_0_i.res_n  = ~snd_rst;
    t65_0_i.enable = s_en;
    t65_0_i.rdy    = 1'b1;
    t65_0_i.irq_n  = ~(timed_int || !ym2151_0_o.irq_n);
    t65_0_i.nmi_n  = ~m2s_ready;
    t65_0_i.di     = s_di;
end

/////////////////////////////  ROM cache arbiter  /////////////////////////////

// 68010 first, then the 6502; a grant runs one cache read, then a clock with rc_req low
logic [1:0] arb;                                         // 0 idle, 1 main, 2 sound, 3 gap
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
    ym2151_0_i.ic_n   = wrio[0];         // /IC (YM2151 reset, low = reset): writes ignored while low

    pokey_0_i         = '0;
    pokey_0_i.reset_n = ~cpu_rst;
    pokey_0_i.ce      = ce_179;
    pokey_0_i.wr_en   = pk_wpend;
    pokey_0_i.addr    = pk_wpend ? pk_wa : sa[3:0];
    pokey_0_i.din     = pk_wd;
end

// Stereo (JSA outputs 0 / 1 to the left / right speaker at 1.0): YM2151 0.60 x (mix[3:1] / 7) per side; POKEY 0.40 x
// (mix[5:4] / 3) x CT1 on both sides, its output = min(channel volume sum x 744, 32767) (linear, 4 channels).
// Coefficients / 4096: 0.6 / 7 = 351 per YM step, 0.4 / 3 = 546 per POKEY step; shifted adds, no multiplier.
wire  [5:0] pk_sum = {2'd0, pokey_0_o.ch0} + {2'd0, pokey_0_o.ch1} + {2'd0, pokey_0_o.ch2} + {2'd0, pokey_0_o.ch3};
logic signed [31:0] ym_l, ym_r, pk_m;
always_ff @(posedge clk) begin
    ym_l <= k351(gain3(ym2151_0_o.left,  mix[3:1]));
    ym_r <= k351(gain3(ym2151_0_o.right, mix[3:1]));
    pk_m <= ym2151_0_o.ct1 ? kpk(pklin(pk_sum), mix[5:4]) : 32'sd0;
    audio_l <= sat16((ym_l + pk_m) >>> 12);
    audio_r <= sat16((ym_r + pk_m) >>> 12);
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

// x * 351 = x * (256 + 64 + 32 - 1)
function automatic signed [31:0] k351(input signed [18:0] v);
    logic signed [28:0] x, p;
    x = $signed({{10{v[18]}}, v});
    p = (x <<< 8) + (x <<< 6) + (x <<< 5) - x;
    k351 = $signed({{3{p[28]}}, p});
endfunction

// POKEY linear output: sum x 744 (512 + 128 + 64 + 32 + 8), clipped at 32767
function automatic [14:0] pklin(input [5:0] s);
    logic [15:0] p;
    p = ({10'd0, s} << 9) + ({10'd0, s} << 7) + ({10'd0, s} << 6) + ({10'd0, s} << 5) + ({10'd0, s} << 3);
    pklin = p[15] ? 15'h7FFF : p[14:0];
endfunction

// POKEY: level x 2-bit gain x 546 (512 + 32 + 2)
function automatic signed [31:0] kpk(input [14:0] v, input [1:0] g);
    logic [27:0] x, p;
    x = (g[0] ? {13'd0, v} : 28'd0) + (g[1] ? {12'd0, v, 1'b0} : 28'd0);
    p = (x << 9) + (x << 5) + (x << 1);                  // at most 98301 x 546 < 2^26
    kpk = $signed({4'd0, p});
endfunction

/////////////////////////////  Video engine glue  /////////////////////////////

// The shared video engine (dispatcher, rtl/dispatcher/atari_video.sv) renders the playfield, motion objects and alpha
// into the line buffers (render-ahead ring, slot = display line & 7):
//   block 16 {0, slot, x}: playfield {colour3, 0, pen4} (palette 0x200 + entry; opaque, all 336 pixels)
//   block 16 {1, slot, x}: motion objects {colour4, pen4} (palette 0x100 + entry), 0 = none (cleared by the display)
//   block 18 {slot, x}: {stain, motion object priority (3 bits)}
//   block 17 {slot, x}: alpha {colour[5], drawn, colour[3:0], pen2}
// Per line (k_lpar: the band's parameters latched at the line start): SLIP entry of band (y + yscroll) / 8 (alpha word
// 0x7C0 + band), the 43 playfield tiles (64 x 64 map scanned by columns; code = bank * 0x1000 + word[11:0], colour
// word[14:12], hflip word[15]), then the band's MO list, last wins. MO entry = 4 consecutive words: w0 code, w1 x [15:7]
// / priority [6:4] / colour [3:0], w2 y [15:7] / hflip [6] / width - 1 [5:3] / height - 1 [2:0], w3 link [9:0]. Tile
// planes a quarter of the region apart, quarter 0 = pen bit 3; graphics bytes inverted. Then the stain pass (as the
// Escape board): a special MO pixel (priority bit 2) with pen bit 1 stains every pixel to its right, until the pixel
// after a special pixel with pen bit 2.

// tile row r of a motion object x its width in tiles (w + 1), as shifted adds: at most 15 x 8 = 120
function automatic [6:0] rowk(input [3:0] r, input [2:0] w);
    logic [6:0] k;
    k = {4'd0, w} + 7'd1;
    rowk = (r[0] ? k : 7'd0) + (r[1] ? {k[5:0], 1'b0} : 7'd0) + (r[2] ? {k[4:0], 2'b00} : 7'd0)
         + (r[3] ? {k[3:0], 3'b000} : 7'd0);
endfunction

wire [15:0] pfq   = {pr_o[3].b_q, pr_o[4].b_q};
wire [15:0] mw0   = ve_o.w0, mw1 = ve_o.w1, mw2 = ve_o.w2, mw3 = ve_o.w3;
wire  [2:0] bank_c = ve_o.aux_lat[11:9];                 // this line's tile bank / MO x scroll / y scroll
wire  [8:0] mox_c  = ve_o.aux_lat[8:0];
wire  [8:0] ysc_c  = ve_o.yscr_lat;
wire  [3:0] m_h1  = {1'b0, mw2[2:0]} + 4'd1;                         // height in tiles
wire  [8:0] m_row = {1'b0, ve_o.gy} + mw2[15:7] + ysc_c + {2'b00, m_h1, 3'b000};

always_comb begin
    ve_i            = '0;
    ve_i.en         = ee_done && wk_ok;
    ve_i.vc         = vc;
    ve_i.line_start = line_start;
    ve_i.k_alpha    = 1'b1;
    ve_i.k_slip     = 2'd1;
    ve_i.k_stain    = 1'b1;
    ve_i.k_plrev    = 1'b1;
    ve_i.k_lpar     = 1'b1;
    ve_i.xscr       = r_pfx;                                         // next line's band (latched at its start)
    ve_i.yb         = r_ysc;
    ve_i.lp_aux     = {4'd0, r_bank, r_mox};
    ve_i.pf_tk_a    = obj_base + {4'd0, bank_c, pfq[11:0], 3'b000};
    ve_i.pf_tk_s    = 20'h40000;
    ve_i.pf_attr    = {ve_o.pfw[14:12], 5'd0};
    ve_i.t_tk_a     = obj_base + {4'd0, ve_o.t_code + {12'd0, ve_o.m_tx}, 3'b000};
    ve_i.t_tk_s     = 20'h40000;
    ve_i.m_vis      = m_row < {2'b00, m_h1, 3'b000};
    ve_i.m_r        = m_row[2:0];
    ve_i.m_code     = mw0[14:0] + {8'd0, rowk({1'b0, m_row[5:3]}, mw2[5:3])};
    ve_i.m_w        = mw2[5:3];
    ve_i.m_x9       = mw1[15:7] - mox_c;
    ve_i.m_hf       = mw2[6];
    ve_i.m_attr     = {mw1[3:0], 4'd0};
    ve_i.m_pri      = mw1[6:4];
    ve_i.m_link     = mw3[9:0];
    ve_i.a_hi       = ve_o.aw[14];
    ve_i.a_opq      = ve_o.aw[15];
    ve_i.a_col      = ve_o.aw[13:10];
end
assign tk_dsc_en   = 1'b0;
assign tk_dsc_base = 22'd0;
always_comb gw_a0 = {1'b0, ve_o.aw[9:0], ve_o.agy[2:0], ve_o.a_lo};    // alpha char row byte: code * 16 + 2 y (+ 1)

/////////////////////////////  Display  /////////////////////////////

// per pixel (ph): 0 playfield / alpha / priority addresses, 1 MO address, 2 playfield / alpha / priority data,
// 3 MO data -> merge -> palette address + intensity step (MO entry cleared), 5 RGB out.
// Merge: a special MO pixel (priority bit 2) draws nothing; MO pen 1 sets SHADE (palette 0x100 bank of the playfield)
// when its colour is not 0; any other MO pen replaces the playfield. Alpha on top. Then the special pixels: the stain
// bit sets 0x400; a special pixel with pen bit 3 selects intensity step ~colour[3:1].
// Colour: component C of entry {I, R, G, B} at step s: C x z(I + 2 s), z(n) = 0 for n = 0 else n + 2 (4-bit wrap).
logic  [8:0] lb_rx;
logic        lb_mo;
logic  [7:0] pf8, al8;
logic  [2:0] mpri;
logic [10:0] pal_a;
logic  [2:0] pal_s;
logic        mo_clr;
logic        mst;                                    // stain bit of this pixel

wire  [7:0] mo8    = pr_o[16].b_q;
wire        mo_v   = mo8[3:0] != 4'd0;
wire        spec   = mo_v && mpri[2];
wire [10:0] merged = (!mo_v || spec) ? {3'b010, pf8}
                   : mo8[3:0] == 4'd1 ? {2'b01, mo8[7:4] != 4'd0, pf8}
                   : {3'b001, mo8};
wire [10:0] with_al = al8[6] ? {3'b000, al8[7], 1'b0, al8[5:0]} : merged;

wire  [3:0] pz = pr_o[9].b_q[7:4] + {pal_s, 1'b0};
wire  [4:0] pi = pz == 4'd0 ? 5'd0 : {1'b0, pz} + 5'd2;

always_ff @(posedge clk) begin
    ce_pix <= ph == 3'd5;
    mo_clr <= 1'b0;
    case (ph)
        3'd0: begin lb_rx <= crt_flip ? 9'd335 - hc : hc; lb_mo <= 1'b0; end
        3'd1: lb_mo <= 1'b1;
        3'd2: begin pf8 <= pr_o[16].b_q; al8 <= pr_o[17].b_q; mpri <= pr_o[18].b_q[2:0]; mst <= pr_o[18].b_q[3]; end
        3'd3: begin
            pal_a  <= with_al | {mst, 10'd0};
            pal_s  <= (spec && mo8[3]) ? ~mo8[7:5] : 3'd0;
            mo_clr <= !vblank && hc < 9'd336;            // visible only: vblank lines alias slots being rendered ahead
        end
        3'd5: begin
            video_hblank <= hc >= 9'd336;
            video_vblank <= vblank;
            video_hs     <= hc >= hs_at && hc < hs_at + 9'd32;
            video_vs     <= vc >= vs_at && vc < vs_at + 9'd3;
            if (hc >= 9'd336 || vblank) {video_r, video_g, video_b} <= 24'd0;
            else begin
                video_r <= comp(pr_o[9].b_q[3:0], pi);
                video_g <= comp(pr_o[10].b_q[7:4], pi);
                video_b <= comp(pr_o[10].b_q[3:0], pi);
            end
        end
        default: ;
    endcase
end

// component c x intensity i (0, 3-17), as shifted adds: at most 15 x 17 = 255
function automatic [7:0] comp(input [3:0] c, input [4:0] i);
    comp = (c[0] ? {3'd0, i} : 8'd0) + (c[1] ? {2'd0, i, 1'b0} : 8'd0) + (c[2] ? {1'b0, i, 2'b00} : 8'd0)
         + (c[3] ? {i, 3'b000} : 8'd0);
endfunction

/////////////////////////////  RAM pool  /////////////////////////////

wire m_we_hi = m_we && !m68k_0_o.uds_n;
wire m_we_lo = m_we && !m68k_0_o.lds_n;
always_comb begin
    pr_i = '0;
    // 0: EEPROM 2804 512 B (low byte lane)
    pr_i[0].a_addr = {7'd0, ee_fill ? ee_i[8:0] : ma[9:1]};
    pr_i[0].a_d    = ee_fill ? 8'hFF : md[7:0];
    pr_i[0].a_we   = ee_fill ? 1'b1 : (m_we && m_reg == R_EE);
    // 1 / 2: program word cache data (hi / lo) at ma[15:1]; 13: its line tags at ma[15:3] (cleared after reset)
    pr_i[1].a_addr  = {1'b0, ma[15:1]};  pr_i[1].a_d  = pc_d[15:8];  pr_i[1].a_we  = pc_we;
    pr_i[2].a_addr  = {1'b0, ma[15:1]};  pr_i[2].a_d  = pc_d[7:0];   pr_i[2].a_we  = pc_we;
    pr_i[13].a_addr = {3'd0, ee_done ? ma[15:3] : ee_i};
    pr_i[13].a_d    = ee_done ? pc_t : 8'h00;
    pr_i[13].a_we   = ee_done ? pc_we : 1'b1;
    // 3 / 4: playfield 64 x 64; B = video engine (map scanned by columns)
    pr_i[3].a_addr = {4'd0, ma[12:1]};  pr_i[3].a_d = md[15:8];  pr_i[3].a_we = m_we_hi && m_reg == R_PF;
    pr_i[4].a_addr = {4'd0, ma[12:1]};  pr_i[4].a_d = md[7:0];   pr_i[4].a_we = m_we_lo && m_reg == R_PF;
    pr_i[3].b_addr = {4'd0, ve_o.pf_col, ve_o.pf_row};
    pr_i[4].b_addr = {4'd0, ve_o.pf_col, ve_o.pf_row};
    // 5 / 6: motion objects (1024 x 4 words); B = video engine (entry = 4 consecutive words)
    pr_i[5].a_addr = {4'd0, ma[12:1]};  pr_i[5].a_d = md[15:8];  pr_i[5].a_we = m_we_hi && m_reg == R_MO;
    pr_i[6].a_addr = {4'd0, ma[12:1]};  pr_i[6].a_d = md[7:0];   pr_i[6].a_we = m_we_lo && m_reg == R_MO;
    pr_i[5].b_addr = {4'd0, ve_o.mo_l, ve_o.mo_w};
    pr_i[6].b_addr = {4'd0, ve_o.mo_l, ve_o.mo_w};
    // 7 / 8: alpha 64 x 31 + SLIP (words 7C0-7FF); A = CPU, else the parameter walker; B = video engine
    pr_i[7].a_addr = {5'd0, cpu_al ? ma[11:1] : wk_a};  pr_i[7].a_d = md[15:8];  pr_i[7].a_we = m_we_hi && m_reg == R_AL;
    pr_i[8].a_addr = {5'd0, cpu_al ? ma[11:1] : wk_a};  pr_i[8].a_d = md[7:0];   pr_i[8].a_we = m_we_lo && m_reg == R_AL;
    pr_i[7].b_addr = {5'd0, ve_al_rb};
    pr_i[8].b_addr = {5'd0, ve_al_rb};
    // 9 / 10: palette 2048 words; B = display
    pr_i[9].a_addr  = {5'd0, ma[11:1]};  pr_i[9].a_d  = md[15:8];  pr_i[9].a_we  = m_we_hi && m_reg == R_PAL;
    pr_i[10].a_addr = {5'd0, ma[11:1]};  pr_i[10].a_d = md[7:0];   pr_i[10].a_we = m_we_lo && m_reg == R_PAL;
    pr_i[9].b_addr  = {5'd0, pal_a};
    pr_i[10].b_addr = {5'd0, pal_a};
    // 11 / 12: RAM 3F5000-3F7FFF
    pr_i[11].a_addr = {3'd0, ma[13:1]};  pr_i[11].a_d = md[15:8];  pr_i[11].a_we = m_we_hi && m_reg == R_RAM;
    pr_i[12].a_addr = {3'd0, ma[13:1]};  pr_i[12].a_d = md[7:0];   pr_i[12].a_we = m_we_lo && m_reg == R_RAM;
    // 15: JSA 6502 RAM 8 KB
    pr_i[15].a_addr = {3'd0, sa[12:0]};  pr_i[15].a_d = t65_0_o.dout;  pr_i[15].a_we = s_ram_we;
    // 16: playfield + MO line buffers {layer, slot, x}; A = draw stage / stain pass read, B = display (clears MO entries)
    pr_i[16].a_addr = ve_o.st_pass ? {3'd0, 1'b1, ve_o.slot, ve_o.st_x} : {3'd0, ve_o.lb_a[9], ve_o.slot, ve_o.lb_a[8:0]};
    pr_i[16].a_d    = ve_o.lb_d;
    pr_i[16].a_we   = ve_o.lb_we && !ve_o.st_pass;
    pr_i[16].b_addr = {3'd0, lb_mo, vc[2:0], lb_rx};      pr_i[16].b_d = 8'd0;  pr_i[16].b_we = mo_clr;
    // 17: alpha line buffers {slot, x}; A = alpha renderer, B = display
    pr_i[17].a_addr = {4'd0, ve_o.slot, ve_o.al_x};  pr_i[17].a_d = ve_o.al_d;  pr_i[17].a_we = ve_o.al_we;
    pr_i[17].b_addr = {4'd0, vc[2:0], lb_rx};
    // 18: {stain, MO priority} line buffers {slot, x}; A = draw stage (playfield pixels clear it, MO pixels set the
    // priority) or the stain pass (read, then write {stain, priority}); B = display
    pr_i[18].a_addr = ve_o.st_pass ? {4'd0, ve_o.slot, ve_o.st_x} : {4'd0, ve_o.slot, ve_o.lb_a[8:0]};
    pr_i[18].a_d    = ve_o.st_pass ? {4'd0, ve_st_d} : (ve_o.lb_a[9] ? {5'd0, ve_o.lb_p} : 8'd0);
    pr_i[18].a_we   = ve_o.st_pass ? ve_o.st_we : ve_o.lb_we;
    pr_i[18].b_addr = {4'd0, vc[2:0], lb_rx};
end

/* verilator lint_off UNUSED */
wire unused = ^{game_cfg, in_ports, m68k_0_o, t65_0_o.sync, ym2151_0_o.ct2, pokey_0_o.pot_count, pr_o, mix[7:6],
                mix[0], wrio[5:1], mw0[15], mw1[15:7], mw2[15:7], mw3[15:10], ve_o, wd[15:12]};
/* verilator lint_on UNUSED */

endmodule
