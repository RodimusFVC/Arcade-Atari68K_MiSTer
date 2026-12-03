//============================================================================
//  xybots_board.sv - Atari Xybots board on the Atari68K pools
//  Copyright (C) 2026 Rodimus
//  Based on MAME atari/xybots.cpp, atari/atarimo.cpp and atari/atarijsa.cpp (Aaron Giles, BSD-3-Clause)
//
//  Boards never instantiate a CPU, sound chip, ROM store or board RAM: this board drives the pool ports
//  (rtl/atari68k_dispatcher.sv, Pool contract in Claude/atari68k_core_2026-11-22.md).
//
//  Clock: clock set 0 = 42.954545 MHz = 3 x 14.318181 MHz. ph = clk / 6: 68000 7.16 MHz (cen_p ph 0, cen_n ph 3),
//  pixel 7.16 MHz; clk / 24 = 1.79 MHz (JSA 6502 cycle minimum), clk / 12 = 3.58 MHz (YM2151). Raster 456 x 262,
//  visible 336 x 240.
//  Main 68000: ROM 000000-03FFFF (mirrored to 7FFFFF; 030000-03FFFF unpopulated, reads 0), slapstic 137412-107 window
//  008000-00FFFF = 8 KB bank (4 banks from program offset 0x8000), video / IO 800000-807FFF mirrored to FFFFFF.
//  IRQ1 = VBLANK (ack 806B00), IRQ2 = JSA response pending; autovectored. EEPROM 2804 at 805000 (low byte; unlock
//  806800, locks after a write; a read while unlocked gives 0xFF). 806200 bit 10 (256H) toggles on every read.
//  Sound: JSA I with the POKEY and TMS5220C not fitted: 6502 + YM2151; coin inputs swapped (bit 0 = coin 2); the JSA's
//  left output drives the right speaker and vice versa.
//  Pools used:
//    m68k_0           68000 main (68010 build); autovector IRQ1 / IRQ2
//    t65_0, ym2151_0    JSA I 6502 + YM2151
//    slapstic_2       137412-107
//    ROM cache        banks 0 / 1 main hi / lo, 2 6502; one board arbiter (main first)
//    gfx window       alpha chars at window 0x0000
//    tile cache       playfield ("tiles" role) and MO ("obj" role) tiles: 4 bpp packed in 8-bit regions (a tile =
//                     32 contiguous bytes), one request with plane stride 8 returns the whole tile
//    RAM blocks       0 EEPROM 2804, 1/2 + 16 program word cache (data hi / lo, line tags), 3/4 playfield, 5/6 motion
//                     objects, 7/8 alpha, 9/10 palette, 11/12 RAM 801000-802DFF, 13 PF + MO line buffers, 14 alpha
//                     line buffers, 15 6502 RAM 8 KB, 17 MO priority line buffers
//  Bus timing as the Klax board: writes end at once, RAM / IO reads after 3 clocks, program reads through a 64 KB
//  word cache keyed on the physical program address (slapstic bank included); a miss reads the word through the ROM
//  cache. The slapstic is strobed at the end of every main CPU bus cycle (cs / address latched at its start).
//  Not modelled: watchdog.
//============================================================================

module xybots_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    input  logic [255:0] game_cfg,
    output logic        ce_pix,

    input  logic [47:0] in_ports,          // FFE100 lo / FFE100 hi / FFE200 hi / JSAI (gen_mra PORTS_BY_MACHINE["xybots"])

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

    output chip_pool_pkg::t65_i_t          t65_0_i,
    input  chip_pool_pkg::t65_o_t          t65_0_o,
    output chip_pool_pkg::ym2151_i_t         ym2151_0_i,
    input  chip_pool_pkg::ym2151_o_t         ym2151_0_o,
    output chip_pool_pkg::slapstic_i_t     slapstic_2_i,
    input  chip_pool_pkg::slapstic_o_t     slapstic_2_o,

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

// After reset: EEPROM (block 0, 512 B) filled with 0xFF (a blank 2804) unless a saved NVRAM was loaded, and the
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

/////////////////////////////  68000 address decode  /////////////////////////////

// main_map: 000000-03FFFF ROM (008000-00FFFF slapstic bank), 800000 alpha, 801000-802DFF RAM, 802E00-802FFF MO,
// 803000 playfield, 804000 palette (mirror 804800), 805000 EEPROM (mirrors to 805FFF), 806000 JSA response, 806100
// FFE100, 806200 FFE200, 806800 EEPROM unlock, 806900 JSA command, 806A00 watchdog, 806B00 IRQ1 ack, 806E00 sound reset
localparam [3:0] R_NONE = 4'd0, R_ROM = 4'd1, R_AL = 4'd2, R_RAM = 4'd3, R_MO = 4'd4, R_PF = 4'd5, R_PAL = 4'd6,
                 R_EE = 4'd7, R_RESP = 4'd8, R_IN1 = 4'd9, R_IN2 = 4'd10, R_UNL = 4'd11, R_CMD = 4'd12, R_ACK = 4'd13,
                 R_SRST = 4'd14;
function automatic [3:0] decode(input [23:1] a);
    decode = R_NONE;
    if (!a[23]) decode = R_ROM;
    else case (a[14:12])
        3'd0: decode = R_AL;
        3'd1: decode = R_RAM;
        3'd2: decode = a[11:9] == 3'b111 ? R_MO : R_RAM;
        3'd3: decode = R_PF;
        3'd4: decode = R_PAL;
        3'd5: decode = R_EE;
        3'd6:
            case (a[11:8])
                4'h0:    decode = R_RESP;
                4'h1:    decode = R_IN1;
                4'h2:    decode = R_IN2;
                4'h8:    decode = R_UNL;
                4'h9:    decode = R_CMD;
                4'hB:    decode = R_ACK;
                4'hE:    decode = R_SRST;
                default: decode = R_NONE;              // 806A00 watchdog (not modelled), unmapped
            endcase
        default: decode = R_NONE;
    endcase
endfunction

wire [21:0] mhi_base   = {game_cfg[17:8], 12'h000};        // maincpu_hi page (game_cfg bytes 1-2)
wire [21:0] mlo_base   = {game_cfg[33:24], 12'h000};       // maincpu_lo (bytes 3-4)
wire [21:0] snd_base   = {game_cfg[81:72], 12'h000};       // snd (bytes 9-10)
wire [21:0] obj_base   = {game_cfg[161:152], 12'h000};     // obj (bytes 19-20): sprite tiles
wire [21:0] tiles_base = {game_cfg[177:168], 12'h000};     // tiles (bytes 21-22): playfield tiles

/////////////////////////////  Main CPU bus  /////////////////////////////

wire [23:1] ma     = m68k_0_o.a[23:1];
wire        m_as   = !m68k_0_o.as_n;
wire        m_ds   = !m68k_0_o.uds_n || !m68k_0_o.lds_n;
wire        m_rw   = m68k_0_o.rw;
wire [15:0] md     = m68k_0_o.d[15:0];
wire        m_iack = m68k_0_o.fc == 3'b111;
wire  [3:0] m_reg  = decode(ma);

// slapstic window 008000-00FFFF (mirrors every 0x40000 below 800000): program offset 0x8000 + bank * 0x2000 + a[12:0]
wire        m_win  = !ma[23] && ma[17:15] == 3'b001;
wire [1:0]  sbank  = slapstic_2_o.bank;
wire [17:1] phys   = m_win ? {3'b001, sbank, ma[12:1]} : ma[17:1];   // program word index

logic        irq1;
logic        ee_unl;                                      // EEPROM /OE high: writes allowed, reads give 0xFF
logic        h256 = 1'b1;                                 // 806200 bit 10 = ~h256; toggles on every read
logic        m2s_ready, s2m_ready;                        // JSA command (main -> 6502) / response (6502 -> main)
logic  [7:0] m2s_data, s2m_data;
logic        m_ev_ack, m_ev_unlock, m_ev_eewr, m_ev_cmd, m_ev_resp_rd, m_ev_sndrst, m_ev_h256, m_ev_slap;
logic  [7:0] m_ev_d;
logic        slap_cs;
logic [14:1] slap_a;

localparam [2:0] B_IDLE = 3'd0, B_ROMHI = 3'd1, B_ROMGAP = 3'd2, B_ROMLO = 3'd3, B_RAM = 3'd4, B_RAM2 = 3'd5,
                 B_PC = 3'd6, B_DONE = 3'd7;
logic  [2:0] mbst = B_IDLE;
logic [15:0] mrd;
logic        m_we;                                       // pool write, the clock after the write was seen
logic        m_req, m_ack;
logic  [2:0] m_bank;
logic [21:0] m_a;
logic  [7:0] arb_d;

// program word cache (blocks 1 / 2 data at phys[15:1], block 16 tag at phys[15:3] = {valid word 3..0, phys[17:16]}),
// read at the CPU address every clock; pc_we writes the filled word + updated tag
logic        pc_we;
logic [15:0] pc_d;
logic  [7:0] pc_t;
wire   [7:0] pc_tq  = pr_o[16].a_q;
wire   [3:0] pc_wb  = 4'd1 << phys[2:1];
wire         pc_hit = pc_tq[1:0] == phys[17:16] && |(pc_tq[5:2] & pc_wb);

// FFE200 (806200): low byte unused (1s), high byte {unused, VBLANK, 256H, /AUDBUSY (command pending, active low),
// service (active low)}
wire [15:0] in_ffe200 = {in_ports[23:20], vblank, ~h256, ~m2s_ready, in_ports[16], 8'hFF};

always_ff @(posedge clk) begin
    m_we  <= 1'b0;
    pc_we <= 1'b0;
    {m_ev_ack, m_ev_unlock, m_ev_eewr, m_ev_cmd, m_ev_resp_rd, m_ev_sndrst, m_ev_h256, m_ev_slap} <= 8'd0;
    if (cpu_rst) begin
        mbst  <= B_IDLE;
        m_req <= 1'b0;
    end
    else case (mbst)
        B_IDLE:
            if (m_as && !m_iack && m_ds) begin
                slap_cs <= m_win;
                slap_a  <= ma[14:1];
                if (m_reg == R_ROM && m_rw) mbst <= B_PC;          // word cache: q at phys next clock
                else begin
                    m_we <= !m_rw && m_reg != R_EE && m_reg != R_ROM;
                    if (!m_rw) begin
                        if (m_reg == R_EE && ee_unl && !m68k_0_o.lds_n) begin m_we <= 1'b1; m_ev_eewr <= 1'b1; end
                        if (m_reg == R_UNL) m_ev_unlock <= 1'b1;
                        if (m_reg == R_ACK) m_ev_ack <= 1'b1;
                        if (m_reg == R_SRST) m_ev_sndrst <= 1'b1;
                        if (m_reg == R_CMD && !m68k_0_o.lds_n) begin m_ev_cmd <= 1'b1; m_ev_d <= md[7:0]; end
                    end
                    mbst <= m_rw ? B_RAM : B_DONE;                   // a write ends at once (the pool write follows)
                end
            end
        B_PC:
            if (phys[17:16] == 2'b11) begin                        // 030000-03FFFF: not populated
                mrd  <= 16'h0000;
                mbst <= B_DONE;
            end
            else if (pc_hit) begin
                mrd  <= {pr_o[1].a_q, pr_o[2].a_q};
                mbst <= B_DONE;
            end
            else begin
                m_bank <= 3'd0;
                m_a    <= mhi_base + {5'd0, phys};
                m_req  <= 1'b1;
                pc_t   <= pc_tq[1:0] == phys[17:16] ? (pc_tq | {2'b00, pc_wb, 2'b00}) : {2'b00, pc_wb, phys[17:16]};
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
            m_a    <= mlo_base + {5'd0, phys};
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
                R_AL:   mrd <= {pr_o[7].a_q, pr_o[8].a_q};
                R_RAM:  mrd <= {pr_o[11].a_q, pr_o[12].a_q};
                R_MO:   mrd <= {pr_o[5].a_q, pr_o[6].a_q};
                R_PF:   mrd <= {pr_o[3].a_q, pr_o[4].a_q};
                R_PAL:  mrd <= {pr_o[9].a_q, pr_o[10].a_q};
                R_EE:   mrd <= {8'hFF, ee_unl ? 8'hFF : pr_o[0].a_q};
                R_RESP: mrd <= {8'hFF, s2m_data};
                R_IN1:  mrd <= in_ports[15:0];
                R_IN2:  mrd <= in_ffe200;
                default: mrd <= 16'hFFFF;
            endcase
            if (m_reg == R_RESP && !m68k_0_o.lds_n) m_ev_resp_rd <= 1'b1;
            if (m_reg == R_IN2) m_ev_h256 <= 1'b1;
            mbst <= B_DONE;
        end
        // end of access = data strobes released (not AS): TAS holds AS low across its read and write
        B_DONE:
            if (!m_as || !m_ds) begin
                m_ev_slap <= 1'b1;                                   // slapstic strobe: end of access
                mbst      <= B_IDLE;
            end
        default: mbst <= B_IDLE;
    endcase
end

wire [2:0] ipl = s2m_ready ? 3'd2 : irq1 ? 3'd1 : 3'd0;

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
    m68k_0_i.ipl_n   = ~ipl;
    m68k_0_i.br_n    = 1'b1;
    m68k_0_i.bgack_n = 1'b1;
    m68k_0_i.mode    = 1'b0;
end

// slapstic 137412-107: sees every main CPU bus cycle (cs = inside its window)
always_comb begin
    slapstic_2_i        = '0;
    slapstic_2_i.rst    = cpu_rst;
    slapstic_2_i.access = m_ev_slap;
    slapstic_2_i.cs     = slap_cs;
    slapstic_2_i.a      = slap_a;
end

/////////////////////////////  JSA I sound board (6502)  /////////////////////////////

// atarijsa1_map: 0000-1FFF RAM, 2000-2001 YM2151, 2800 (mirror 01F9): 2802 command read, 2804 RDIO, 2806 IRQ ack;
// 2A00: 2A02 response write, 2A04 WRIO, 2A06 MIX (2A00 TMS data and 2C00 POKEY: not fitted); 3000-3FFF bank; 4000-FFFF
// ROM.
logic        snd_reset_pulse;                            // stretched: the 6502 only samples reset on its enable
logic  [5:0] snd_rst_cnt;
wire        snd_rst = cpu_rst | snd_reset_pulse;
wire [15:0] sa  = t65_0_o.a;
wire        srw = t65_0_o.rw;
wire        s_ram  = sa[15:13] == 3'd0;
wire        s_ym   = sa[15:11] == 5'b00100 && !sa[10];   // 2000-23FF (2000 / 2001)
wire        s_io0  = sa[15:9] == 7'b0010100;             // 2800-29FF
wire        s_io1  = sa[15:9] == 7'b0010101;             // 2A00-2BFF
wire        s_bank = sa[15:12] == 4'h3;
wire        s_rom  = sa[15:14] != 2'b00;

logic  [4:0] s_cnt;
logic        s_have, s_req, s_ack, s_en;
logic  [7:0] s_di, s_q;
logic  [7:0] wrio;                                       // 7:6 bank, 5:4 coin counters, 0 YM /reset
logic  [7:0] mix;                                        // 3:1 YM volume (7:4 TMS / POKEY volume, 0 LPF: not fitted)
logic        ym_wr;
logic        timed_int;
logic [17:0] tint_cnt;
logic        s_ev_irq_ack, s_ev_cmd_rd, s_ev_resp_wr;
logic  [7:0] s_ev_d;

// RDIO: 7 self test (always 0: the test line is inverted twice on this board), 6 command pending (active low),
// 5 response full, 4 TMS ready (not fitted: 0), 3 0, 2:0 coins (bit 0 = coin 2, bit 1 = coin 1, bit 2 = coin 3)
wire [7:0] s_rdio = {1'b0, ~m2s_ready, s2m_ready, 1'b0, 1'b0, in_ports[26:24]};
wire [7:0] s_io_d = s_ym ? ym2151_0_o.dout
                  : s_io0 ? (sa[2:1] == 2'd1 ? m2s_data : sa[2:1] == 2'd2 ? s_rdio : 8'h00)
                  : 8'hFF;
wire s_romread = srw && (s_rom || s_bank);
wire [21:0] s_rom_a = snd_base + (s_bank ? {8'd0, wrio[7:6], sa[11:0]} : {6'd0, sa});

always_ff @(posedge clk) begin
    s_en         <= 1'b0;
    ym_wr        <= 1'b0;
    s_ev_cmd_rd  <= 1'b0;
    s_ev_resp_wr <= 1'b0;
    s_ev_irq_ack <= 1'b0;
    if (s_cnt != 5'd31) s_cnt <= s_cnt + 5'd1;
    if (snd_rst) begin
        s_req  <= 1'b0;
        s_have <= 1'b1;
        wrio   <= 8'd0;
        mix    <= 8'hFE;                                 // device_reset: YM 7/7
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
                if (s_io1)
                    case (sa[2:1])
                        2'd1: begin s_ev_resp_wr <= 1'b1; s_ev_d <= t65_0_o.dout; end
                        2'd2: wrio <= t65_0_o.dout;
                        2'd3: mix  <= t65_0_o.dout;
                        default: ;                                       // 2A00 TMS data: not fitted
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

// main 68000 first, then the 6502; a grant runs one cache read, then a clock with rc_req low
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

/////////////////////////////  Latches, interrupts, EEPROM lock  /////////////////////////////

// IRQ1 at VBLANK start (line 240), held until a write to 806B00. The EEPROM locks at reset and after every write.
always_ff @(posedge clk) begin
    if (snd_rst_cnt != 6'd0) snd_rst_cnt <= snd_rst_cnt - 6'd1;
    snd_reset_pulse <= snd_rst_cnt != 6'd0;
    if (cpu_rst) begin
        irq1      <= 1'b0;
        ee_unl    <= 1'b0;
        h256      <= 1'b1;
        m2s_ready <= 1'b0;
        s2m_ready <= 1'b0;
        snd_rst_cnt <= 6'd0;
    end
    else begin
        if (ph == 3'd0 && hc == 9'd0 && vc == 9'd240) irq1 <= 1'b1;
        if (m_ev_ack) irq1 <= 1'b0;
        if (m_ev_unlock) ee_unl <= 1'b1;
        if (m_ev_eewr) ee_unl <= 1'b0;
        if (m_ev_h256) h256 <= ~h256;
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
end

// YM2151 0.60 x (mix[3:1] / 7) on each JSA output, routed 1.0 to the opposite speaker: 0.6 / 7 x 4096 = 351 per step;
// / 4096 toward zero. The gain is 3 bits and the coefficient constant: shifted adds (no multiplier).
logic signed [31:0] ym_l, ym_r;
always_ff @(posedge clk) begin
    ym_l    <= k351(gain3(ym2151_0_o.right, mix[3:1]));
    ym_r    <= k351(gain3(ym2151_0_o.left,  mix[3:1]));
    audio_l <= sat16(div4k(ym_l));
    audio_r <= sat16(div4k(ym_r));
end

function automatic signed [31:0] div4k(input signed [31:0] v);
    div4k = (v + (v[31] ? 32'sd4095 : 32'sd0)) >>> 12;
endfunction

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

/////////////////////////////  Video engine glue  /////////////////////////////

// The shared video engine (dispatcher, rtl/dispatcher/atari_video.sv) renders the playfield, motion objects and alpha
// into the line buffers (render-ahead ring, slot = display line & 7):
//   block 13 {0, slot, x}: playfield {colour4, pen4} (palette 0x200 + entry; opaque, all 336 pixels)
//   block 13 {1, slot, x}: motion objects {colour4, pen4} (palette 0x100 + entry), 0 = none (cleared by the display)
//   block 17 {slot, x}: MO priority (4 bits) of the MO pixel
//   block 14 {slot, x}: alpha {0, drawn, 0, colour3, pen2} (palette entry colour * 4 + pen)
// Per line: the 42 playfield tiles (64 x 32 map scanned by rows, no scroll: word row * 64 + column, code = word &
// 0x1FFF, colour = word[14:11], hflip = bit 15), then the 64 MO entries in RAM order (not linked: entry n + 1 after
// entry n), drawn in list order, last wins. MO entry (4 consecutive words): w0 hflip [15] / code [13:0], w1 priority
// [3:0], w2 y [15:7] / height - 1 [2:0], w3 x [15:7] / colour [3:0]; one tile wide. Tiles are 4 bpp packed in 8-bit
// regions: tile c = bytes 32c .. 32c + 31, row r = bytes 4r .. 4r + 3, pixel 0 = high nibble (not inverted).
wire [15:0] pfq   = {pr_o[3].b_q, pr_o[4].b_q};
wire [15:0] mw0   = ve_o.w0, mw1 = ve_o.w1, mw2 = ve_o.w2, mw3 = ve_o.w3;
wire  [3:0] m_h1  = {1'b0, mw2[2:0]} + 4'd1;                         // height in tiles
wire  [8:0] m_row = {1'b0, ve_o.gy} + mw2[15:7] + {2'b00, m_h1, 3'b000};

always_comb begin
    ve_i            = '0;
    ve_i.en         = ee_done;
    ve_i.vc         = vc;
    ve_i.line_start = line_start;
    ve_i.k_alpha    = 1'b1;
    ve_i.k_pf42     = 1'b1;
    ve_i.k_packed   = 1'b1;
    ve_i.k_pk8      = 1'b1;
    ve_i.pf_tk_a    = tiles_base + {4'd0, pfq[12:0], 5'b00000};
    ve_i.pf_tk_s    = 20'd8;
    ve_i.pf_attr    = {ve_o.pfw[14:11], 4'd0};
    ve_i.t_tk_a     = obj_base + {3'd0, ve_o.t_code[13:0], 5'b00000};
    ve_i.t_tk_s     = 20'd8;
    ve_i.m_vis      = m_row < {2'b00, m_h1, 3'b000};
    ve_i.m_r        = m_row[2:0];
    ve_i.m_code     = {1'b0, mw0[13:0] + {11'd0, m_row[5:3]}};
    ve_i.m_w        = 3'd0;
    ve_i.m_x9       = mw3[15:7];
    ve_i.m_hf       = mw0[15];
    ve_i.m_attr     = {mw3[3:0], 4'd0};
    ve_i.m_pri      = mw1[2:0];
    ve_i.m_pri3     = mw1[3];
    ve_i.m_link     = {4'd0, ve_o.mo_l[5:0] + 6'd1};
    ve_i.a_opq      = ve_o.aw[15];
    ve_i.a_col      = {1'b0, ve_o.aw[14:12]};
end
assign tk_dsc_en   = 1'b0;
assign tk_dsc_base = 22'd0;
always_comb gw_a0 = {2'b00, ve_o.aw[8:0], ve_o.agy[2:0], ve_o.a_lo};   // alpha char row byte: code * 16 + 2 y (+ 1)

/////////////////////////////  Display  /////////////////////////////

// per pixel (ph): 0 playfield / alpha / priority addresses, 1 MO address, 2 playfield / alpha / priority data, 3 MO
// data -> merge -> palette address (MO entry cleared), 5 RGB out.
// Merge (board schematics): MO priority p is compared inverted (~p) with the playfield colour; an MO pen above 1
// shows if ~p <= playfield colour (MO colour bit 3 set: palette 0x300 + (~colour & 7) * 16 + pen), MO pen 1 shows if
// ~p < playfield colour; alpha on top.
logic [8:0] lb_rx;
logic       lb_mo;
logic [7:0] pf8, al8;
logic [3:0] mpri;
logic [9:0] pal_a;
logic       mo_clr;

wire  [7:0] mo8    = pr_o[13].b_q;
wire  [3:0] mpen   = mo8[3:0];
wire  [3:0] mcol   = mo8[7:4];
wire  [3:0] mopri  = ~mpri;
wire  [3:0] pfcol  = pf8[7:4];
wire  [9:0] pf_idx = {2'b10, pf8};
wire  [9:0] mo_idx = mcol[3] ? {3'b110, ~mcol[2:0], mpen} : {2'b01, mo8};
wire  [9:0] merged = mpen == 4'd0 ? pf_idx
                   : mpen != 4'd1 ? (mopri <= pfcol ? mo_idx : pf_idx)
                   :                (mopri <  pfcol ? {2'b01, mo8} : pf_idx);
wire  [9:0] idx    = al8[6] ? {4'b0000, al8[5:0]} : merged;

always_ff @(posedge clk) begin
    ce_pix <= ph == 3'd5;
    mo_clr <= 1'b0;
    case (ph)
        3'd0: begin lb_rx <= crt_flip ? 9'd335 - hc : hc; lb_mo <= 1'b0; end
        3'd1: lb_mo <= 1'b1;
        3'd2: begin pf8 <= pr_o[13].b_q; al8 <= pr_o[14].b_q; mpri <= pr_o[17].b_q[3:0]; end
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

wire m_we_hi = m_we && !m68k_0_o.uds_n;
wire m_we_lo = m_we && !m68k_0_o.lds_n;
always_comb begin
    pr_i = '0;
    // 0: EEPROM 2804 512 B (low byte lane)
    pr_i[0].a_addr = {7'd0, ee_fill ? ee_i[8:0] : ma[9:1]};
    pr_i[0].a_d    = ee_fill ? 8'hFF : md[7:0];
    pr_i[0].a_we   = ee_fill ? 1'b1 : (m_we && m_reg == R_EE);
    // 1 / 2: program word cache data (hi / lo) at phys[15:1]; 16: its line tags at phys[15:3] (cleared after reset)
    pr_i[1].a_addr  = {1'b0, phys[15:1]};  pr_i[1].a_d  = pc_d[15:8];  pr_i[1].a_we  = pc_we;
    pr_i[2].a_addr  = {1'b0, phys[15:1]};  pr_i[2].a_d  = pc_d[7:0];   pr_i[2].a_we  = pc_we;
    pr_i[16].a_addr = {3'd0, ee_done ? phys[15:3] : ee_i};
    pr_i[16].a_d    = ee_done ? pc_t : 8'h00;
    pr_i[16].a_we   = ee_done ? pc_we : 1'b1;
    // 3 / 4: playfield 64 x 32 (scanned by rows); B = video engine
    pr_i[3].a_addr = {5'd0, ma[11:1]};  pr_i[3].a_d = md[15:8];  pr_i[3].a_we = m_we_hi && m_reg == R_PF;
    pr_i[4].a_addr = {5'd0, ma[11:1]};  pr_i[4].a_d = md[7:0];   pr_i[4].a_we = m_we_lo && m_reg == R_PF;
    pr_i[3].b_addr = {5'd0, ve_o.pf_row[4:0], ve_o.pf_col};
    pr_i[4].b_addr = {5'd0, ve_o.pf_row[4:0], ve_o.pf_col};
    // 5 / 6: motion objects (64 x 4 words)
    pr_i[5].a_addr = {8'd0, ma[8:1]};  pr_i[5].a_d = md[15:8];  pr_i[5].a_we = m_we_hi && m_reg == R_MO;
    pr_i[6].a_addr = {8'd0, ma[8:1]};  pr_i[6].a_d = md[7:0];   pr_i[6].a_we = m_we_lo && m_reg == R_MO;
    pr_i[5].b_addr = {8'd0, ve_o.mo_l[5:0], ve_o.mo_w};                // engine: entry = 4 consecutive words
    pr_i[6].b_addr = {8'd0, ve_o.mo_l[5:0], ve_o.mo_w};
    // 7 / 8: alpha 64 x 32; B = alpha renderer
    pr_i[7].a_addr = {5'd0, ma[11:1]};  pr_i[7].a_d = md[15:8];  pr_i[7].a_we = m_we_hi && m_reg == R_AL;
    pr_i[8].a_addr = {5'd0, ma[11:1]};  pr_i[8].a_d = md[7:0];   pr_i[8].a_we = m_we_lo && m_reg == R_AL;
    pr_i[7].b_addr = {5'd0, ve_al_rb};
    pr_i[8].b_addr = {5'd0, ve_al_rb};
    // 9 / 10: palette 1024 x IRGB; B = display
    pr_i[9].a_addr  = {6'd0, ma[10:1]};  pr_i[9].a_d  = md[15:8];  pr_i[9].a_we  = m_we_hi && m_reg == R_PAL;
    pr_i[10].a_addr = {6'd0, ma[10:1]};  pr_i[10].a_d = md[7:0];   pr_i[10].a_we = m_we_lo && m_reg == R_PAL;
    pr_i[9].b_addr  = {6'd0, pal_a};
    pr_i[10].b_addr = {6'd0, pal_a};
    // 11 / 12: RAM 801000-802DFF (word offset 0x0800-0x16FF)
    pr_i[11].a_addr = {3'd0, ma[13:1]};  pr_i[11].a_d = md[15:8];  pr_i[11].a_we = m_we_hi && m_reg == R_RAM;
    pr_i[12].a_addr = {3'd0, ma[13:1]};  pr_i[12].a_d = md[7:0];   pr_i[12].a_we = m_we_lo && m_reg == R_RAM;
    // 13: playfield + MO line buffers {layer, slot, x}; A = engine draw stage, B = display (clears MO entries)
    pr_i[13].a_addr = {3'd0, ve_o.lb_a[9], ve_o.slot, ve_o.lb_a[8:0]};  pr_i[13].a_d = ve_o.lb_d;  pr_i[13].a_we = ve_o.lb_we;
    pr_i[13].b_addr = {3'd0, lb_mo, vc[2:0], lb_rx};          pr_i[13].b_d = 8'd0;  pr_i[13].b_we = mo_clr;
    // 14: alpha line buffers {slot, x}; A = engine alpha renderer, B = display
    pr_i[14].a_addr = {4'd0, ve_o.slot, ve_o.al_x};  pr_i[14].a_d = ve_o.al_d;  pr_i[14].a_we = ve_o.al_we;
    pr_i[14].b_addr = {4'd0, vc[2:0], lb_rx};
    // 15: JSA 6502 RAM 8 KB
    pr_i[15].a_addr = {3'd0, sa[12:0]};  pr_i[15].a_d = t65_0_o.dout;  pr_i[15].a_we = s_ram_we;
    // 17: MO priority line buffers {slot, x}; A = engine draw stage (MO pixels), B = display
    pr_i[17].a_addr = {4'd0, ve_o.slot, ve_o.lb_a[8:0]};
    pr_i[17].a_d    = {4'd0, ve_o.lb_p3, ve_o.lb_p};
    pr_i[17].a_we   = ve_o.lb_we && ve_o.lb_a[9];
    pr_i[17].b_addr = {4'd0, vc[2:0], lb_rx};
end

/* verilator lint_off UNUSED */
wire unused = ^{game_cfg, in_ports, m68k_0_o, pr_o, mw1[15:4], mw2[6:3], mw3[6:4], ve_o, t65_0_o.sync,
                ym2151_0_o.ct1, ym2151_0_o.ct2, mix, wrio[5:1], slapstic_2_o};
/* verilator lint_on UNUSED */

endmodule
