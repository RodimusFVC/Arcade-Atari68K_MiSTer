//============================================================================
//  skullxbo_board.sv - Atari Skull & Crossbones on the Atari68K pools
//  Copyright (C) 2026 Rodimus
//  Based on MAME atari/skullxbo.cpp, atari/atarijsa.cpp and atari/atarimo.cpp (Aaron Giles, BSD-3-Clause)
//
//  Boards never instantiate a CPU, sound chip, ROM store or board RAM: this board drives the pool ports
//  (rtl/atari68k_dispatcher.sv, Pool contract in Claude/atari68k_core_2026-11-22.md).
//
//  Clock: clock set 0 = 42.954545 MHz = 3 x 14.318181 MHz. ph = clk / 6: 68000 7.16 MHz (cen_p ph 0, cen_n ph 3);
//  pixel = clk / 3 = 14.318181 MHz (double horizontal resolution): raster 912 x 262, visible 672 x 240. hc counts
//  7.16 MHz steps (0-455); the wide pixel is {hc, ph >= 3}. clk / 24 = 1.79 MHz (6502), clk / 12 = 3.58 MHz (YM2151),
//  clk / 36 = 1.19 MHz (OKI M6295).
//  68000 map: 000000-07FFFF ROM; FF0000-FF07FF MO bank (address bit 10), FF0800 halt until HBLANK, FF0C00 EEPROM unlock,
//  FF1000 VBLANK IRQ ack, FF1400 JSA command, FF1800 JSA sound reset, FF1C00 / FF1E00 playfield latch, FF1C80 / FF1E80
//  x scroll, FF1D00 / FF1F00 scanline IRQ ack, FF1D80 / FF1F80 watchdog; FF2000-FF2FFF palette (2048 x IRGB_1555);
//  FF4000-FF47FF y scroll; FF5001 JSA response; FF5800 / FF5802 inputs; FF6000-FF6FFF EEPROM 2816 (low byte);
//  FF8000-FF9FFF playfield (a write also sets the extension low byte from the latch once one was written),
//  FFA000-FFBFFF playfield extension, FFC000-FFCF7F alpha, FFCF80-FFCFFF SLIP, FFD000-FFDFFF MO (2 banks),
//  FFE000-FFFFFF RAM. Unmapped reads give 0. IRQ1 = scanline (alpha column 42 bit 15 of the band row: six lines later
//  at the horizontal blank point), IRQ2 = VBLANK, IRQ4 = JSA response pending (all autovectored).
//  Y scroll: a band row's alpha columns 42-63 with command 0x0D load the playfield / MO row counter (value >> 7) at the
//  band's first line; line 0 reloads it from the y scroll register; a y scroll write at line v loads it so that line
//  v + 1 shows value - v + v + 1. Implemented as a per-band table built from the alpha RAM at line 250 (the engine is
//  idle then; scan through the alpha RAM's second port) plus an override for y scroll writes during the frame.
//  Sound: JSA II (6502, YM2151, OKI M6295), mono at 0.8.
//  Video (shared engine, wide raster, 4-slot ring): playfield 64 x 64 tiles of 16 x 8 scanned by columns (8 x 8 packed
//  4 bpp tiles in two half-regions, inverted, drawn 2 x 1; code = word & 0x7FFF modulo 0x5000, hflip = bit 15, colour =
//  extension & 15, palette 0x200 + entry); alpha 64 x 31 of 16 x 8 (2 bpp linear chars drawn 2 x 1, code = (word ^ 0x400)
//  & 0x7FF, colour = word >> 11, opaque = bit 15, palette 0x300 + entry); motion objects 16 x 8 5 bpp planar (the five
//  planes 0x50000 apart), 8-line SLIP bands, 2 banks of 256, list order = last wins, colour 4 bits + priority 2 bits.
//  Merge (the board's GAL equations): the MO pixel (pen >= 2) shows depending on its priority and the playfield colour /
//  pen bit 3; a pen-1 MO pixel under the same condition sets the shadow bit 0x400 of the playfield pixel; alpha on top.
//  Pools used:
//    m68k_0           68000 main (68010 build); autovectored
//    t65_0, ym2151_0, oki_0   JSA II 6502 + YM2151 + OKI M6295 (ROM through the dispatcher's byte port)
//    ROM cache        banks 0 / 1 main hi / lo (program word cache misses), 2 6502; one board arbiter (main, sound)
//    gfx window       alpha chars at window 0x0000 (port B, read by the engine)
//    tile cache       playfield ("tiles" role, high half 0x50000 further), MO ("obj" role: planes 0-3 0x50000 apart,
//                     plane 4 at 0x140800: gen_mra places it 0x800 further so it does not share a cache line with
//                     planes 0-3 of the same tile)
//    RAM blocks       0 EEPROM 2816, 1/2 + 16 program word cache (data hi / lo, line tags), 3/4 playfield, 5/6 MO
//                     (2 banks), 7/8 alpha + SLIP, 9/10 palette, 11/12 playfield extension (words 0-4095) + RAM FFE000
//                     (words 4096-8191), 15 6502 RAM, 13 playfield / MO line buffers {layer, slot, x}, 14 MO {colour
//                     bit 3, priority} line buffers {slot, x}, 17 alpha line buffers {slot, x}
//  Bus timing: as the Klax board (writes end at once, RAM / IO reads after 3 clocks, program reads through the word
//  cache: a hit ends in 2 clocks).
//============================================================================

module skullxbo_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    input  logic [255:0] game_cfg,
    output logic        ce_pix,

    input  logic [47:0] in_ports,          // FF5800 hi / FF5802 lo / FF5802 hi / JSAII (gen_mra PORTS_BY_MACHINE)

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
logic [4:0] div24 = 5'd0;
logic [5:0] oki_div = 6'd0;
always_ff @(posedge clk) begin
    ph      <= ph == 3'd5 ? 3'd0 : ph + 3'd1;
    div24   <= div24 == 5'd23 ? 5'd0 : div24 + 5'd1;
    oki_div <= oki_div == 6'd35 ? 6'd0 : oki_div + 6'd1;
end

wire run     = ~pause;
wire ce_179  = run && div24 == 5'd0;
wire ce_358  = run && (div24 == 5'd0 || div24 == 5'd12);
wire oki_cen = run && oki_div == 6'd0;
logic halt;                                              // FF0800: 68000 stopped until the horizontal blank point
wire  frz = halt && m68k_0_o.as_n;                       // between bus cycles only
assign m68k_0_cen_p = run && ph == 3'd0 && !frz;
assign m68k_0_cen_n = run && ph == 3'd3 && !frz;

/////////////////////////////  Reset-time init  /////////////////////////////

// After reset: EEPROM (block 0, 2 KB) filled with 0xFF (a blank 2816) unless a saved NVRAM was loaded, and the program
// word cache tags (block 16, 8K lines) cleared; CPU held until done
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
wire hblank = hc >= 9'd336;                              // wide pixel >= 672
// display beam = game beam - 3 lines: the engine renders display line L while the game beam is on lines L .. L + 2,
// i.e. after every y scroll / video RAM write that the hardware would show on line L (a write on line v shows from
// line v + 1); the picture and the sync pulses are delayed together (3 lines of latency, nothing moves on screen)
wire [8:0] dvc     = vc >= 9'd3 ? vc - 9'd3 : vc + 9'd259;
wire       dvblank = dvc >= 9'd240;

wire [8:0] hs_at = 9'd360 + {{5{h_adj[3]}}, h_adj};
wire [8:0] vs_at = 9'd250 + {{5{v_adj[3]}}, v_adj};

/////////////////////////////  68000 address decode  /////////////////////////////

localparam [3:0] R_NONE = 4'd0, R_ROM = 4'd1, R_EE = 4'd2, R_RSP = 4'd3, R_IN = 4'd4, R_PAL = 4'd5, R_PF = 4'd6,
                 R_PFX = 4'd7, R_AL = 4'd8, R_MO = 4'd9, R_RAM = 4'd10, R_C0 = 4'd11, R_C1 = 4'd12, R_YS = 4'd13;
function automatic [3:0] decode(input [23:1] a);
    decode = R_NONE;
    if (a[23:19] == 5'd0)           decode = R_ROM;              // 000000-07FFFF
    else if (a[23:16] == 8'hFF)
        case (a[15:12])
            4'h0:       decode = R_C0;                           // FF0000-FF0FFF: MO bank, halt, EEPROM unlock
            4'h1:       decode = R_C1;                           // FF1000-FF1FFF: IRQ ack, JSA, latch, scroll, watchdog
            4'h2:       decode = R_PAL;
            4'h4:       decode = a[11] ? R_NONE : R_YS;          // FF4000-FF47FF (FF4800: unused register)
            4'h5:       decode = a[11] ? (a[10:2] == 9'd0 ? R_IN : R_NONE) : (a[10:1] == 10'd0 ? R_RSP : R_NONE);
            4'h6:       decode = R_EE;
            4'h8, 4'h9: decode = R_PF;
            4'hA, 4'hB: decode = R_PFX;
            4'hC:       decode = R_AL;
            4'hD:       decode = R_MO;
            4'hE, 4'hF: decode = R_RAM;
            default:    decode = R_NONE;
        endcase
endfunction

wire [21:0] mhi_base   = {game_cfg[17:8], 12'h000};        // maincpu_hi page (game_cfg bytes 1-2)
wire [21:0] mlo_base   = {game_cfg[33:24], 12'h000};       // maincpu_lo (bytes 3-4)
wire [21:0] snd_base   = {game_cfg[81:72], 12'h000};       // snd (bytes 9-10)
wire [21:0] obj_base   = {game_cfg[161:152], 12'h000};     // obj (bytes 19-20): sprites, planes 0x50000 apart
wire [21:0] tiles_base = {game_cfg[177:168], 12'h000};     // tiles (bytes 21-22): playfield, high half + 0x50000

/////////////////////////////  Shared state and events  /////////////////////////////

logic        vbl_irq, scn_irq;                           // IRQ2, IRQ1
logic        m2s_ready, s2m_ready;                       // JSA command (main -> 6502) / response (6502 -> main)
logic  [7:0] m2s_data, s2m_data;
logic        ee_unl;
logic        snd_reset_pulse;                            // stretched: the 6502 only samples reset on its enable
logic  [5:0] snd_rst_cnt;
logic        m_ev_ack2, m_ev_ack1, m_ev_sndrst, m_ev_cmd, m_ev_resp_rd, m_ev_unlock, m_ev_eewr, m_ev_halt;
logic        m_ev_bank, m_ev_latch, m_ev_xs, m_ev_ys, m_ev_alw;
logic  [7:0] m_ev_d;
logic [15:0] m_ev_w;
logic  [1:0] m_ev_m;                                     // byte lanes of a scroll write {upper, lower}
logic        s_ev_cmd_rd, s_ev_resp_wr;
logic  [7:0] s_ev_d;

/////////////////////////////  Main CPU bus  /////////////////////////////

wire [23:1] ma   = m68k_0_o.a[23:1];
wire        m_as = !m68k_0_o.as_n;
wire        m_ds = !m68k_0_o.uds_n || !m68k_0_o.lds_n;
wire        m_rw = m68k_0_o.rw;
wire [15:0] md   = m68k_0_o.d[15:0];
wire        m_iack = m68k_0_o.fc == 3'b111;
wire  [3:0] m_reg  = decode(ma);

// FF5800: high byte P1 {up, down, left, right, -, -, button 2, button 1} (active low), low byte unused (1s);
// FF5802: low byte {service, JSA command pending (active low), VBLANK, HBLANK, unused}, high byte P2
wire [15:0] in_5800 = {in_ports[7:0], 8'hFF};
wire [15:0] in_5802 = {in_ports[23:16], in_ports[15], ~m2s_ready, vblank, hblank, in_ports[11:8]};

localparam [2:0] B_IDLE = 3'd0, B_ROMHI = 3'd1, B_ROMGAP = 3'd2, B_ROMLO = 3'd3, B_RAM = 3'd4, B_RAM2 = 3'd5,
                 B_PC = 3'd6, B_DONE = 3'd7;
logic  [2:0] mbst = B_IDLE;
logic [15:0] mrd;
logic        m_we;                                       // pool write, the clock after the write was seen
logic        m_req, m_ack;
logic  [2:0] m_bank;
logic [21:0] m_a;
logic  [7:0] arb_d;

// program word cache (blocks 1 / 2 data at ma[15:1], block 16 tag at ma[15:3] = {valid word 3..0, ma[18:16]})
logic        pc_we;
logic [15:0] pc_d;
logic  [7:0] pc_t;
wire   [7:0] pc_tq  = pr_o[16].a_q;
wire   [3:0] pc_wb  = 4'd1 << ma[2:1];
wire         pc_hit = pc_tq[2:0] == ma[18:16] && |(pc_tq[6:3] & pc_wb);

always_ff @(posedge clk) begin
    m_we  <= 1'b0;
    pc_we <= 1'b0;
    {m_ev_ack2, m_ev_ack1, m_ev_sndrst, m_ev_cmd, m_ev_resp_rd, m_ev_unlock, m_ev_eewr, m_ev_halt} <= 8'd0;
    {m_ev_bank, m_ev_latch, m_ev_xs, m_ev_ys, m_ev_alw} <= 5'd0;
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
                    m_ev_w <= md;
                    m_ev_m <= {!m68k_0_o.uds_n, !m68k_0_o.lds_n};
                    if (!m_rw) begin
                        if (m_reg == R_EE && ee_unl && !m68k_0_o.lds_n) begin m_we <= 1'b1; m_ev_eewr <= 1'b1; end
                        if (m_reg == R_C0)
                            case (ma[11:10])
                                2'd0, 2'd1: m_ev_bank <= 1'b1;                               // FF0000-FF07FF
                                2'd2:       m_ev_halt <= 1'b1;                               // FF0800
                                default:    m_ev_unlock <= 1'b1;                             // FF0C00
                            endcase
                        if (m_reg == R_C1)
                            case (ma[11:10])
                                2'd0: m_ev_ack2 <= 1'b1;                                     // FF1000
                                2'd1: if (!m68k_0_o.lds_n) begin m_ev_cmd <= 1'b1; m_ev_d <= md[7:0]; end   // FF1400
                                2'd2: m_ev_sndrst <= 1'b1;                                   // FF1800
                                default:
                                    case (ma[8:7])
                                        2'd0: m_ev_latch <= 1'b1;                            // FF1C00 / FF1E00
                                        2'd1: m_ev_xs <= 1'b1;                               // FF1C80 / FF1E80
                                        2'd2: m_ev_ack1 <= 1'b1;                             // FF1D00 / FF1F00
                                        default: ;                                           // watchdog
                                    endcase
                            endcase
                        if (m_reg == R_YS) m_ev_ys <= 1'b1;
                        if (m_reg == R_AL) m_ev_alw <= 1'b1;
                    end
                    else if (m_reg == R_RSP) m_ev_resp_rd <= 1'b1;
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
                R_EE:   mrd <= {8'h00, ee_unl ? 8'h00 : pr_o[0].a_q};     // /OE inactive while unlocked: unmapped (0)
                R_RSP:  mrd <= {8'h00, s2m_data};
                R_IN:   mrd <= ma[1] ? in_5802 : in_5800;
                R_PAL:  mrd <= {pr_o[9].a_q, pr_o[10].a_q};
                R_PF:   mrd <= {pr_o[3].a_q, pr_o[4].a_q};
                R_PFX, R_RAM: mrd <= {pr_o[11].a_q, pr_o[12].a_q};
                R_AL:   mrd <= {pr_o[7].a_q, pr_o[8].a_q};
                R_MO:   mrd <= {pr_o[5].a_q, pr_o[6].a_q};
                default: mrd <= 16'h0000;
            endcase
            mbst <= B_DONE;
        end
        // end of access = data strobes released (not AS): TAS holds AS low across its read and write
        B_DONE: if (!m_as || !m_ds) mbst <= B_IDLE;
        default: mbst <= B_IDLE;
    endcase
end

wire [2:0] m_ipl = s2m_ready ? 3'd4 : vbl_irq ? 3'd2 : scn_irq ? 3'd1 : 3'd0;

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

/////////////////////////////  JSA II sound board (6502)  /////////////////////////////

// atarijsa2_map: 0000-1FFF RAM, 2000-2001 YM2151, 2800 (mirror 01F9): 2800 OKI status, 2802 command read, 2804 RDIO,
// 2806 IRQ ack; 2A00: 2A00 OKI command, 2A02 response write, 2A04 WRIO (7:6 bank, 3 OKI pin 7, 2 OKI reset (active
// low), 0 YM reset (active low)), 2A06 MIX (3:1 YM volume, 0 OKI volume 1 / 0.5); 3000-3FFF bank; 4000-FFFF ROM.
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
logic  [7:0] wrio;
logic  [7:0] mix;
logic        oki_wr, oki_vrst, oki_pin7;
logic  [7:0] oki_d;
logic        ym_wr;
logic        timed_int;
logic [17:0] tint_cnt;
logic        s_ev_irq_ack;

// RDIO: 7 self test (0: the test line is inverted twice), 6 command pending (active low), 5 response full, 4:3 0,
// 2:0 coins (JSAII port)
wire [7:0] s_rdio = {1'b0, ~m2s_ready, s2m_ready, 2'b00, in_ports[26:24]};
wire [7:0] s_io_d = s_ym ? ym2151_0_o.dout
                  : s_io0 ? (sa[2:1] == 2'd1 ? m2s_data : sa[2:1] == 2'd2 ? s_rdio : sa[2:1] == 2'd0 ? oki_0_o.dout : 8'h00)
                  : 8'hFF;
wire s_romread = srw && (s_rom || s_bank);
wire [21:0] s_rom_a = snd_base + (s_bank ? {8'd0, wrio[7:6], sa[11:0]} : {6'd0, sa});

always_ff @(posedge clk) begin
    s_en         <= 1'b0;
    ym_wr        <= 1'b0;
    oki_wr       <= 1'b0;
    oki_vrst     <= 1'b0;
    if (cpu_rst) oki_pin7 <= 1'b1;                       // PIN7_HIGH at power-on; WRIO bit 3 later (not on sound reset)
    s_ev_cmd_rd  <= 1'b0;
    s_ev_resp_wr <= 1'b0;
    s_ev_irq_ack <= 1'b0;
    if (s_cnt != 5'd31) s_cnt <= s_cnt + 5'd1;
    if (snd_rst) begin
        s_req  <= 1'b0;
        s_have <= 1'b1;
        wrio   <= 8'd0;
        mix    <= 8'hFF;                                 // device_reset: YM 7/7, OKI 1.0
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
                        2'd0: begin oki_wr <= 1'b1; oki_d <= t65_0_o.dout; end
                        2'd1: begin s_ev_resp_wr <= 1'b1; s_ev_d <= t65_0_o.dout; end
                        2'd2: begin
                            wrio     <= t65_0_o.dout;
                            oki_pin7 <= t65_0_o.dout[3];
                            oki_vrst <= !t65_0_o.dout[2];
                        end
                        default: mix <= t65_0_o.dout;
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

logic [2:0] arb;                                         // 0 idle, 1 main, 3 sound, 4 gap
always_ff @(posedge clk) begin
    m_ack <= 1'b0;
    s_ack <= 1'b0;
    if (reset) begin
        arb    <= 3'd0;
        rc_req <= 1'b0;
    end
    else case (arb)
        3'd0:
            if (m_req)      begin rc_req <= 1'b1; rc_bank <= m_bank; rc_a <= m_a;     arb <= 3'd1; end
            else if (s_req) begin rc_req <= 1'b1; rc_bank <= 3'd2;   rc_a <= s_rom_a; arb <= 3'd3; end
        3'd1, 3'd3:
            if (rc_ack) begin
                rc_req <= 1'b0;
                arb_d  <= rc_d;
                s_q    <= rc_d;
                if (arb == 3'd1) m_ack <= 1'b1;
                else s_ack <= 1'b1;
                arb <= 3'd4;
            end
        default: arb <= 3'd0;
    endcase
end

/////////////////////////////  Latches, scroll and interrupts  /////////////////////////////

logic        mobank;                                     // MO RAM bank
logic  [7:0] pf_latch;
logic        pf_latch_v;                                 // a latch value was written since reset
logic [15:0] xsreg, ysreg;                               // x / y scroll registers (value >> 7 = scroll)
logic [30:0] irq_rows;                                   // alpha column 42 bit 15 of each band row (snooped writes)
logic  [8:0] irq_at;                                     // pending scanline interrupt line
logic        irq_pend;
logic        ys_set;                                     // y scroll write seen: override from yo_from
logic  [8:0] ys_val;                                     // its value >> 7 minus the write line
logic  [8:0] ys_from;
wire  [15:0] ys_new = {m_ev_m[1] ? m_ev_w[15:8] : ysreg[15:8], m_ev_m[0] ? m_ev_w[7:0] : ysreg[7:0]};
wire  [15:0] xs_new = {m_ev_m[1] ? m_ev_w[15:8] : xsreg[15:8], m_ev_m[0] ? m_ev_w[7:0] : xsreg[7:0]};
wire  [10:0] al_wa  = ma[11:1];                          // alpha word written (ma still valid one clock after B_IDLE)
logic  [15:0] ys_scan;                                   // y scroll register after the band table scan
logic        ys_scan_v;

always_ff @(posedge clk) begin
    if (snd_rst_cnt != 6'd0) snd_rst_cnt <= snd_rst_cnt - 6'd1;
    snd_reset_pulse <= snd_rst_cnt != 6'd0;
    if (cpu_rst) begin
        vbl_irq    <= 1'b0;
        scn_irq    <= 1'b0;
        irq_pend   <= 1'b0;
        m2s_ready  <= 1'b0;
        s2m_ready  <= 1'b0;
        ee_unl     <= 1'b0;
        halt       <= 1'b0;
        mobank     <= 1'b0;
        pf_latch_v <= 1'b0;
        xsreg      <= 16'd0;
        ysreg      <= 16'd0;
        irq_rows   <= 31'd0;
        ys_set     <= 1'b0;
    end
    else begin
        if (ph == 3'd0 && hc == 9'd0 && vc == 9'd240) vbl_irq <= 1'b1;
        if (m_ev_ack2) vbl_irq <= 1'b0;
        // scanline interrupt: at a band row's first line (alpha column 42 bit 15 set), IRQ1 six lines later at hc 410
        if (ph == 3'd0 && hc == 9'd0 && vc[2:0] == 3'd0 && vc <= 9'd240 && irq_rows[vc[7:3]]) begin
            irq_pend <= 1'b1;
            irq_at   <= vc + 9'd6;
        end
        if (irq_pend && ph == 3'd0 && hc == 9'd410 && vc == irq_at) begin scn_irq <= 1'b1; irq_pend <= 1'b0; end
        if (m_ev_ack1) scn_irq <= 1'b0;
        if (m_ev_alw && al_wa[5:0] == 6'd42 && al_wa[10:6] != 5'd31 && m_ev_m[1]) irq_rows[al_wa[10:6]] <= m_ev_w[15];
        if (m_ev_unlock) ee_unl <= 1'b1;
        if (m_ev_eewr) ee_unl <= 1'b0;                     // 2816: locks after a write
        if (m_ev_halt) halt <= 1'b1;
        else if (ph == 3'd0 && hc == 9'd410) halt <= 1'b0;  // 9/10 of the 912-pixel line
        if (m_ev_bank) mobank <= ma[10];
        if (m_ev_latch) begin pf_latch <= m_ev_w[7:0]; pf_latch_v <= 1'b1; end
        if (m_ev_xs) xsreg <= xs_new;
        if (m_ev_ys) begin                                 // y scroll write at line v (> 239: 0): line v + 1 on = value - v
            ysreg   <= ys_new;
            ys_set  <= 1'b1;
            ys_val  <= ys_new[15:7] - (vblank ? 9'd0 : vc);
            ys_from <= vblank ? 9'd0 : vc + 9'd1;
        end
        else if (ys_scan_v) begin
            ysreg  <= ys_scan;
            ys_set <= ys_set && crt_flip;                  // CRT flip renders the lower lines first: keep the last split
        end
        if (m_ev_cmd) begin m2s_data <= m_ev_d; m2s_ready <= 1'b1; end
        if (s_ev_cmd_rd) m2s_ready <= 1'b0;
        if (s_ev_resp_wr) begin s2m_data <= s_ev_d; s2m_ready <= 1'b1; end
        if (m_ev_resp_rd) s2m_ready <= 1'b0;
        if (m_ev_sndrst) begin                             // sound reset: 64-clock pulse to the 6502, clear the response
            snd_rst_cnt <= 6'd63;
            s2m_ready   <= 1'b0;
        end
    end
end

// Band table: at line 250 (engine idle between line 239 and line 0's render at 259) the alpha RAM's second port scans
// the command columns 42-63 of the 31 band rows; band k's base (map line = display line + base) = the last command's
// value >> 7 minus 8k, else the previous band's base; band 0 starts from the y scroll register (line-0 reload).
logic        bt_run;
logic  [4:0] bt_row;                                     // read being issued: row, column (0 = all issued)
logic  [5:0] bt_col;
logic        bt_rd;                                      // a read was issued last clock (data now on alq_b)
logic  [4:0] bt_rrow;
logic        bt_rlast;                                   // ... and it was column 63
logic  [8:0] bt_cur;                                     // base so far
logic        bt_cmd;                                     // the row being read had a command
logic [15:0] bt_last;                                    // last command word (the y scroll register after the frame)
logic        bt_lastv;
logic  [8:0] bt_base [0:31];
logic [31:0] bt_cmdm;                                    // bands with a command
wire  [15:0] alq_b = {pr_o[7].b_q, pr_o[8].b_q};
wire         bt_go = ph == 3'd0 && hc == 9'd0 && vc == 9'd250;
wire         bt_hit = bt_rd && alq_b[3:0] == 4'hD;       // command 0x0D: new base
wire  [8:0]  bt_curn = bt_hit ? alq_b[15:7] - {1'b0, bt_rrow, 3'b000} : bt_cur;

always_ff @(posedge clk) begin
    bt_rd     <= 1'b0;
    ys_scan_v <= 1'b0;
    if (cpu_rst) bt_run <= 1'b0;
    else if (!bt_run) begin
        if (bt_go) begin
            bt_run   <= 1'b1;
            bt_row   <= 5'd0;
            bt_col   <= 6'd42;
            bt_cur   <= ysreg[15:7];
            bt_cmd   <= 1'b0;
            bt_lastv <= 1'b0;
        end
    end
    else begin
        if (bt_col != 6'd0) begin
            bt_rd    <= 1'b1;
            bt_rrow  <= bt_row;
            bt_rlast <= bt_col == 6'd63;
            if (bt_col == 6'd63) begin bt_col <= bt_row == 5'd30 ? 6'd0 : 6'd42; bt_row <= bt_row + 5'd1; end
            else bt_col <= bt_col + 6'd1;
        end
        if (bt_hit) begin bt_last <= alq_b; bt_lastv <= 1'b1; end
        if (bt_rd) begin
            bt_cur <= bt_curn;
            bt_cmd <= bt_rlast ? 1'b0 : bt_cmd | bt_hit;
            if (bt_rlast) begin
                bt_base[bt_rrow] <= bt_curn;
                bt_cmdm[bt_rrow] <= bt_cmd | bt_hit;
                if (bt_rrow == 5'd30) begin
                    bt_run      <= 1'b0;
                    bt_base[31] <= bt_curn;
                    bt_cmdm[31] <= 1'b0;
                    ys_scan     <= bt_hit ? alq_b : bt_lastv ? bt_last : ysreg;
                    ys_scan_v   <= 1'b1;
                end
            end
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

    oki_0_i       = '0;                                  // reset only at power-on / board reset, not on a sound reset
    oki_0_i.reset = cpu_rst;
    oki_0_i.cen   = oki_cen;
    oki_0_i.pin7  = oki_pin7;
    oki_0_i.vrst  = oki_vrst;
    oki_0_i.wr    = oki_wr;
    oki_0_i.din   = oki_d;
end

// mono x 0.8: YM2151 0.60 x (L + R) x (mix[3:1] / 7) = 281 per step / 4096; OKI 0.75 x (sample / 65536) x 32768 x
// (mix[0] ? 1 : 0.5) x CT1 = 1229 / 614 per unit / 4096 (shift-add, no multiplier)
logic signed [31:0] ym_m, ok_m;
always_ff @(posedge clk) begin
    ym_m <= k281(ymsum(ym2151_0_o.left, ym2151_0_o.right, mix[3:1]));
    ok_m <= !ym2151_0_o.ct1 ? 32'sd0 : koki(oki_0_o.sample, mix[0]);
    audio_l <= sat16((ym_m + ok_m) >>> 12);
    audio_r <= sat16((ym_m + ok_m) >>> 12);
end

function automatic [15:0] sat16(input signed [31:0] v);
    sat16 = v > 32'sd32767 ? 16'h7FFF : v < -32'sd32768 ? 16'h8000 : v[15:0];
endfunction

function automatic signed [19:0] ymsum(input signed [15:0] l, input signed [15:0] r, input [2:0] g);
    logic signed [19:0] s;
    s = $signed({{4{l[15]}}, l}) + $signed({{4{r[15]}}, r});
    ymsum = (g[0] ? s : 20'sd0) + (g[1] ? s <<< 1 : 20'sd0) + (g[2] ? s <<< 2 : 20'sd0);
endfunction

// x * 281 (256 + 16 + 8 + 1)
function automatic signed [31:0] k281(input signed [19:0] v);
    logic signed [31:0] x;
    x = $signed({{12{v[19]}}, v});
    k281 = (x <<< 8) + (x <<< 4) + (x <<< 3) + x;
endfunction

// OKI sample x 1229 (1024 + 128 + 64 + 8 + 4 + 1) or half of it
function automatic signed [31:0] koki(input signed [19:0] s, input full);
    logic signed [31:0] x, p;
    x = $signed({{12{s[19]}}, s});
    p = (x <<< 10) + (x <<< 7) + (x <<< 6) + (x <<< 3) + (x <<< 2) + x;
    koki = full ? p : p >>> 1;
endfunction

/////////////////////////////  Video engine glue  /////////////////////////////

// The shared video engine renders in its wide-raster mode with a 4-slot ring:
//   block 13 {0, slot, x}: playfield {colour4, pen4} (opaque, every pixel)
//   block 13 {1, slot, x}: motion objects {colour[2:0], pen5}, 0 = none (cleared by the display as it reads)
//   block 14 {slot, x}: motion object {colour[3], priority[1:0]} (written with the MO pixel)
//   block 17 {slot, x}: alpha {0, drawn, colour4, pen2}
// The row counter base of the line being rendered (band table + y scroll override) is yb; the playfield and the MO
// use it, x scroll = x scroll register >> 7 (source pixels; MO x in wide pixels = 2 x that).
// The base is computed one line ahead and registered (no long path into the engine): ybr = base of the next line to
// render (engine rnext, CRT flip applied), registered every clock; the engine's first state after a line start (S0,
// SLIP address) still sees it, and it is held in yb_line from then on for the rest of the line.
wire  [7:0] gyr   = ve_o.gy;                                         // game line being rendered
wire  [7:0] gnx   = crt_flip ? 8'd239 - ve_o.rnext : ve_o.rnext;     // game line of the next render
wire        ov_on = ys_set && {1'b0, gnx} >= ys_from && !(|(bt_cmdm & band_mask(ys_from, gnx)));
logic [8:0] ybr, yb_line;
always_ff @(posedge clk) begin
    ybr <= ov_on ? ys_val : bt_base[gnx[7:3]];
    if (ve_o.qst == atari_video_pkg::VQ_S0) yb_line <= ybr;
end
wire  [8:0] yb    = ve_o.qst == atari_video_pkg::VQ_S0 ? ybr : yb_line;

// bands k with from <= 8k <= g: a command there (loaded after the write) ends the override
function automatic [31:0] band_mask(input [8:0] from, input [7:0] g);
    for (int k = 0; k < 32; k++) band_mask[k] = ({k[5:0], 3'b000} >= from) && ({k[5:0], 3'b000} <= {1'b0, g});
endfunction

wire [15:0] pfq   = {pr_o[3].b_q, pr_o[4].b_q};
wire [15:0] mw0   = ve_o.w0, mw1 = ve_o.w1, mw2 = ve_o.w2, mw3 = ve_o.w3;
wire  [8:0] xs9   = xsreg[15:7];
wire  [4:0] m_h1  = {1'b0, mw3[3:0]} + 5'd1;                         // height in tiles, 1-16
wire  [8:0] m_row = {1'b0, gyr} + mw3[15:7] + yb + {1'b0, m_h1, 3'b000};
// tile row r x width (shift-add: at most 15 x 8 = 120)
function automatic [6:0] rowk(input [3:0] r, input [2:0] w);
    logic [6:0] k;
    k = {4'd0, w} + 7'd1;
    rowk = (r[0] ? k : 7'd0) + (r[1] ? {k[5:0], 1'b0} : 7'd0) + (r[2] ? {k[4:0], 2'b00} : 7'd0)
         + (r[3] ? {k[3:0], 3'b000} : 7'd0);
endfunction
// tile codes modulo the 0x5000 tiles of each region
function automatic [14:0] tmod(input [15:0] c);
    tmod = c >= 16'hA000 ? 15'(c - 16'hA000) : c >= 16'h5000 ? 15'(c - 16'h5000) : c[14:0];
endfunction
wire [14:0] m_tc  = tmod({1'b0, ve_o.t_code} + {12'd0, ve_o.m_txh, ve_o.m_tx[2:1]});
wire [14:0] pf_tc = tmod({1'b0, pfq[14:0]});
wire  [9:0] m_x   = mw2[15:6] - {ve_o.xscr_lat, 1'b0};               // the line's captured x scroll (k_lcap)
wire  [8:0] pf_ml = {1'b0, gyr} + yb;                                // playfield map line of the line being rendered

always_comb begin
    ve_i            = '0;
    ve_i.en         = ee_done && !bt_run;
    ve_i.vc         = dvc;
    ve_i.line_start = line_start;
    ve_i.k_wide     = 1'b1;
    ve_i.k_ring4    = 1'b1;
    ve_i.k_lcap     = 2'b01;                                         // x scroll captured per game line (display - 3)
    ve_i.lcap_k     = 3'd3;
    ve_i.k_alpha    = 1'b1;
    ve_i.k_adly8    = 1'b1;
    ve_i.k_a2lin    = 1'b1;
    ve_i.k_slip     = 2'd1;
    ve_i.k_ybl      = 1'b1;
    ve_i.k_wpf      = 2'd2;                                          // packed 4 bpp, two half-regions
    ve_i.k_wpinv    = 1'b1;                                          // playfield region inverted
    ve_i.k_wmo      = 2'd0;                                          // planar
    ve_i.k_mo16     = 1'b1;
    ve_i.k_mo5      = 1'b1;
    ve_i.k_wait     = 1'b1;
    ve_i.xscr       = xs9;
    ve_i.yb         = yb;
    ve_i.pf_tk_a    = tiles_base + {3'd0, pf_tc, pf_ml[2], 3'b000};          // the engine sets t_row with this request
    ve_i.pf_tk_s    = 20'h50000;
    ve_i.pf_attr    = {pr_o[12].b_q[3:0], 4'd0};                     // extension low byte: colour
    ve_i.t_tk_a     = obj_base + {3'd0, m_tc, ve_o.t_row[2], 3'b000};
    ve_i.t_tk_a2    = obj_base + 22'h140800 + {3'd0, m_tc, ve_o.t_row[2], 3'b000};   // plane 4: stored 0x800 further
    ve_i.t_tk_s     = 20'h50000;
    ve_i.m_vis      = m_row < {1'b0, m_h1, 3'b000};
    ve_i.m_r        = m_row[2:0];
    ve_i.m_code     = tmod({1'b0, mw1[14:0]} + {9'd0, rowk(m_row[6:3], mw3[6:4])});
    ve_i.m_w        = {mw3[5:4], 1'b1};                              // halves - 1 = 2 x width - 1 = 2 w + 1
    ve_i.m_wh       = mw3[6];
    ve_i.m_xw       = m_x;
    ve_i.m_hf       = mw1[15];
    ve_i.m_attr     = {mw2[2:0], 5'd0};
    ve_i.m_pri      = {mw2[3], mw2[5:4]};
    ve_i.m_link     = {2'b00, mw0[7:0]};
    ve_i.a_hi       = 1'b0;
    ve_i.a_opq      = ve_o.aw[15];
    ve_i.a_col      = ve_o.aw[14:11];
end
assign tk_dsc_en   = 1'b0;
assign tk_dsc_base = 22'd0;
wire [10:0] a_code = ve_o.aw[10:0] ^ 11'h400;
always_comb gw_a0 = {a_code, ve_o.agy[2:0], ve_o.a_lo};             // alpha char row byte: code * 16 + 2 y (+ 1)

/////////////////////////////  Display  /////////////////////////////

// Per wide pixel (3 clocks, sp = ph % 3), pipelined: sp 0 line buffer address (playfield layer; alpha / MO hi blocks),
// sp 1 MO layer address, sp 2 playfield / alpha / MO hi data, next sp 0 MO data (the entry is cleared by the write at
// that clock), sp 1 merge -> palette address, sp 2 palette read, RGB out at the following sp 2. Output = the pixel
// addressed two pixels earlier.
logic [9:0] lb_rx;
logic       lb_mo;
logic [7:0] pf8, al8, mo8;
logic [2:0] mh3;
logic [10:0] pal_a;
logic       mo_clr;

wire  [2:0] sp3   = ph >= 3'd3 ? ph - 3'd3 : ph;
wire  [1:0] sp    = sp3[1:0];
wire  [9:0] wx    = {hc, ph >= 3'd3};
wire  [9:0] ox    = wx >= 10'd2 ? wx - 10'd2 : wx + 10'd910;
wire [15:0] pal_q = {pr_o[9].b_q, pr_o[10].b_q};

// merge (GAL equations): o17 = playfield pen bit 3 and colour bits 3:2; condition by MO priority
wire  [4:0] mopix = mo8[4:0];
wire  [1:0] mopri = mh3[1:0];
wire  [3:0] pfcol = pf8[7:4];
wire        o17   = pf8[7] && pf8[6] && pf8[3];
wire        mcond = (mopri == 2'd0 && !o17) || (mopri == 2'd1 && !pfcol[3]) || (mopri[1] && pfcol[3:2] == 2'b00) || !pf8[3];
wire        mo_on = mopix >= 5'd2 && mcond;
wire        shad  = mopix == 5'd1 && mcond;
wire [10:0] merged = al8[6] ? {5'b01100, al8[5:0]}                          // alpha: 0x300 + colour * 4 + pen
                   : mo_on ? {2'b00, mh3[2], mo8}                            // MO: colour * 32 + pen
                   : {shad, 2'b10, pf8};                                    // playfield 0x200 + entry (+ shadow 0x400)

always_ff @(posedge clk) begin
    ce_pix <= sp == 2'd2;
    case (sp)
        2'd0: begin
            mo8    <= pr_o[13].b_q;                                         // MO layer of the pixel addressed last
            mo_clr <= 1'b0;
            lb_rx  <= crt_flip ? 10'd671 - wx : wx;
            lb_mo  <= 1'b0;
        end
        2'd1: begin
            pal_a <= merged;
            lb_mo <= 1'b1;
        end
        default: begin
            pf8    <= pr_o[13].b_q;
            al8    <= pr_o[17].b_q;
            mh3    <= pr_o[14].b_q[2:0];
            mo_clr <= !dvblank && wx < 10'd672;              // visible only: vblank lines alias slots being rendered ahead
            video_hblank <= ox >= 10'd672;
            video_vblank <= dvblank;
            video_hs     <= hc >= hs_at && hc < hs_at + 9'd32;
            video_vs     <= dvc >= vs_at && dvc < vs_at + 9'd3;
            if (ox >= 10'd672 || dvblank) {video_r, video_g, video_b} <= 24'd0;
            else begin
                video_r <= {pal_q[14:10], pal_q[15], pal_q[14:13]};
                video_g <= {pal_q[9:5],   pal_q[15], pal_q[9:8]};
                video_b <= {pal_q[4:0],   pal_q[15], pal_q[4:3]};
            end
        end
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
    // 1 / 2: program word cache data (hi / lo) at ma[15:1]; 16: its line tags at ma[15:3] (cleared after reset)
    pr_i[1].a_addr  = {1'b0, ma[15:1]};  pr_i[1].a_d  = pc_d[15:8];  pr_i[1].a_we  = pc_we;
    pr_i[2].a_addr  = {1'b0, ma[15:1]};  pr_i[2].a_d  = pc_d[7:0];   pr_i[2].a_we  = pc_we;
    pr_i[16].a_addr = {3'd0, ee_done ? ma[15:3] : ee_i};
    pr_i[16].a_d    = ee_done ? pc_t : 8'h00;
    pr_i[16].a_we   = ee_done ? pc_we : 1'b1;
    // 3 / 4: playfield 64 x 64 (scan columns); B = video engine
    pr_i[3].a_addr = {4'd0, ma[12:1]};  pr_i[3].a_d = md[15:8];  pr_i[3].a_we = m_we_hi && m_reg == R_PF;
    pr_i[4].a_addr = {4'd0, ma[12:1]};  pr_i[4].a_d = md[7:0];   pr_i[4].a_we = m_we_lo && m_reg == R_PF;
    pr_i[3].b_addr = {4'd0, ve_o.pf_col, ve_o.pf_row};
    pr_i[4].b_addr = {4'd0, ve_o.pf_col, ve_o.pf_row};
    // 5 / 6: MO RAM (2 banks x 256 entries x 4 words); B = engine (selected bank, entry = 4 consecutive words)
    pr_i[5].a_addr = {5'd0, ma[11:1]};  pr_i[5].a_d = md[15:8];  pr_i[5].a_we = m_we_hi && m_reg == R_MO;
    pr_i[6].a_addr = {5'd0, ma[11:1]};  pr_i[6].a_d = md[7:0];   pr_i[6].a_we = m_we_lo && m_reg == R_MO;
    pr_i[5].b_addr = {5'd0, mobank, ve_o.mo_l[7:0], ve_o.mo_w};
    pr_i[6].b_addr = {5'd0, mobank, ve_o.mo_l[7:0], ve_o.mo_w};
    // 7 / 8: alpha 64 x 31 + SLIP (words 7C0-7FF); B = engine, or the band table scan (engine idle)
    pr_i[7].a_addr = {5'd0, ma[11:1]};  pr_i[7].a_d = md[15:8];  pr_i[7].a_we = m_we_hi && m_reg == R_AL;
    pr_i[8].a_addr = {5'd0, ma[11:1]};  pr_i[8].a_d = md[7:0];   pr_i[8].a_we = m_we_lo && m_reg == R_AL;
    pr_i[7].b_addr = bt_run ? {5'd0, bt_row, bt_col} : {5'd0, ve_al_rb};
    pr_i[8].b_addr = bt_run ? {5'd0, bt_row, bt_col} : {5'd0, ve_al_rb};
    // 9 / 10: palette 2048 words; B = display
    pr_i[9].a_addr  = {5'd0, ma[11:1]};  pr_i[9].a_d  = md[15:8];  pr_i[9].a_we  = m_we_hi && m_reg == R_PAL;
    pr_i[10].a_addr = {5'd0, ma[11:1]};  pr_i[10].a_d = md[7:0];   pr_i[10].a_we = m_we_lo && m_reg == R_PAL;
    pr_i[9].b_addr  = {5'd0, pal_a};
    pr_i[10].b_addr = {5'd0, pal_a};
    // 11 / 12: playfield extension (words 0-4095) and RAM FFE000 (words 4096-8191); a playfield write also writes the
    // latch into the extension low byte; B = engine (playfield colour)
    pr_i[11].a_addr = {3'd0, m_reg == R_RAM, ma[12:1]};
    pr_i[11].a_d    = md[15:8];
    pr_i[11].a_we   = m_we_hi && (m_reg == R_PFX || m_reg == R_RAM);
    pr_i[12].a_addr = {3'd0, m_reg == R_RAM, ma[12:1]};
    pr_i[12].a_d    = m_reg == R_PF ? pf_latch : md[7:0];
    pr_i[12].a_we   = (m_we_lo && (m_reg == R_PFX || m_reg == R_RAM)) || (m_we && m_reg == R_PF && pf_latch_v);
    pr_i[12].b_addr = {4'd0, ve_o.pf_col, ve_o.pf_row};
    // 15: JSA 6502 RAM 8 KB
    pr_i[15].a_addr = {3'd0, sa[12:0]};  pr_i[15].a_d = t65_0_o.dout;  pr_i[15].a_we = s_ram_we;
    // 13: playfield / MO line buffers {layer, slot, x}; A = engine draw stage, B = display (clears MO entries)
    pr_i[13].a_addr = {3'd0, ve_o.lb_a[9], ve_o.slot[1:0], ve_o.lb_xh, ve_o.lb_a[8:0]};
    pr_i[13].a_d    = ve_o.lb_d;
    pr_i[13].a_we   = ve_o.lb_we;
    pr_i[13].b_addr = {3'd0, lb_mo, dvc[1:0], lb_rx};
    pr_i[13].b_d    = 8'd0;
    pr_i[13].b_we   = mo_clr;
    // 14: MO {colour bit 3, priority} line buffers {slot, x}
    pr_i[14].a_addr = {4'd0, ve_o.slot[1:0], ve_o.lb_xh, ve_o.lb_a[8:0]};
    pr_i[14].a_d    = {5'd0, ve_o.lb_p};
    pr_i[14].a_we   = ve_o.lb_we && ve_o.lb_a[9];
    pr_i[14].b_addr = {4'd0, dvc[1:0], lb_rx};
    // 17: alpha line buffers {slot, x}; A = alpha renderer, B = display
    pr_i[17].a_addr = {4'd0, ve_o.slot[1:0], ve_o.al_xh, ve_o.al_x};
    pr_i[17].a_d    = ve_o.al_d;
    pr_i[17].a_we   = ve_o.al_we;
    pr_i[17].b_addr = {4'd0, dvc[1:0], lb_rx};
end

/* verilator lint_off UNUSED */
wire unused = ^{game_cfg, in_ports, m68k_0_o, pr_o, mw0[15:8], mw2, mw3, ve_o, t65_0_o.sync, ym2151_0_o.ct2, wrio, mix,
                oki_0_o.idle, oki_0_o.rom_addr, oki_0_o.rom_rd, oki_0_o.sample_ce, m_ev_d, irq_at};
/* verilator lint_on UNUSED */

endmodule
