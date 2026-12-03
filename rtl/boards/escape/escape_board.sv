//============================================================================
//  escape_board.sv - Atari Escape board (Escape from the Planet of the Robot Monsters) on the Atari68K pools
//  Copyright (C) 2026 Rodimus
//  Based on MAME atari/eprom.cpp and atari/atarijsa.cpp (Aaron Giles, BSD-3-Clause)
//
//  Boards never instantiate a CPU, sound chip, ROM store or board RAM: this board drives the pool ports
//  (rtl/atari68k_dispatcher.sv, Pool contract in Claude/atari68k_core_2026-11-22.md).
//
//  Clock: clock set 0 = 42.954545 MHz = 3 x 14.318181 MHz. ph = clk / 6: both 68000s 7.16 MHz (cen_p ph 0, cen_n
//  ph 3), pixel 7.16 MHz; clk / 24 = 1.79 MHz (6502 cycle minimum), clk / 12 = 3.58 MHz (YM2151). Raster 456 x 262,
//  visible 336 x 240. Submodel 0 = eprom / eprom2 (2 x 68000, JSA I: YM2151 + TMS5220C, POKEY removed, ADC0809);
//  1 = klaxp1 / klaxp2 (1 x 68000, no ADC, 256 KB sprite / playfield tiles, JSA II: YM2151 + OKI M6295); 2 = guts (its
//  own map with video at FF0000, own playfield tile ROM, own MO format and merge, ADC0809, JSA II). On 1 / 2 the latch
//  at 360011 does nothing (eprom_latch_w acts only with the extra CPU): intensity 0, video on.
//  Pools used:
//    m68k_0 / m68k_1  main / extra 68000 (68010 build / 68000 build); autovectored: IRQ4 VBLANK (both), IRQ6 JSA (main)
//    t65_0, ym2151_0, tms5220rsws_0, adc_0     JSA I sound board, ADC0809 (sticks)
//    oki_0                                   JSA II OKI M6295 (klaxp, guts; ROM through the dispatcher)
//    ROM cache        banks 0 / 1 main hi / lo, 3 / 4 extra hi / lo (its 060000-07FFFF window = main ROM), 2 6502;
//                     one board arbiter (main, extra, sound)
//    gfx window       alpha chars at window 0x0000
//    RAM blocks       0 EEPROM 2804, 1/2 shared RAM 64 KB (A main, B extra), 3/4 playfield, 5/6 motion objects,
//                     7/8 alpha + SLIP + scroll, 9/10 palette (2048), 11/12 RAM 3F5000, 13/14 playfield_ext,
//                     15 6502 RAM 8 KB, 16 PF + MO line buffers, 17 alpha line buffers, 18 MO priority line buffers
//  Video: playfield + motion objects from the tile cache (DDR3), alpha from the gfx window, GAL merge + stain.
//  TMS5220 squeak (wrio bit 3) not modelled: the pool slot runs at 650.826 kHz.
//============================================================================

module escape_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    input  logic [255:0] game_cfg,
    output logic        ce_pix,

    input  logic [47:0] in_ports,          // 260000 hi / 260010 lo / 260010 hi / JSAI (gen_mra _E)
    input  logic [31:0] stick,             // {P2 Y, P2 X, P1 Y, P1 X}, signed, left / up negative

    output chip_pool_pkg::m68k_i_t         m68k_0_i,
    input  chip_pool_pkg::m68k_o_t         m68k_0_o,
    output logic        m68k_0_cen_p,
    output logic        m68k_0_cen_n,
    output chip_pool_pkg::m68k_i_t         m68k_1_i,
    input  chip_pool_pkg::m68k_o_t         m68k_1_o,
    output logic        m68k_1_cen_p,
    output logic        m68k_1_cen_n,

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
    output chip_pool_pkg::tms5220rsws_i_t  tms5220rsws_0_i,
    input  chip_pool_pkg::tms5220rsws_o_t  tms5220rsws_0_o,
    output chip_pool_pkg::adc0808_i_t      adc_0_i,
    input  chip_pool_pkg::adc0808_o_t      adc_0_o,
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
always_ff @(posedge clk) begin
    ph    <= ph == 3'd5 ? 3'd0 : ph + 3'd1;
    div24 <= div24 == 5'd23 ? 5'd0 : div24 + 5'd1;
end

wire run    = ~pause;
wire ce_179 = run && div24 == 5'd0;
wire ce_358 = run && (div24 == 5'd0 || div24 == 5'd12);
assign m68k_0_cen_p = run && ph == 3'd0;
assign m68k_0_cen_n = run && ph == 3'd3;
assign m68k_1_cen_p = run && ph == 3'd0;
assign m68k_1_cen_n = run && ph == 3'd3;

wire [1:0] submodel = game_cfg[1:0];
wire       is_ep = submodel == 2'd0;                     // eprom / eprom2
wire       is_kx = submodel == 2'd1;                     // klaxp1 / klaxp2
wire       is_gt = submodel == 2'd2;                     // guts
wire       jsa2  = !is_ep;                               // JSA II sound board

// OKI M6295 clock: 3.579545 MHz / 3 = clk / 36
logic [5:0] oki_div = 6'd0;
always_ff @(posedge clk) oki_div <= oki_div == 6'd35 ? 6'd0 : oki_div + 6'd1;
wire oki_cen = run && oki_div == 6'd0;

/////////////////////////////  Reset-time init  /////////////////////////////

// After reset: EEPROM (block 0) filled with 0xFF unless a saved NVRAM was loaded, and the shared-RAM sync word
// (160000 + CC00) cleared; CPUs held until done
logic       ee_done = 1'b0;
logic [9:0] ee_i;
always_ff @(posedge clk) begin
    if (reset) begin
        ee_done <= 1'b0;
        ee_i    <= 10'd0;
    end
    else if (!ee_done) begin
        ee_i <= ee_i + 10'd1;
        if (ee_i == 10'd512) ee_done <= 1'b1;
    end
end
wire ee_fill = !ee_done && !ee_i[9] && !nv_loaded;      // 0-511: EEPROM fill
wire sync_clr = !ee_done && ee_i == 10'd512;             // 512: sync word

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

/////////////////////////////  Shared state and events  /////////////////////////////

logic        vbl_irq;                                    // IRQ4, both CPUs
logic        m2s_ready, s2m_ready;                       // JSA command (main -> 6502) / response (6502 -> main)
logic  [7:0] m2s_data, s2m_data;
logic        ee_unl;
logic  [7:0] latch = 8'h01;                              // 360011: bit 0 extra CPU run, 4:1 intensity, 5 video disable
logic        snd_reset_pulse;                            // stretched: the 6502 only samples reset on its enable
logic  [5:0] snd_rst_cnt;

// events from the two 68000 bus FSMs and the 6502 (1-clk)
logic        m_ev_ack, m_ev_latch, m_ev_sndrst, m_ev_cmd, m_ev_resp_rd, m_ev_unlock, m_ev_eewr, m_ev_adc;
logic        x_ev_ack, x_ev_latch, x_ev_sndrst, x_ev_cmd, x_ev_resp_rd, x_ev_adc;
logic  [7:0] m_ev_d, x_ev_d;
logic  [1:0] m_ev_ch, x_ev_ch;
logic        s_ev_cmd_rd, s_ev_resp_wr;
logic  [7:0] s_ev_d;

wire extra_rst = cpu_rst | ~latch[0] | !is_ep;            // klaxp / guts have no extra CPU

// shared-RAM lock ("Shared RAM lock" below): a CPU waits in B_IDLE while the other owns shared RAM
logic        m_shr_hold, x_shr_hold;

/////////////////////////////  68000 address decode  /////////////////////////////

// main_map (eprom.cpp): 000000-09FFFF ROM, 0E0000 EEPROM, 160000 shared RAM, 1F0000 EEPROM unlock, 260000 inputs /
// ADC / JSA response, 2E0000 watchdog, 360000 IRQ ack / latch / sound reset / command, 3E0000 palette, 3F0000 video.
// extra_map: 000000-07FFFF ROM, 160000 shared RAM, the 260000 / 360000 registers (no EEPROM, palette, video).
// guts_map: as main_map, but the video at FF0000 playfield_ext, FF8000 playfield, FFA000 MO, FFC000 alpha + SLIP,
// FFD000-FFFFFF RAM (same pool blocks).
localparam [3:0] R_NONE = 4'd0, R_ROM = 4'd1, R_EE = 4'd2, R_SHR = 4'd3, R_UNL = 4'd4, R_IN = 4'd5, R_CTL = 4'd6,
                 R_PAL = 4'd7, R_PF = 4'd8, R_MO = 4'd9, R_AL = 4'd10, R_RAM = 4'd11, R_PFX = 4'd12, R_WD = 4'd13;
function automatic [3:0] decode(input [23:1] a, input main, input guts);
    decode = R_NONE;
    if (a[23:20] == 4'h0 && (main ? a[19:17] <= 3'd4 : !a[19])) decode = R_ROM;
    else if (main && a[23:10] == 14'h0380)                    decode = R_EE;      // 0E0000-0E03FF
    else if (a[23:16] == 8'h16)                               decode = R_SHR;
    else if (main && a[23:16] == 8'h1F)                       decode = R_UNL;
    else if (a[23:16] == 8'h26 && a[15:6] == 10'd0)           decode = R_IN;
    else if (main && a[23:16] == 8'h2E)                       decode = R_WD;
    else if (a[23:16] == 8'h36 && a[15:6] == 10'd0)           decode = R_CTL;
    else if (main && a[23:12] == 12'h3E0)                     decode = R_PAL;
    else if (main && guts && a[23:16] == 8'hFF)
        case (a[15:12])
            4'h0, 4'h1: decode = R_PFX;
            4'h8, 4'h9: decode = R_PF;
            4'hA, 4'hB: decode = R_MO;
            4'hC:       decode = R_AL;
            4'hD, 4'hE, 4'hF: decode = R_RAM;
            default:    decode = R_NONE;
        endcase
    else if (main && !guts && a[23:16] == 8'h3F)
        case (a[15:12])
            4'h0, 4'h1: decode = R_PF;
            4'h2, 4'h3: decode = R_MO;
            4'h4:       decode = R_AL;
            4'h5, 4'h6, 4'h7: decode = R_RAM;
            4'h8, 4'h9: decode = R_PFX;
            default:    decode = R_NONE;
        endcase
endfunction

wire [21:0] mhi_base = {game_cfg[17:8], 12'h000};        // maincpu_hi page (game_cfg bytes 1-2)
wire [21:0] mlo_base = {game_cfg[33:24], 12'h000};       // maincpu_lo (bytes 3-4)
wire [21:0] xhi_base = {game_cfg[49:40], 12'h000};       // extra_hi (bytes 5-6)
wire [21:0] xlo_base = {game_cfg[65:56], 12'h000};       // extra_lo (bytes 7-8)
wire [21:0] snd_base = {game_cfg[81:72], 12'h000};       // snd (bytes 9-10)
wire [21:0] tiles_base = {game_cfg[177:168], 12'h000};   // tiles (bytes 21-22): guts playfield tile ROM

// 260010 low byte: VBLANK (active low), service, JSA response / command buffers full (active low), ADC EOC (klaxp: no
// ADC, bit 4 unused = 1)
wire [7:0] in_260010_lo = {in_ports[15:13], is_kx | adc_0_o.eoc, ~m2s_ready, ~s2m_ready, in_ports[9], ~vblank};

/////////////////////////////  Main CPU bus  /////////////////////////////

wire [23:1] ma   = m68k_0_o.a[23:1];
wire        m_as = !m68k_0_o.as_n;
wire        m_ds = !m68k_0_o.uds_n || !m68k_0_o.lds_n;
wire        m_rw = m68k_0_o.rw;
wire [15:0] md   = m68k_0_o.d[15:0];
wire        m_iack = m68k_0_o.fc == 3'b111;
wire  [3:0] m_reg  = decode(ma, 1'b1, is_gt);
// program region 0xA0000 on every set; loaded: eprom all, klaxp 000000-01FFFF, guts 000000-03FFFF; the rest reads 0
wire        m_romfill = is_kx ? ma[19:17] != 3'd0 : is_gt ? ma[19:18] != 2'd0 : 1'b0;

localparam [2:0] B_IDLE = 3'd0, B_ROMHI = 3'd1, B_ROMGAP = 3'd2, B_ROMLO = 3'd3, B_RAM = 3'd4, B_RAM2 = 3'd5,
                 B_DONE = 3'd7;
logic  [2:0] mbst = B_IDLE;
logic [15:0] mrd;
logic        m_we;                                       // pool write, first clock of B_RAM
logic        m_req, m_ack;
logic  [2:0] m_bank;
logic [21:0] m_a;
logic  [7:0] arb_d;

always_ff @(posedge clk) begin
    m_we <= 1'b0;
    {m_ev_ack, m_ev_latch, m_ev_sndrst, m_ev_cmd, m_ev_resp_rd, m_ev_unlock, m_ev_eewr, m_ev_adc} <= 8'd0;
    if (cpu_rst) begin
        mbst  <= B_IDLE;
        m_req <= 1'b0;
    end
    else case (mbst)
        B_IDLE:
            if (m_as && !m_iack && m_ds && !m_shr_hold) begin
                if (m_reg == R_ROM && m_rw && !m_romfill) begin
                    m_bank <= 3'd0;
                    m_a    <= mhi_base + {3'd0, ma[19:1]};
                    m_req  <= 1'b1;
                    mbst   <= B_ROMHI;
                end
                else begin
                    m_we <= !m_rw && m_reg != R_EE;
                    if (!m_rw) begin
                        if (m_reg == R_EE && ee_unl && !m68k_0_o.lds_n) begin m_we <= 1'b1; m_ev_eewr <= 1'b1; end
                        if (m_reg == R_UNL) m_ev_unlock <= 1'b1;
                        if (m_reg == R_CTL)
                            case (ma[5:4])
                                2'd0: m_ev_ack <= 1'b1;
                                2'd1: if (!m68k_0_o.lds_n) begin m_ev_latch <= 1'b1; m_ev_d <= md[7:0]; end
                                2'd2: m_ev_sndrst <= 1'b1;
                                default: if (!m68k_0_o.lds_n) begin m_ev_cmd <= 1'b1; m_ev_d <= md[7:0]; end
                            endcase
                    end
                    else if (m_reg == R_IN) begin
                        if (ma[5:4] == 2'd2 && !is_kx) begin m_ev_adc <= 1'b1; m_ev_ch <= ma[2:1]; end   // ADC read
                        if (ma[5:4] == 2'd3) m_ev_resp_rd <= 1'b1;                                  // 260031
                    end
                    mbst <= B_RAM;
                end
            end
        B_ROMHI:
            if (m_ack) begin
                mrd[15:8] <= arb_d;
                m_req     <= 1'b0;
                mbst      <= B_ROMGAP;
            end
        B_ROMGAP: begin
            m_bank <= 3'd1;
            m_a    <= mlo_base + {3'd0, ma[19:1]};
            m_req  <= 1'b1;
            mbst   <= B_ROMLO;
        end
        B_ROMLO:
            if (m_ack) begin
                mrd[7:0] <= arb_d;
                m_req    <= 1'b0;
                mbst     <= B_DONE;
            end
        B_RAM: mbst <= B_RAM2;
        B_RAM2: begin
            case (m_reg)
                R_EE:  mrd <= {8'h00, pr_o[0].a_q};
                R_SHR: mrd <= {pr_o[1].a_q, pr_o[2].a_q};
                R_PAL: mrd <= {pr_o[9].a_q, pr_o[10].a_q};
                R_PF:  mrd <= {pr_o[3].a_q, pr_o[4].a_q};
                R_MO:  mrd <= {pr_o[5].a_q, pr_o[6].a_q};
                R_AL:  mrd <= {pr_o[7].a_q, pr_o[8].a_q};
                R_RAM: mrd <= {pr_o[11].a_q, pr_o[12].a_q};
                R_PFX: mrd <= {pr_o[13].a_q, pr_o[14].a_q};
                R_IN:
                    case (ma[5:4])
                        2'd0: mrd <= {in_ports[7:0], 8'hFF};
                        2'd1: mrd <= {in_ports[23:16], in_260010_lo};
                        2'd2: mrd <= {8'h00, is_kx ? 8'hFF : adc_0_o.dout};       // klaxp: no ADC (0xFF)
                        default: mrd <= {8'h00, s2m_data};
                    endcase
                default: mrd <= 16'h0000;
            endcase
            mbst <= B_DONE;
        end
        // end of access = data strobes released (not AS): TAS holds AS low across its read and write, and the
        // write half must start a new access (16CC00 is the main / extra TAS semaphore)
        B_DONE: if (!m_as || !m_ds) mbst <= B_IDLE;
        default: mbst <= B_IDLE;
    endcase
end

wire [2:0] m_ipl = s2m_ready ? 3'd6 : vbl_irq ? 3'd4 : 3'd0;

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

/////////////////////////////  Extra CPU bus  /////////////////////////////

wire [23:1] xa   = m68k_1_o.a[23:1];
wire        x_as = !m68k_1_o.as_n;
wire        x_ds = !m68k_1_o.uds_n || !m68k_1_o.lds_n;
wire        x_rw = m68k_1_o.rw;
wire [15:0] xd   = m68k_1_o.d[15:0];
wire        x_iack = m68k_1_o.fc == 3'b111;
wire  [3:0] x_reg  = decode(xa, 1'b0, 1'b0);
wire        x_mainwin = xa[19:17] == 3'd3;                // 060000-07FFFF: the main program ROM (ROM_COPY)
wire        x_romfill = xa[19:17] != 3'd0 && !x_mainwin;  // 020000-05FFFF: unloaded, reads 0

logic  [2:0] xbst = B_IDLE;
logic [15:0] xrd;
logic        x_we;
logic        x_req, x_ack;
logic  [2:0] x_bank;
logic [21:0] x_a;

always_ff @(posedge clk) begin
    x_we <= 1'b0;
    {x_ev_ack, x_ev_latch, x_ev_sndrst, x_ev_cmd, x_ev_resp_rd, x_ev_adc} <= 6'd0;
    if (extra_rst) begin
        xbst  <= B_IDLE;
        x_req <= 1'b0;
    end
    else case (xbst)
        B_IDLE:
            if (x_as && !x_iack && x_ds && !x_shr_hold) begin
                if (x_reg == R_ROM && x_rw && !x_romfill) begin
                    x_bank <= x_mainwin ? 3'd0 : 3'd3;
                    x_a    <= (x_mainwin ? mhi_base : xhi_base) + {3'd0, xa[19:1]};
                    x_req  <= 1'b1;
                    xbst   <= B_ROMHI;
                end
                else begin
                    x_we <= !x_rw;
                    if (!x_rw && x_reg == R_CTL)
                        case (xa[5:4])
                            2'd0: x_ev_ack <= 1'b1;
                            2'd1: if (!m68k_1_o.lds_n) begin x_ev_latch <= 1'b1; x_ev_d <= xd[7:0]; end
                            2'd2: x_ev_sndrst <= 1'b1;
                            default: if (!m68k_1_o.lds_n) begin x_ev_cmd <= 1'b1; x_ev_d <= xd[7:0]; end
                        endcase
                    else if (x_rw && x_reg == R_IN) begin
                        if (xa[5:4] == 2'd2) begin x_ev_adc <= 1'b1; x_ev_ch <= xa[2:1]; end
                        if (xa[5:4] == 2'd3) x_ev_resp_rd <= 1'b1;
                    end
                    xbst <= B_RAM;
                end
            end
        B_ROMHI:
            if (x_ack) begin
                xrd[15:8] <= arb_d;
                x_req     <= 1'b0;
                xbst      <= B_ROMGAP;
            end
        B_ROMGAP: begin
            x_bank <= x_mainwin ? 3'd1 : 3'd4;
            x_a    <= (x_mainwin ? mlo_base : xlo_base) + {3'd0, xa[19:1]};
            x_req  <= 1'b1;
            xbst   <= B_ROMLO;
        end
        B_ROMLO:
            if (x_ack) begin
                xrd[7:0] <= arb_d;
                x_req    <= 1'b0;
                xbst     <= B_DONE;
            end
        B_RAM: xbst <= B_RAM2;
        B_RAM2: begin
            case (x_reg)
                R_SHR: xrd <= {pr_o[1].b_q, pr_o[2].b_q};
                R_IN:
                    case (xa[5:4])
                        2'd0: xrd <= {in_ports[7:0], 8'hFF};
                        2'd1: xrd <= {in_ports[23:16], in_260010_lo};
                        2'd2: xrd <= {8'h00, adc_0_o.dout};
                        default: xrd <= {8'h00, s2m_data};
                    endcase
                default: xrd <= 16'h0000;                 // incl. 020000-05FFFF
            endcase
            xbst <= B_DONE;
        end
        B_DONE: if (!x_as || !x_ds) xbst <= B_IDLE;                       // see the main FSM: TAS
        default: xbst <= B_IDLE;
    endcase
end

always_comb begin
    m68k_1_i         = '0;
    m68k_1_i.d       = {16'd0, xrd};
    m68k_1_i.dtack_n = xbst != B_DONE;
    m68k_1_i.dsack_n = 2'b11;
    m68k_1_i.sterm_n = 1'b1;
    m68k_1_i.berr_n  = 1'b1;
    m68k_1_i.halt_n  = ~extra_rst;
    m68k_1_i.reset_n = ~extra_rst;
    m68k_1_i.vpa_n   = ~(x_iack && x_as);
    m68k_1_i.avec_n  = 1'b1;
    m68k_1_i.cdis_n  = 1'b1;
    m68k_1_i.ipl_n   = vbl_irq ? 3'b011 : 3'b111;
    m68k_1_i.br_n    = 1'b1;
    m68k_1_i.bgack_n = 1'b1;
    m68k_1_i.mode    = 1'b0;
end

/////////////////////////////  Shared RAM lock  /////////////////////////////

// The two 68000s reach shared RAM through separate pool ports (A main, B extra). Without this lock (1) a TAS - its read
// and write halves are separate board accesses since the TAS fix - is not atomic against the other CPU (16CC00 is the
// main / extra TAS semaphore), and (2) a same-word read on one port in the clock the other port writes it is undefined
// (dpram_dc leaves the mixed-port read-during-write mode at the default). The real board has one RAM: a CPU that starts
// a shared-RAM access owns it until its AS rises (TAS holds AS across both halves); the other CPU waits in B_IDLE. Same
// clock: main first. Without the lock Escape freezes mid-play (picture stops, music keeps playing).
logic m_shr_own, x_shr_own;
wire  m_shr_go = mbst == B_IDLE && m_as && !m_iack && m_ds && m_reg == R_SHR && !x_shr_own;
wire  x_shr_go = xbst == B_IDLE && x_as && !x_iack && x_ds && x_reg == R_SHR && !m_shr_own && !m_shr_go;
always_ff @(posedge clk) begin
    if (cpu_rst || !m_as)   m_shr_own <= 1'b0;
    else if (m_shr_go)      m_shr_own <= 1'b1;
    if (extra_rst || !x_as) x_shr_own <= 1'b0;
    else if (x_shr_go)      x_shr_own <= 1'b1;
end
assign m_shr_hold = m_reg == R_SHR && x_shr_own;
assign x_shr_hold = x_reg == R_SHR && (m_shr_own || m_shr_go);

/////////////////////////////  ADC0809  /////////////////////////////

// a read of 260020-260027 returns the last result and starts the next conversion on that channel (eprom.cpp adc_r)
// ADC0 / ADC2 = P1 / P2 Y, ADC1 / ADC3 = P1 / P2 X (reversed); 0x10-0xF0, centre 0x80
function automatic [7:0] axis(input [7:0] s, input rev);
    logic signed [8:0] v;
    v = $signed({s[7], s}) - ($signed({s[7], s}) >>> 3);           // 7/8 of the stick: -112 .. +111
    axis = rev ? 8'h80 - v[7:0] : 8'h80 + v[7:0];
endfunction

always_comb begin
    adc_0_i       = '0;
    adc_0_i.reset = cpu_rst;
    adc_0_i.aos   = m_ev_adc | x_ev_adc;
    adc_0_i.rd    = m_ev_adc | x_ev_adc;
    adc_0_i.addr  = {1'b0, m_ev_adc ? m_ev_ch : x_ev_ch};
    adc_0_i.vin   = {32'hFFFFFFFF, axis(stick[23:16], 1'b1), axis(stick[31:24], 1'b0),
                                   axis(stick[7:0], 1'b1),   axis(stick[15:8], 1'b0)};
end

/////////////////////////////  JSA I sound board (6502)  /////////////////////////////

// atarijsa1_map: 0000-1FFF RAM, 2000-2001 YM2151, 2800 (mirror 01F9): 2802 command read, 2804 RDIO, 2806 IRQ ack;
// 2A00: 2A00 TMS data, 2A02 response write, 2A04 WRIO, 2A06 MIX; 2C00 POKEY (removed); 3000-3FFF bank; 4000-FFFF ROM.
// atarijsa2_map (klaxp, guts): the same, with 2800 = OKI status read and 2A00 = OKI command write; WRIO bit 3 = OKI pin 7,
// bit 2 low = OKI reset (voices stop: device_reset), MIX bit 0 = OKI volume (1 / 0.5), 3:1 YM volume.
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
logic  [7:0] wrio;                                       // 7:6 bank, 3 squeak, 2 TMS /RS, 1 TMS /WS, 0 YM /reset
logic  [7:0] mix;                                        // 7:6 TMS vol, 5:4 POKEY vol, 3:1 YM vol, 0 LPF
logic  [7:0] tms_d;
logic        oki_wr, oki_vrst, oki_pin7;
logic  [7:0] oki_d;
logic        ym_wr;
logic        timed_int;
logic [17:0] tint_cnt;
logic        s_ev_irq_ack;

// RDIO: 7 self test (always 0: the test line is inverted twice on this board), 6 command pending (active low), 5 response
// full, 4 TMS ready (JSA II: unused, 0), 2:0 coins
wire [7:0] s_rdio = {1'b0, ~m2s_ready, s2m_ready, !jsa2 && !tms5220rsws_0_o.ready_n, 1'b0, in_ports[26:24]};
wire [7:0] s_io_d = s_ym ? ym2151_0_o.dout
                  : s_io0 ? (sa[2:1] == 2'd1 ? m2s_data : sa[2:1] == 2'd2 ? s_rdio : (sa[2:1] == 2'd0 && jsa2) ? oki_0_o.dout : 8'h00)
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
        mix    <= jsa2 ? 8'hFF : 8'hFE;                  // device_reset: YM 7/7, TMS 3/3 (POKEY 3/3); JSA II OKI 1.0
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
                        2'd0: if (jsa2) begin oki_wr <= 1'b1; oki_d <= t65_0_o.dout; end else tms_d <= t65_0_o.dout;
                        2'd1: begin s_ev_resp_wr <= 1'b1; s_ev_d <= t65_0_o.dout; end
                        2'd2: begin
                            wrio <= t65_0_o.dout;
                            if (jsa2) begin
                                oki_pin7 <= t65_0_o.dout[3];
                                oki_vrst <= !t65_0_o.dout[2];
                            end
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

// main 68000, extra 68000, 6502; a grant runs one cache read, then a clock with rc_req low
logic [2:0] arb;                                         // 0 idle, 1 main, 2 extra, 3 sound, 4 gap
always_ff @(posedge clk) begin
    m_ack <= 1'b0;
    x_ack <= 1'b0;
    s_ack <= 1'b0;
    if (reset) begin
        arb    <= 3'd0;
        rc_req <= 1'b0;
    end
    else case (arb)
        3'd0:
            if (m_req)      begin rc_req <= 1'b1; rc_bank <= m_bank; rc_a <= m_a;     arb <= 3'd1; end
            else if (x_req) begin rc_req <= 1'b1; rc_bank <= x_bank; rc_a <= x_a;     arb <= 3'd2; end
            else if (s_req) begin rc_req <= 1'b1; rc_bank <= 3'd2;   rc_a <= s_rom_a; arb <= 3'd3; end
        3'd1, 3'd2, 3'd3:
            if (rc_ack) begin
                rc_req <= 1'b0;
                arb_d  <= rc_d;
                s_q    <= rc_d;
                if (arb == 3'd1) m_ack <= 1'b1;
                else if (arb == 3'd2) x_ack <= 1'b1;
                else s_ack <= 1'b1;
                arb <= 3'd4;
            end
        default: arb <= 3'd0;
    endcase
end

/////////////////////////////  Latches and interrupts  /////////////////////////////

always_ff @(posedge clk) begin
    if (snd_rst_cnt != 6'd0) snd_rst_cnt <= snd_rst_cnt - 6'd1;
    snd_reset_pulse <= snd_rst_cnt != 6'd0;
    if (cpu_rst) begin
        vbl_irq   <= 1'b0;
        m2s_ready <= 1'b0;
        s2m_ready <= 1'b0;
        ee_unl    <= 1'b0;
        latch     <= 8'h01;                              // extra CPU runs from power-on
    end
    else begin
        if (ph == 3'd0 && hc == 9'd0 && vc == 9'd240) vbl_irq <= 1'b1;
        if (m_ev_ack || x_ev_ack) vbl_irq <= 1'b0;
        if (m_ev_unlock) ee_unl <= 1'b1;
        if (m_ev_eewr) ee_unl <= 1'b0;                     // 2804: locks after a write
        if (m_ev_latch && is_ep) latch <= m_ev_d;           // klaxp / guts: the latch does nothing
        else if (x_ev_latch && is_ep) latch <= x_ev_d;
        if (m_ev_cmd)      begin m2s_data <= m_ev_d; m2s_ready <= 1'b1; end
        else if (x_ev_cmd) begin m2s_data <= x_ev_d; m2s_ready <= 1'b1; end
        if (s_ev_cmd_rd) m2s_ready <= 1'b0;
        if (s_ev_resp_wr) begin s2m_data <= s_ev_d; s2m_ready <= 1'b1; end
        if (m_ev_resp_rd || x_ev_resp_rd) s2m_ready <= 1'b0;
        if (m_ev_sndrst || x_ev_sndrst) begin             // sound reset: 64-clock pulse to the 6502, clear the response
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

    tms5220rsws_0_i       = '0;
    tms5220rsws_0_i.reset = snd_rst | jsa2;
    tms5220rsws_0_i.pause = pause;
    tms5220rsws_0_i.ws_n  = wrio[1];
    tms5220rsws_0_i.rs_n  = wrio[2];
    tms5220rsws_0_i.d_in  = tms_d;

    oki_0_i       = '0;                                  // reset only at power-on / board reset, not on a sound reset
    oki_0_i.reset = cpu_rst | !jsa2;
    oki_0_i.cen   = oki_cen;
    oki_0_i.pin7  = oki_pin7;
    oki_0_i.vrst  = oki_vrst;
    oki_0_i.wr    = oki_wr;
    oki_0_i.din   = oki_d;
end

// JSA I mix into the mono speaker (JSA route 0.4; both JSA outputs summed): YM2151 0.60 x (L + R) x (mix[3:1] / 7),
// TMS5220C 1.0 on both outputs x (mix[7:6] / 3) x CT1; coefficients / 4096: 0.4 x 0.6 / 7 = 140 per YM step,
// 2 x 0.4 / 3 = 1092 per TMS step
// JSA II (route 1.0): YM2151 0.60 x (L + R) x (mix[3:1] / 7) = 351 per step / 4096; OKI 0.75 x (sample / 65536) x 32768
// x (mix[0] ? 1 : 0.5) x CT1 = 1536 / 768 per unit / 4096
// The gains are 1-3 bits and the coefficients constant, so every product is a few shifted adds (no multiplier).
logic signed [31:0] ym_m, tm_m;
always_ff @(posedge clk) begin
    ym_m <= kym(ymsum(ym2151_0_o.left, ym2151_0_o.right, mix[3:1]), jsa2);
    tm_m <= !ym2151_0_o.ct1 ? 32'sd0
          : jsa2 ? koki(oki_0_o.sample, mix[0])
          : ktms(tms5220rsws_0_o.audio, mix[7:6]);
    audio_l <= sat16((ym_m + tm_m) >>> 12);
    audio_r <= sat16((ym_m + tm_m) >>> 12);
end

function automatic [15:0] sat16(input signed [31:0] v);
    sat16 = v > 32'sd32767 ? 16'h7FFF : v < -32'sd32768 ? 16'h8000 : v[15:0];
endfunction

// (L + R) x 3-bit gain g (0-7): at most 7 x 65536 = 458752
function automatic signed [19:0] ymsum(input signed [15:0] l, input signed [15:0] r, input [2:0] g);
    logic signed [19:0] s;
    s = $signed({{4{l[15]}}, l}) + $signed({{4{r[15]}}, r});
    ymsum = (g[0] ? s : 20'sd0) + (g[1] ? s <<< 1 : 20'sd0) + (g[2] ? s <<< 2 : 20'sd0);
endfunction

// x * 351 (JSA II: 256 + 64 + 32 - 1) or x * 140 (JSA I: 128 + 8 + 4)
function automatic signed [31:0] kym(input signed [19:0] v, input j2);
    logic signed [28:0] x, p;
    x = $signed({{9{v[19]}}, v});
    p = (j2 ? x <<< 8 : x <<< 7) + (j2 ? x <<< 6 : x <<< 3) + (j2 ? x <<< 5 : x <<< 2) - (j2 ? x : 29'sd0);
    kym = $signed({{3{p[28]}}, p});
endfunction

// OKI sample x 1536 (full) or x 768 = (3 x sample) << 9 or << 8
function automatic signed [31:0] koki(input signed [19:0] s, input full);
    logic signed [21:0] t;
    logic signed [31:0] x;
    t = $signed({{2{s[19]}}, s});
    t = t + (t <<< 1);
    x = $signed({{10{t[21]}}, t});
    koki = full ? x <<< 9 : x <<< 8;
endfunction

// TMS5220 sample x 2-bit gain g x 1092 (1024 + 64 + 4)
function automatic signed [31:0] ktms(input signed [15:0] v, input [1:0] g);
    logic signed [17:0] a, t;
    logic signed [27:0] x, p;
    a = $signed({{2{v[15]}}, v});
    t = (g[0] ? a : 18'sd0) + (g[1] ? a <<< 1 : 18'sd0);
    x = $signed({{10{t[17]}}, t});
    p = (x <<< 10) + (x <<< 6) + (x <<< 2);
    ktms = $signed({{4{p[27]}}, p});
endfunction

/////////////////////////////  Video engine glue  /////////////////////////////

// The shared video engine (dispatcher, rtl/dispatcher/atari_video.sv) renders the playfield, motion objects and alpha
// into the line buffers (render-ahead ring, slot = display line & 7):
//   block 16 {0, slot, x}: playfield {colour4, pen4} (palette 0x200 + entry; opaque, all 336 pixels)
//   block 16 {1, slot, x}: motion objects {colour4, pen4}, 0 = none (cleared by the display as it reads)
//   block 18 {slot, x}: {stain, motion object priority (3 bits)}
//   block 17 {slot, x}: alpha {colour[5], drawn, colour[3:0], pen2}
// Per line: scroll words (alpha RAM 780 / 781, latched for the frame on its first line), SLIP entry of the line's
// band, the 43 playfield tiles, then the band's MO list, drawn first-wins (= the reverse-order draw where the list head
// ends on top; guts: list order, last wins). Plane order: quarter 0 = pen bit 3; graphics bytes inverted. Then the
// stain pass, in game order x = 0..335 (so CRT flip cannot reverse it): a special MO pixel (priority bit 2) with pen
// bit 1 starts setting the stain bit on every pixel to its right, until the pixel after a special pixel with pen bit 2
// (unless that pixel is itself a start). The playfield pass clears block 18, so a stain pass cut short by a busy line
// leaves no stale stain. This glue gives the engine the tile addresses and the MO entry decode (4 consecutive words:
// w0 link, w1 code, w2 x / priority / colour, w3 y / size / hflip; guts: height w3[3:0], hflip w1[15]).

wire [21:0] obj_base = {game_cfg[161:152], 12'h000};                // obj page (game_cfg bytes 19-20)
// sprite / playfield tiles: eprom and guts sprites 1 MB (plane stride 0x40000, 32768 codes), klaxp 256 KB (0x10000,
// 8192 codes: code & 0x1FFF); guts playfield from its own tile ROM, packed (chunks 3 / 7 / B / F unpopulated): plane
// stride 0x30000, codes 0x6000-0x7FFF all zero
wire [19:0] obj_stride = is_kx ? 20'h10000 : 20'h40000;
function automatic [14:0] tcode(input [14:0] c, input kx);
    tcode = kx ? {2'b00, c[12:0]} : c;
endfunction

// tile row r of a motion object x its width in tiles (w + 1), as shifted adds: at most 15 x 8 = 120
function automatic [6:0] rowk(input [3:0] r, input [2:0] w);
    logic [6:0] k;
    k = {4'd0, w} + 7'd1;
    rowk = (r[0] ? k : 7'd0) + (r[1] ? {k[5:0], 1'b0} : 7'd0) + (r[2] ? {k[4:0], 2'b00} : 7'd0)
         + (r[3] ? {k[3:0], 3'b000} : 7'd0);
endfunction

wire [15:0] pfq   = {pr_o[3].b_q, pr_o[4].b_q};
wire [15:0] mw0   = ve_o.w0, mw1 = ve_o.w1, mw2 = ve_o.w2, mw3 = ve_o.w3;
wire  [8:0] xscr9 = ve_o.xscr_lat;
wire  [8:0] yscr9 = ve_o.yscr_lat;
wire  [4:0] m_h1  = is_gt ? {1'b0, mw3[3:0]} + 5'd1 : {2'b00, mw3[2:0]} + 5'd1;
wire  [8:0] m_row = {1'b0, ve_o.gy} + mw3[15:7] + yscr9 + {1'b0, m_h1, 3'b000};

always_comb begin
    ve_i            = '0;
    ve_i.en         = ee_done;
    ve_i.vc         = vc;
    ve_i.line_start = line_start;
    ve_i.k_alpha    = 1'b1;
    ve_i.k_scr      = 1'b1;
    ve_i.k_slip     = 2'd1;
    ve_i.k_stain    = 1'b1;
    ve_i.k_first    = !is_gt;
    ve_i.k_plrev    = 1'b1;
    ve_i.k_adly8    = 1'b1;
    ve_i.pf_tk_a    = is_gt ? tiles_base + {4'd0, pfq[14:0], 3'b000} : obj_base + {4'd0, tcode(pfq[14:0], is_kx), 3'b000};
    ve_i.pf_tk_s    = is_gt ? 20'h30000 : obj_stride;
    ve_i.pf_zero    = is_gt && pfq[14:13] == 2'b11;                  // guts: unpopulated tile ROM, raw 0x00
    ve_i.pf_attr    = {ve_o.pfx[3:0], 4'd0};                         // playfield_ext upper byte: colour
    ve_i.t_tk_a     = obj_base + {4'd0, tcode(ve_o.t_code + {12'd0, ve_o.m_tx}, is_kx), 3'b000};
    ve_i.t_tk_s     = obj_stride;
    ve_i.m_vis      = m_row < {1'b0, m_h1, 3'b000};
    ve_i.m_r        = m_row[2:0];
    ve_i.m_code     = mw1[14:0] + {8'd0, rowk(m_row[6:3], mw3[6:4])};
    ve_i.m_w        = mw3[6:4];
    ve_i.m_x9       = mw2[15:7] - xscr9;
    ve_i.m_hf       = is_gt ? mw1[15] : mw3[3];
    ve_i.m_attr     = {mw2[3:0], 4'd0};
    ve_i.m_pri      = mw2[6:4];
    ve_i.m_link     = mw0[9:0];
    ve_i.a_hi       = ve_o.aw[14];
    ve_i.a_opq      = ve_o.aw[15];
    ve_i.a_col      = ve_o.aw[13:10];
end
assign tk_dsc_en   = 1'b0;
assign tk_dsc_base = 22'd0;
always_comb gw_a0 = {1'b0, ve_o.aw[9:0], ve_o.agy[2:0], ve_o.a_lo};    // alpha char row byte: code * 16 + 2 y (+ 1)

/////////////////////////////  Display  /////////////////////////////

// per pixel (ph): 0 playfield / alpha / priority addresses, 1 MO address, 2 playfield / alpha / priority data,
// 3 MO data -> merge -> palette address (MO entry cleared), 5 RGB out.
// Merge = the board's GAL equations: MO priority bit 2 = special (no draw; stain marker); FORCEMC0 forces MO colour
// bits 2:0 to 0; SHADE selects the 0x100 playfield bank (MO pen 1, colour != 0); PF/M + M7 pick playfield or MO;
// M7 (MO pen 1) sets 0x080. Alpha on top. Stain bit (from the renderer's stain pass) sets 0x400.
// Palette: i = (I + 1) x (4 - intensity), clamped at 0; component = C x i / 4. Video disable -> black.
logic  [8:0] lb_rx;
logic        lb_mo;
logic  [7:0] pf8, al8;
logic  [2:0] mpri;
logic [10:0] pal_a;
logic        mo_clr;
logic        mst;                                    // stain bit of this pixel

wire  [7:0] mo8   = pr_o[16].b_q;
wire        mo_v  = mo8[3:0] != 4'd0;
wire  [1:0] pfpri = pf8[5:4];
wire        pf8b3 = pf8[3];
wire        spec  = mo_v && mpri[2];
wire        force0 = !pf8b3 && ((pfpri == 2'd3 && !mpri[0]) || (pfpri[1] && !mpri[1]) || (pfpri[0] && mpri == 3'd0));
wire        shade = mo8[3:0] == 4'd1 && mo8[7:4] != 4'd0 && !force0;
wire        pfm   = !(mpri == 3'd3 || pf8b3 || (!pfpri[0] && mpri[1]) || (!pfpri[1] && mpri[1]) ||
                      (!pfpri[1] && mpri[0]) || (pfpri == 2'd0 && mpri == 3'd0));
wire        m7    = mo8[3:0] == 4'd1;
wire [10:0] pf_idx = {3'b010, pf8};
wire [10:0] mo_idx = {3'b001, mo8};
wire [10:0] merged = (!mo_v || spec) ? pf_idx
                   : (!pfm && !m7) ? (force0 ? (mo_idx & 11'h78F) : mo_idx)
                   : (pf_idx | {2'b00, shade, m7, 7'd0});
// guts (screen_update_guts): the MO pixel wins unless the playfield pen has bit 3 set and a higher priority
wire  [1:0] pfpri_g  = pf8[6:5];
wire [10:0] merged_g = (!mo_v || spec) ? pf_idx : (!pf8b3 || mpri >= {1'b0, pfpri_g}) ? mo_idx : pf_idx;
wire [10:0] with_al = al8[6] ? {3'b000, al8[7], 1'b0, al8[5:0]} : is_gt ? merged_g : merged;

wire  [3:0] inten = latch[4:1];
// intensity weight (I + 1) x (4 - inten), 0 for inten >= 4: at most 16 x 4 = 64
wire  [4:0] pw_i1 = {1'b0, pr_o[9].b_q[7:4]} + 5'd1;
wire  [7:0] pw    = inten[3:2] != 2'd0  ? 8'd0
                  : inten[1:0] == 2'd0  ? {1'b0, pw_i1, 2'b00}
                  : inten[1:0] == 2'd1  ? {2'b00, pw_i1, 1'b0} + {3'd0, pw_i1}
                  : inten[1:0] == 2'd2  ? {2'b00, pw_i1, 1'b0}
                  :                       {3'd0, pw_i1};

always_ff @(posedge clk) begin
    ce_pix <= ph == 3'd5;
    mo_clr <= 1'b0;
    case (ph)
        3'd0: begin lb_rx <= crt_flip ? 9'd335 - hc : hc; lb_mo <= 1'b0; end
        3'd1: lb_mo <= 1'b1;
        3'd2: begin pf8 <= pr_o[16].b_q; al8 <= pr_o[17].b_q; mpri <= pr_o[18].b_q[2:0]; mst <= pr_o[18].b_q[3]; end
        3'd3: begin
            pal_a  <= with_al | {mst, 10'd0};
            mo_clr <= !vblank && hc < 9'd336;            // visible only: vblank lines alias slots being rendered ahead
        end
        3'd5: begin
            video_hblank <= hc >= 9'd336;
            video_vblank <= vblank;
            video_hs     <= hc >= hs_at && hc < hs_at + 9'd32;
            video_vs     <= vc >= vs_at && vc < vs_at + 9'd3;
            if (hc >= 9'd336 || vblank || latch[5]) {video_r, video_g, video_b} <= 24'd0;
            else begin
                video_r <= comp(pr_o[9].b_q[3:0], pw);
                video_g <= comp(pr_o[10].b_q[7:4], pw);
                video_b <= comp(pr_o[10].b_q[3:0], pw);
            end
        end
        default: ;
    endcase
end

// component c x intensity weight i >> 2, as shifted adds (weight up to 64: product up to 15 x 64 = 960)
function automatic [7:0] comp(input [3:0] c, input [7:0] i);
    logic [11:0] p;
    p = (c[0] ? {4'd0, i} : 12'd0) + (c[1] ? {3'd0, i, 1'b0} : 12'd0) + (c[2] ? {2'd0, i, 2'b00} : 12'd0)
      + (c[3] ? {1'b0, i, 3'b000} : 12'd0);
    comp = p[9:2];
endfunction

/////////////////////////////  RAM pool  /////////////////////////////

wire m_we_hi = m_we && !m68k_0_o.uds_n;
wire m_we_lo = m_we && !m68k_0_o.lds_n;
wire x_we_hi = x_we && !m68k_1_o.uds_n;
wire x_we_lo = x_we && !m68k_1_o.lds_n;
always_comb begin
    pr_i = '0;
    // 0: EEPROM 2804 512 B (low byte lane)
    pr_i[0].a_addr = {7'd0, ee_fill ? ee_i[8:0] : ma[9:1]};
    pr_i[0].a_d    = ee_fill ? 8'hFF : md[7:0];
    pr_i[0].a_we   = ee_fill ? 1'b1 : (m_we && m_reg == R_EE);
    // 1 / 2: shared RAM 64 KB; A = main, B = extra; the sync word (CC00 / 2) cleared after reset
    pr_i[1].a_addr = sync_clr ? 16'h6600 : {1'b0, ma[15:1]};
    pr_i[1].a_d    = sync_clr ? 8'h00 : md[15:8];
    pr_i[1].a_we   = sync_clr | (m_we_hi && m_reg == R_SHR);
    pr_i[2].a_addr = sync_clr ? 16'h6600 : {1'b0, ma[15:1]};
    pr_i[2].a_d    = sync_clr ? 8'h00 : md[7:0];
    pr_i[2].a_we   = sync_clr | (m_we_lo && m_reg == R_SHR);
    pr_i[1].b_addr = {1'b0, xa[15:1]};  pr_i[1].b_d = xd[15:8];  pr_i[1].b_we = x_we_hi && x_reg == R_SHR;
    pr_i[2].b_addr = {1'b0, xa[15:1]};  pr_i[2].b_d = xd[7:0];   pr_i[2].b_we = x_we_lo && x_reg == R_SHR;
    // 3 / 4: playfield 64 x 64
    pr_i[3].a_addr = {4'd0, ma[12:1]};  pr_i[3].a_d = md[15:8];  pr_i[3].a_we = m_we_hi && m_reg == R_PF;
    pr_i[4].a_addr = {4'd0, ma[12:1]};  pr_i[4].a_d = md[7:0];   pr_i[4].a_we = m_we_lo && m_reg == R_PF;
    pr_i[3].b_addr = {4'd0, ve_o.pf_col, ve_o.pf_row};                 // engine: map scanned by columns
    pr_i[4].b_addr = {4'd0, ve_o.pf_col, ve_o.pf_row};
    // 5 / 6: motion objects (1024 x 4 words)
    pr_i[5].a_addr = {4'd0, ma[12:1]};  pr_i[5].a_d = md[15:8];  pr_i[5].a_we = m_we_hi && m_reg == R_MO;
    pr_i[6].a_addr = {4'd0, ma[12:1]};  pr_i[6].a_d = md[7:0];   pr_i[6].a_we = m_we_lo && m_reg == R_MO;
    pr_i[5].b_addr = {4'd0, ve_o.mo_l, ve_o.mo_w};                     // engine: entry = 4 consecutive words
    pr_i[6].b_addr = {4'd0, ve_o.mo_l, ve_o.mo_w};
    // 7 / 8: alpha 64 x 31 + scroll (words 780 / 781) + SLIP (7C0-7FF); B = renderer
    pr_i[7].a_addr = {5'd0, ma[11:1]};  pr_i[7].a_d = md[15:8];  pr_i[7].a_we = m_we_hi && m_reg == R_AL;
    pr_i[8].a_addr = {5'd0, ma[11:1]};  pr_i[8].a_d = md[7:0];   pr_i[8].a_we = m_we_lo && m_reg == R_AL;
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
    // 13 / 14: playfield_ext (colour in the upper byte)
    pr_i[13].a_addr = {4'd0, ma[12:1]};  pr_i[13].a_d = md[15:8];  pr_i[13].a_we = m_we_hi && m_reg == R_PFX;
    pr_i[14].a_addr = {4'd0, ma[12:1]};  pr_i[14].a_d = md[7:0];   pr_i[14].a_we = m_we_lo && m_reg == R_PFX;
    pr_i[13].b_addr = {4'd0, ve_o.pf_col, ve_o.pf_row};                                    // renderer: playfield colour (upper byte)
    // 15: JSA 6502 RAM 8 KB
    pr_i[15].a_addr = {3'd0, sa[12:0]};  pr_i[15].a_d = t65_0_o.dout;  pr_i[15].a_we = s_ram_we;
    // 16: playfield + MO line buffers {layer, half, x}; A = draw stage, B = display (clears MO entries)
    pr_i[16].a_addr = ve_o.st_pass ? {3'd0, 1'b1, ve_o.slot, ve_o.st_x} : {3'd0, ve_o.lb_a[9], ve_o.slot, ve_o.lb_a[8:0]};
    pr_i[16].a_d    = ve_o.lb_d;
    pr_i[16].a_we   = ve_o.lb_we && !ve_o.st_pass;
    pr_i[16].b_addr = {3'd0, lb_mo, vc[2:0], lb_rx};      pr_i[16].b_d = 8'd0;  pr_i[16].b_we = mo_clr;
    // 17: alpha line buffers {half, x}; A = alpha renderer, B = display
    pr_i[17].a_addr = {4'd0, ve_o.slot, ve_o.al_x};  pr_i[17].a_d = ve_o.al_d;  pr_i[17].a_we = ve_o.al_we;
    pr_i[17].b_addr = {4'd0, vc[2:0], lb_rx};
    // 18: {stain, MO priority} line buffers {half, x}; A = draw stage (playfield pixels clear it, MO pixels set the
    // priority) or the stain pass (read at Q_T0, write {stain, priority} at Q_T1); B = display
    pr_i[18].a_addr = ve_o.st_pass ? {4'd0, ve_o.slot, ve_o.st_x} : {4'd0, ve_o.slot, ve_o.lb_a[8:0]};
    pr_i[18].a_d    = ve_o.st_pass ? {4'd0, ve_st_d} : (ve_o.lb_a[9] ? {5'd0, ve_o.lb_p} : 8'd0);
    pr_i[18].a_we   = ve_o.st_pass ? ve_o.st_we : ve_o.lb_we;
    pr_i[18].b_addr = {4'd0, vc[2:0], lb_rx};
end

/* verilator lint_off UNUSED */
wire unused = ^{game_cfg, in_ports, m68k_0_o, m68k_1_o, t65_0_o.sync, ym2151_0_o.ct2, tms5220rsws_0_o.d_out,
                tms5220rsws_0_o.int_n, adc_0_o.eoc_ff, pr_o, mix[5:4], mix[0], wrio[5:3], m_ev_ch,
                mw2[15:7], mw0[15:10], ve_o, oki_0_o.idle, oki_0_o.rom_addr, oki_0_o.rom_rd, oki_0_o.sample_ce};
/* verilator lint_on UNUSED */

endmodule
