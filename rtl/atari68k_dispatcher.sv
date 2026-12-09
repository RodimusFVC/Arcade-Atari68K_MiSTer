//============================================================================
//  atari68k_dispatcher - Atari68K shared pools and board select
//  Copyright (C) 2026 Rodimus
//
//  Variants (game-ID byte 0): 0 test card, 1 Gauntlet board, 2 Escape board, 3 Food Fight board, 4 Klax board,
//  5 System 1 board, 7 Vindicators board, 9 Blasteroids board, 10 Skull & Crossbones board, 6 Xybots board, 8 Bad Lands board.
//  game_cfg = game-ID bytes 64-95: byte 0 submodel, bytes 1-22 index-0 base (4 KB pages, little endian) of each
//  ROM role in tools/gen_mra.py ROLES order (0xFFFF = role absent).
//============================================================================

module atari68k_dispatcher
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    input  logic  [7:0] variant,
    input  logic  [7:0] core_byte,
    input  logic  [7:0] game_flags2,
    input  logic [255:0] game_cfg,
    output logic        ce_pix,

    input  logic [47:0] in_ports,
    input  logic [31:0] stick,          // {P2 Y, P2 X, P1 Y, P1 X}, signed, left / up negative (analog + digital)
    input  logic [31:0] analog,         // System 1 analog ports {IN3, IN2, IN1, IN0} (trackball, sticks, steering, pedal)
                                        // Bad Lands {-, -, P2 steering, P1 steering}

    input  logic [24:0] ioctl_addr,
    input  logic  [7:0] ioctl_dout,
    input  logic        ioctl_wr0,

    output logic        rom_req,        // ddr_rom row port: pulse, hold rom_addr until rom_rdy
    output logic [24:0] rom_addr,       // index-0 byte address, 8-byte aligned
    input  logic [63:0] rom_q,
    input  logic        rom_rdy,        // pulse

    output logic        rom_b_en,       // ddr_rom byte port (OKI samples): fetch for the chip's request
    output logic [24:0] rom_b_addr,     // index-0 byte address
    input  logic  [7:0] rom_b_q,
    input  logic        rom_b_rdy,      // rom_b_q is the byte at rom_b_addr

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

    input  logic        ioctl_wr4,      // index 4 byte: the saved NVRAM (.nvm), downloaded before the CPUs start
    input  logic [10:0] nv_addr,        // nvram.v reads RAM block 0 back for the save (2 KB: Klax's EEPROM 2816)
    output logic  [7:0] nv_q,
    input  logic [16:0] hs_a,           // hiscore.v (Food Fight): 68000 byte address of its work RAM 014000 / 018000
    input  logic  [7:0] hs_d,
    input  logic        hs_we,
    output logic  [7:0] hs_q
);

localparam int CLK_HZ = 42_954_545;   // clock set 0 (test card, Gauntlet, Escape); Food Fight runs at 36.288 MHz (set 1)

wire is_tc = variant == 8'd0;
wire is_g  = variant == 8'd1;
wire is_e  = variant == 8'd2;
wire is_f  = variant == 8'd3;
wire is_k  = variant == 8'd4;
wire is_s  = variant == 8'd5;
wire is_v  = variant == 8'd7;
wire is_x  = variant == 8'd6;
wire is_a  = variant == 8'd9;
wire is_c  = variant == 8'd10;
wire is_b  = variant == 8'd8;

/////////////////////////////  Shared CPU / sound chip pool  /////////////////////////////

//   slot            Gauntlet board            Escape board                    Food Fight board
//   m68k_0          68010 main                68000 main (68010 build)        68000 main (68010 build)
//                   (Klax board: m68k_0 68000 main (68010 build), oki_0 OKI M6295 on the 68000 bus; nothing else)
//                   (System 1 board: m68k_0 68010 main, t65_0 6502, ym2151_0, pokey_0, tms5220rsws_0 + via6522_0
//                    (speech board), adc_0, slapstic_2 / slapstic_4..8)
//                   (Vindicators board: m68k_0 68010 main, t65_0 6502, ym2151_0, pokey_0 (JSA I with POKEY))
//                   (Bad Lands board: m68k_0 68000 main (68010 build), t65_0 6502, ym2151_0)
//                   (Blasteroids board: m68k_0 68000 main (68010 build), t65_0 + ym2151_0 JSA I 6502 + YM2151)
//                   (Skull & Crossbones board: m68k_0 68000 main (68010 build), t65_0 + ym2151_0 + oki_0 JSA II)
//                   (Xybots board: m68k_0 68000 main (68010 build), t65_0 + ym2151_0 (JSA I, no POKEY / TMS), slapstic_2)
//   m68k_1          -                         68000 extra (eprom, eprom2)     -                 (68000 build)
//   t65_0           6502 sound                JSA I / II 6502                 -
//   ym2151_0          YM2151                    JSA YM2151                      -
//   pokey_0         POKEY                     -                               POKEY 1
//   pokey_1         -                         -                               POKEY 2
//   pokey_2         -                         -                               POKEY 3
//   tms5220rsws_0   TMS5220C                  JSA I TMS5220C (eprom, eprom2)  -
//   slapstic_0..3   137412-104 / -106 / -107 / -118 by submodel 0..3 (System 1 also slot 2, 137412-107)
//   slapstic_4..8   System 1: 137412-103 / -105 / -108 / -109 / -110
//   via6522_0       System 1 speech board 6522 VIA
//   adc_0           -                         ADC0809 (eprom, guts)           ADC0809 (sticks)
//   oki_0           -                         JSA II OKI M6295 (klaxp, guts)  -

chip_pool_pkg::m68k_i_t         m68k_0_i, g_m68k_0_i, e_m68k_0_i, f_m68k_0_i, k_m68k_0_i, s_m68k_0_i, a_m68k_0_i, c_m68k_0_i,
                                x_m68k_0_i, m68k_idle;
chip_pool_pkg::m68k_i_t         v_m68k_0_i;
logic                           v_m68k_0_cen_p, v_m68k_0_cen_n;
chip_pool_pkg::m68k_o_t         m68k_0_o;
logic                           m68k_0_cen_p, m68k_0_cen_n, g_m68k_0_cen_p, g_m68k_0_cen_n;
logic                           e_m68k_0_cen_p, e_m68k_0_cen_n, f_m68k_0_cen_p, f_m68k_0_cen_n;
logic                           k_m68k_0_cen_p, k_m68k_0_cen_n, s_m68k_0_cen_p, s_m68k_0_cen_n;
logic                           x_m68k_0_cen_p, x_m68k_0_cen_n;
logic                           a_m68k_0_cen_p, a_m68k_0_cen_n, c_m68k_0_cen_p, c_m68k_0_cen_n;
chip_pool_pkg::m68k_i_t         m68k_1_i, e_m68k_1_i;
chip_pool_pkg::m68k_o_t         m68k_1_o;
logic                           m68k_1_cen_p, m68k_1_cen_n, e_m68k_1_cen_p, e_m68k_1_cen_n;
chip_pool_pkg::t65_i_t          t65_0_i,  g_t65_0_i,  e_t65_0_i,  s_t65_0_i,  a_t65_0_i,  c_t65_0_i,  x_t65_0_i,  t65_idle;
chip_pool_pkg::t65_i_t          v_t65_0_i;
chip_pool_pkg::t65_o_t          t65_0_o,  t65_0_core;
logic                           t65_0_sync;
chip_pool_pkg::ym2151_i_t         ym2151_0_i, g_ym2151_0_i, e_ym2151_0_i, s_ym2151_0_i, a_ym2151_0_i, c_ym2151_0_i, x_ym2151_0_i, ym2151_idle;
chip_pool_pkg::ym2151_i_t         v_ym2151_0_i;
chip_pool_pkg::ym2151_o_t         ym2151_0_o;
chip_pool_pkg::pokey_i_t        pokey_0_i, pokey_1_i, pokey_2_i, g_pokey_0_i, f_pokey_0_i, f_pokey_1_i, f_pokey_2_i, s_pokey_0_i,
                                pokey_idle;
chip_pool_pkg::pokey_i_t        v_pokey_0_i;
chip_pool_pkg::pokey_o_t        pokey_0_o, pokey_1_o, pokey_2_o;
chip_pool_pkg::tms5220rsws_i_t  tms5220rsws_0_i, g_tms5220rsws_0_i, e_tms5220rsws_0_i, s_tms5220rsws_0_i, tms5220rsws_idle;
chip_pool_pkg::tms5220rsws_o_t  tms5220rsws_0_o;
chip_pool_pkg::slapstic_i_t     slapstic_0_i, slapstic_1_i, slapstic_2_i, slapstic_3_i;
chip_pool_pkg::slapstic_i_t     g_slapstic_0_i, g_slapstic_1_i, g_slapstic_2_i, g_slapstic_3_i, slapstic_idle;
chip_pool_pkg::slapstic_o_t     slapstic_0_o, slapstic_1_o, slapstic_2_o, slapstic_3_o;
chip_pool_pkg::slapstic_i_t     slapstic_4_i, slapstic_5_i, slapstic_6_i, slapstic_7_i, slapstic_8_i;
chip_pool_pkg::slapstic_i_t     s_slapstic_2_i, s_slapstic_4_i, s_slapstic_5_i, s_slapstic_6_i, s_slapstic_7_i, s_slapstic_8_i, x_slapstic_2_i;
chip_pool_pkg::slapstic_o_t     slapstic_4_o, slapstic_5_o, slapstic_6_o, slapstic_7_o, slapstic_8_o;
chip_pool_pkg::adc0808_i_t      adc_0_i, f_adc_0_i, e_adc_0_i, s_adc_0_i, adc_idle;
chip_pool_pkg::adc0808_o_t      adc_0_o;
chip_pool_pkg::okim6295_i_t     oki_0_i, oki_0_b, e_oki_0_i, k_oki_0_i, c_oki_0_i, oki_idle;
chip_pool_pkg::okim6295_o_t     oki_0_o;
chip_pool_pkg::via6522_i_t      via6522_0_i, s_via6522_0_i, via_idle;
chip_pool_pkg::via6522_o_t      via6522_0_o;
chip_pool_pkg::m68k_i_t         b_m68k_0_i;
logic                           b_m68k_0_cen_p, b_m68k_0_cen_n;
chip_pool_pkg::t65_i_t          b_t65_0_i;
chip_pool_pkg::ym2151_i_t         b_ym2151_0_i;

always_comb begin
    m68k_idle             = '0;          // reset_n + halt_n 0 hold the CPU in reset (68000 / 68010: external reset =
                                         // RESET and HALT together); every other active-low input inactive
    m68k_idle.dtack_n     = 1'b1;
    m68k_idle.dsack_n     = 2'b11;
    m68k_idle.sterm_n     = 1'b1;
    m68k_idle.berr_n      = 1'b1;
    m68k_idle.vpa_n       = 1'b1;
    m68k_idle.avec_n      = 1'b1;
    m68k_idle.cdis_n      = 1'b1;
    m68k_idle.ipl_n       = 3'b111;
    m68k_idle.br_n        = 1'b1;
    m68k_idle.bgack_n     = 1'b1;
    t65_idle              = '0;
    t65_idle.irq_n        = 1'b1;
    t65_idle.nmi_n        = 1'b1;
    t65_idle.rdy          = 1'b1;
    ym2151_idle           = '0;
    ym2151_idle.rst       = 1'b1;
    ym2151_idle.cs_n      = 1'b1;
    ym2151_idle.we_n      = 1'b1;
    ym2151_idle.rd_n      = 1'b1;
    ym2151_idle.ic_n      = 1'b1;
    pokey_idle            = '0;
    tms5220rsws_idle      = '0;
    tms5220rsws_idle.reset = 1'b1;
    tms5220rsws_idle.rs_n = 1'b1;
    tms5220rsws_idle.ws_n = 1'b1;
    slapstic_idle         = '0;
    slapstic_idle.rst     = 1'b1;
    adc_idle              = '0;
    adc_idle.reset        = 1'b1;
    adc_idle.vin          = {64{1'b1}};
    oki_idle              = '0;
    oki_idle.reset        = 1'b1;
    oki_idle.pin7         = 1'b1;
    via_idle              = '0;
    via_idle.rst          = 1'b1;
end

assign m68k_0_i        = is_g ? g_m68k_0_i : is_e ? e_m68k_0_i : is_f ? f_m68k_0_i : is_k ? k_m68k_0_i : is_s ? s_m68k_0_i
                       : is_a ? a_m68k_0_i : is_c ? c_m68k_0_i : is_x ? x_m68k_0_i : is_b ? b_m68k_0_i : is_v ? v_m68k_0_i : m68k_idle;
assign m68k_0_cen_p    = is_g ? g_m68k_0_cen_p : is_e ? e_m68k_0_cen_p : is_f ? f_m68k_0_cen_p : is_k ? k_m68k_0_cen_p
                       : is_s ? s_m68k_0_cen_p : is_a ? a_m68k_0_cen_p : is_c ? c_m68k_0_cen_p : is_x ? x_m68k_0_cen_p
                       : is_b ? b_m68k_0_cen_p : is_v ? v_m68k_0_cen_p : 1'b0;
assign m68k_0_cen_n    = is_g ? g_m68k_0_cen_n : is_e ? e_m68k_0_cen_n : is_f ? f_m68k_0_cen_n : is_k ? k_m68k_0_cen_n
                       : is_s ? s_m68k_0_cen_n : is_a ? a_m68k_0_cen_n : is_c ? c_m68k_0_cen_n : is_x ? x_m68k_0_cen_n
                       : is_b ? b_m68k_0_cen_n : is_v ? v_m68k_0_cen_n : 1'b0;
assign m68k_1_i        = is_e ? e_m68k_1_i : m68k_idle;
assign m68k_1_cen_p    = is_e ? e_m68k_1_cen_p : 1'b0;
assign m68k_1_cen_n    = is_e ? e_m68k_1_cen_n : 1'b0;
assign t65_0_i         = is_g ? g_t65_0_i : is_e ? e_t65_0_i : is_s ? s_t65_0_i : is_a ? a_t65_0_i : is_c ? c_t65_0_i : is_x ? x_t65_0_i
                       : is_b ? b_t65_0_i : is_v ? v_t65_0_i : t65_idle;
assign ym2151_0_i        = is_g ? g_ym2151_0_i : is_e ? e_ym2151_0_i : is_s ? s_ym2151_0_i : is_a ? a_ym2151_0_i : is_c ? c_ym2151_0_i
                       : is_x ? x_ym2151_0_i : is_b ? b_ym2151_0_i : is_v ? v_ym2151_0_i : ym2151_idle;
assign pokey_0_i       = is_g ? g_pokey_0_i : is_f ? f_pokey_0_i : is_s ? s_pokey_0_i : is_v ? v_pokey_0_i : pokey_idle;
assign pokey_1_i       = is_f ? f_pokey_1_i : pokey_idle;
assign pokey_2_i       = is_f ? f_pokey_2_i : pokey_idle;
assign tms5220rsws_0_i = is_g ? g_tms5220rsws_0_i : is_e ? e_tms5220rsws_0_i : is_s ? s_tms5220rsws_0_i : tms5220rsws_idle;
assign slapstic_0_i    = is_g ? g_slapstic_0_i : slapstic_idle;
assign slapstic_1_i    = is_g ? g_slapstic_1_i : slapstic_idle;
assign slapstic_2_i    = is_g ? g_slapstic_2_i : is_s ? s_slapstic_2_i : is_x ? x_slapstic_2_i : slapstic_idle;
assign slapstic_3_i    = is_g ? g_slapstic_3_i : slapstic_idle;
assign slapstic_4_i    = is_s ? s_slapstic_4_i : slapstic_idle;
assign slapstic_5_i    = is_s ? s_slapstic_5_i : slapstic_idle;
assign slapstic_6_i    = is_s ? s_slapstic_6_i : slapstic_idle;
assign slapstic_7_i    = is_s ? s_slapstic_7_i : slapstic_idle;
assign slapstic_8_i    = is_s ? s_slapstic_8_i : slapstic_idle;
assign adc_0_i         = is_e ? e_adc_0_i : is_f ? f_adc_0_i : is_s ? s_adc_0_i : adc_idle;
assign via6522_0_i     = is_s ? s_via6522_0_i : via_idle;
assign oki_0_b         = is_e ? e_oki_0_i : is_k ? k_oki_0_i : is_c ? c_oki_0_i : oki_idle;

m68ksv_fleet #(.CPU(68010), .RES(1)) m68k_0
(
    .clk(clk), .cen_p(m68k_0_cen_p), .cen_n(m68k_0_cen_n), .i(m68k_0_i), .o(m68k_0_o)
);

m68ksv_fleet #(.CPU(68000), .RES(1)) m68k_1
(
    .clk(clk), .cen_p(m68k_1_cen_p), .cen_n(m68k_1_cen_n), .i(m68k_1_i), .o(m68k_1_o)
);

t65sv_t65 t65_0
(
    .clk(clk), .i(t65_0_i), .o(t65_0_core), .sync(t65_0_sync)
);
assign t65_0_o.a    = t65_0_core.a;
assign t65_0_o.dout = t65_0_core.dout;
assign t65_0_o.rw   = t65_0_core.rw;
assign t65_0_o.sync = t65_0_sync;

ym2151sv_fleet ym2151_0 (.clk(clk), .i(ym2151_0_i), .o(ym2151_0_o));

chip_pool_pkg::pokey_i_t [2:0] pokey_i;
chip_pool_pkg::pokey_o_t [2:0] pokey_o;
assign pokey_i[0] = pokey_0_i;
assign pokey_i[1] = pokey_1_i;
assign pokey_i[2] = pokey_2_i;
assign pokey_0_o  = pokey_o[0];
assign pokey_1_o  = pokey_o[1];
assign pokey_2_o  = pokey_o[2];

genvar kn;
generate
    for (kn = 0; kn < 3; kn = kn + 1) begin : pokey_slot
        pokey_glue #(.POT_CMP(8'h00)) pokey
        (
            .clk(clk), .ce(pokey_i[kn].ce), .enable_179(1'b1), .addr(pokey_i[kn].addr), .data_in(pokey_i[kn].din),
            .wr_en(pokey_i[kn].wr_en), .reset_n(pokey_i[kn].reset_n),
            .keyboard_scan_enable(1'b0), .keyboard_scan(), .keyboard_response(2'b11), .pot_in(pokey_i[kn].pot_in),
            .sio_in1(1'b1), .sio_in2(1'b1), .sio_in3(1'b1), .data_out(pokey_o[kn].dout),
            .channel_0_out(pokey_o[kn].ch0), .channel_1_out(pokey_o[kn].ch1),
            .channel_2_out(pokey_o[kn].ch2), .channel_3_out(pokey_o[kn].ch3),
            .irq_n_out(), .sio_out1(), .sio_out2(), .sio_out3(),
            .sio_clockin_in(1'b1), .sio_clockin_out(), .sio_clockin_oe(), .sio_clockout(),
            .pot_reset(), .pot_count(pokey_o[kn].pot_count)
        );
    end
endgenerate

tms5220_rsws #(.CLK_HZ(CLK_HZ), .TMS_HZ(650_826)) tms5220rsws_0
(
    .clk(clk), .reset(tms5220rsws_0_i.reset), .pause(tms5220rsws_0_i.pause),
    .rs_n(tms5220rsws_0_i.rs_n), .ws_n(tms5220rsws_0_i.ws_n), .d_in(tms5220rsws_0_i.d_in),
    .d_out(tms5220rsws_0_o.d_out), .ready_n(tms5220rsws_0_o.ready_n), .int_n(tms5220rsws_0_o.int_n),
    .audio(tms5220rsws_0_o.audio)
);

slapstic #(.CHIP(104)) slapstic_0
(
    .clk(clk), .rst(slapstic_0_i.rst), .access(slapstic_0_i.access), .cs(slapstic_0_i.cs), .a(slapstic_0_i.a),
    .bank(slapstic_0_o.bank)
);
slapstic #(.CHIP(106)) slapstic_1
(
    .clk(clk), .rst(slapstic_1_i.rst), .access(slapstic_1_i.access), .cs(slapstic_1_i.cs), .a(slapstic_1_i.a),
    .bank(slapstic_1_o.bank)
);
slapstic #(.CHIP(107)) slapstic_2
(
    .clk(clk), .rst(slapstic_2_i.rst), .access(slapstic_2_i.access), .cs(slapstic_2_i.cs), .a(slapstic_2_i.a),
    .bank(slapstic_2_o.bank)
);
slapstic #(.CHIP(118)) slapstic_3
(
    .clk(clk), .rst(slapstic_3_i.rst), .access(slapstic_3_i.access), .cs(slapstic_3_i.cs), .a(slapstic_3_i.a),
    .bank(slapstic_3_o.bank)
);
slapstic #(.CHIP(103)) slapstic_4
(
    .clk(clk), .rst(slapstic_4_i.rst), .access(slapstic_4_i.access), .cs(slapstic_4_i.cs), .a(slapstic_4_i.a),
    .bank(slapstic_4_o.bank)
);
slapstic #(.CHIP(105)) slapstic_5
(
    .clk(clk), .rst(slapstic_5_i.rst), .access(slapstic_5_i.access), .cs(slapstic_5_i.cs), .a(slapstic_5_i.a),
    .bank(slapstic_5_o.bank)
);
slapstic #(.CHIP(108)) slapstic_6
(
    .clk(clk), .rst(slapstic_6_i.rst), .access(slapstic_6_i.access), .cs(slapstic_6_i.cs), .a(slapstic_6_i.a),
    .bank(slapstic_6_o.bank)
);
slapstic #(.CHIP(109)) slapstic_7
(
    .clk(clk), .rst(slapstic_7_i.rst), .access(slapstic_7_i.access), .cs(slapstic_7_i.cs), .a(slapstic_7_i.a),
    .bank(slapstic_7_o.bank)
);
slapstic #(.CHIP(110)) slapstic_8
(
    .clk(clk), .rst(slapstic_8_i.rst), .access(slapstic_8_i.access), .cs(slapstic_8_i.cs), .a(slapstic_8_i.a),
    .bank(slapstic_8_o.bank)
);

// 6522 VIA (System 1 speech board): ce = the board's 6502 cycle
via6522 via6522_0
(
    .clk(clk), .rst(via6522_0_i.rst), .ce(via6522_0_i.ce), .res(via6522_0_i.res), .cs(via6522_0_i.cs),
    .rw(via6522_0_i.rw), .rs(via6522_0_i.rs), .din(via6522_0_i.din), .dout(via6522_0_o.dout), .irq_n(via6522_0_o.irq_n),
    .pa_i(via6522_0_i.pa_i), .pa_o(via6522_0_o.pa_o), .pa_oe(via6522_0_o.pa_oe),
    .pb_i(via6522_0_i.pb_i), .pb_o(via6522_0_o.pb_o), .pb_oe(via6522_0_o.pb_oe),
    .ca1(via6522_0_i.ca1), .ca2_i(via6522_0_i.ca2_i), .ca2_o(via6522_0_o.ca2_o), .ca2_oe(via6522_0_o.ca2_oe),
    .cb1_i(via6522_0_i.cb1_i), .cb1_o(via6522_0_o.cb1_o), .cb1_oe(via6522_0_o.cb1_oe),
    .cb2_i(via6522_0_i.cb2_i), .cb2_o(via6522_0_o.cb2_o), .cb2_oe(via6522_0_o.cb2_oe)
);

// OKI M6295: the board drives the chip pins (JSA II: cen = 3.579545 / 3 MHz = clk / 36; Klax: 14.318181 / 16 MHz = clk / 48);
// the dispatcher answers its
// ROM reads from the index-0 "oki" region (game_cfg bytes 17-18) through ddr_rom's byte port
wire [21:0] oki_base = {game_cfg[145:136], 12'h000};
always_comb begin
    oki_0_i          = oki_0_b;
    oki_0_i.rom_data = rom_b_q;
    oki_0_i.rom_ok   = rom_b_rdy;
end
assign rom_b_en   = (is_e || is_k || is_c) && !reset && oki_0_o.rom_rd;
assign rom_b_addr = {3'd0, oki_base + {4'd0, oki_0_o.rom_addr}};

okim6295 oki_0
(
    .clk(clk), .reset(oki_0_i.reset), .cen(oki_0_i.cen), .pin7(oki_0_i.pin7), .vrst(oki_0_i.vrst), .wr(oki_0_i.wr),
    .din(oki_0_i.din), .dout(oki_0_o.dout), .idle(oki_0_o.idle), .rom_addr(oki_0_o.rom_addr), .rom_rd(oki_0_o.rom_rd),
    .rom_data(oki_0_i.rom_data), .rom_ok(oki_0_i.rom_ok), .sample(oki_0_o.sample), .sample_ce(oki_0_o.sample_ce)
);

// ADC0809: 14.318181 / 16 MHz (Escape, System 1) and 12.096 / 16 MHz (Food Fight) = clk / 48 on both clock sets
adc0808 #(.DIV(48)) adc_0
(
    .clk(clk), .reset(adc_0_i.reset), .start(adc_0_i.start), .ale(adc_0_i.ale), .aos(adc_0_i.aos), .rd(adc_0_i.rd),
    .addr(adc_0_i.addr), .vin(adc_0_i.vin), .dout(adc_0_o.dout), .eoc(adc_0_o.eoc), .eoc_ff(adc_0_o.eoc_ff)
);

/////////////////////////////  Shared ROM blocks  /////////////////////////////

//   One packed store, linear index-0 load, per-region bases from game_cfg (layout: tools/gen_mra.py EXTENT / ROLES).
//   Largest set guts = 2,310,144 bytes, so the board address is ROM_SPAN bits wide. The block below is the test
//   card's 4 KB store; the full store's home (DDR3 through ddr_rom) is an open decision in the Pool contract note.

localparam int ROM_SPAN = 22;
localparam int ROM_AW   = 12;

logic [ROM_AW-1:0]   tc_rom_a;
logic [ROM_SPAN-1:0] g_rom_a, e_rom_a, f_rom_a;
/* verilator lint_off UNUSED */
logic [ROM_SPAN-1:0] rom_a;
/* verilator lint_on UNUSED */
logic  [7:0] rom_d;

assign rom_a = is_tc ? {{(ROM_SPAN-ROM_AW){1'b0}}, tc_rom_a} : is_g ? g_rom_a : is_e ? e_rom_a : is_f ? f_rom_a : '0;

// ROM cache over the DDR3 row port (ddr_rom in the top level): CPU program bytes. Eight banks (board's rc_bank: 0 =
// maincpu_hi, 1 = maincpu_lo, 2 = sound CPU, 3 = extra_hi, 4 = extra_lo, 5-7 free) x 64 direct-mapped lines of 8 bytes,
// invalidated by reset (held during every download).
// Handshake: the board holds rc_req (with rc_bank / rc_a) until the rc_ack pulse, then drops it for at least a clock.
logic        rc_req, f_rc_req, g_rc_req, e_rc_req, k_rc_req, s_rc_req, a_rc_req, c_rc_req, x_rc_req, rc_ack;
logic  [2:0] rc_bank, f_rc_bank, g_rc_bank, e_rc_bank, k_rc_bank, s_rc_bank, a_rc_bank, c_rc_bank, x_rc_bank;
logic [21:0] rc_a, f_rc_a, g_rc_a, e_rc_a, k_rc_a, s_rc_a, a_rc_a, c_rc_a, x_rc_a;
logic        v_rc_req;
logic  [2:0] v_rc_bank;
logic [21:0] v_rc_a;
logic  [7:0] rc_d;
logic        b_rc_req;
logic  [2:0] b_rc_bank;
logic [21:0] b_rc_a;
assign rc_req  = is_g ? g_rc_req  : is_e ? e_rc_req  : is_f ? f_rc_req  : is_k ? k_rc_req  : is_s ? s_rc_req  : is_a ? a_rc_req  : is_c ? c_rc_req  : is_x ? x_rc_req
               : is_b ? b_rc_req : is_v ? v_rc_req : 1'b0;
assign rc_bank = is_g ? g_rc_bank : is_e ? e_rc_bank : is_f ? f_rc_bank : is_k ? k_rc_bank : is_s ? s_rc_bank : is_a ? a_rc_bank : is_c ? c_rc_bank : is_x ? x_rc_bank
               : is_b ? b_rc_bank : is_v ? v_rc_bank : 3'd0;
assign rc_a    = is_g ? g_rc_a    : is_e ? e_rc_a    : is_f ? f_rc_a    : is_k ? k_rc_a    : is_s ? s_rc_a    : is_a ? a_rc_a    : is_c ? c_rc_a    : is_x ? x_rc_a
               : is_b ? b_rc_a : is_v ? v_rc_a : 22'd0;

localparam [2:0] C_IDLE = 3'd0, C_RD = 3'd1, C_CMP = 3'd2, C_FILL = 3'd3, C_WAIT = 3'd4;
logic  [2:0] c_st = C_IDLE;
logic        p_rreq, p_rdy, t_rreq, t_rdy;           // row reads: program cache, tile cache (arbiter below)
logic [18:0] p_raddr, t_raddr;
logic [21:0] c_a;
logic  [2:0] c_bank;
logic [63:0] c_data [0:511];
logic [12:0] c_tag  [0:511];
logic [511:0] c_valid = '0;
logic [63:0] c_dq;
logic [12:0] c_tq;
logic        c_vq;
wire   [8:0] c_idx = {c_bank, c_a[8:3]};
wire         c_we  = c_st == C_FILL && p_rdy && !reset;

// line store (no reset: block RAM), read every clock at c_idx
always_ff @(posedge clk) begin
    if (c_we) begin
        c_data[c_idx] <= rom_q;
        c_tag[c_idx]  <= c_a[21:9];
    end
    c_dq <= c_data[c_idx];
    c_tq <= c_tag[c_idx];
end

always_ff @(posedge clk) begin
    p_rreq  <= 1'b0;
    rc_ack  <= 1'b0;
    if (reset) begin
        c_st    <= C_IDLE;
        c_valid <= '0;
    end
    else case (c_st)
        C_IDLE: if (rc_req) begin c_a <= rc_a; c_bank <= rc_bank; c_st <= C_RD; end
        C_RD: begin
            c_vq <= c_valid[c_idx];
            c_st <= C_CMP;
        end
        C_CMP:
            if (c_vq && c_tq == c_a[21:9]) begin
                rc_d   <= c_dq[{c_a[2:0], 3'b000} +: 8];
                rc_ack <= 1'b1;
                c_st   <= C_WAIT;
            end
            else begin
                p_rreq  <= 1'b1;
                p_raddr <= c_a[21:3];
                c_st    <= C_FILL;
            end
        C_FILL:
            if (p_rdy) begin
                c_valid[c_idx] <= 1'b1;
                rc_d   <= rom_q[{c_a[2:0], 3'b000} +: 8];
                rc_ack <= 1'b1;
                c_st   <= C_WAIT;
            end
        C_WAIT: if (!rc_req) c_st <= C_IDLE;
        default: c_st <= C_IDLE;
    endcase
end

// Tile cache (graphics in DDR3): one line = one 8 x 8 tile, all four planes (plane p = 64 bits at tk_q[64p +: 64],
// row y = byte y of it), 512 lines direct-mapped on the plane-0 row address. The board gives the plane-0 byte address
// (8-aligned) and the plane stride; a miss reads the four plane rows from DDR3, issued back to back (the image is stored
// as dumped; nothing is reordered at load). tk_dsc_en: bytes inside [tk_dsc_base, + 0x8000) are address-scrambled
// (Vindicators Part II ROM 2J: offset i reads i' = (i & 0x4000) | (i << 11 & 0x3800) | (i >> 3 & 0x07FF)); such a
// plane is gathered at runtime, one byte from each of 8 row reads. Handshake as the ROM cache.
// Requests come from the shared video engine (Gauntlet, Escape, Klax, System 1, Blasteroids, Skull & Crossbones, Xybots).
logic         tk_req, ve_tk_req, tk_ack, tk_dsc_en, g_tk_dsc_en, e_tk_dsc_en, k_tk_dsc_en;
logic         s_tk_dsc_en, a_tk_dsc_en, c_tk_dsc_en, x_tk_dsc_en;
logic  [21:0] a_tk_dsc_base, c_tk_dsc_base;
logic  [21:0] tk_a, ve_tk_a, tk_dsc_base, g_tk_dsc_base, e_tk_dsc_base, k_tk_dsc_base, s_tk_dsc_base, x_tk_dsc_base;
logic         v_tk_dsc_en;
logic  [21:0] v_tk_dsc_base;
logic  [19:0] tk_stride, ve_tk_stride;
logic [255:0] tk_q;
logic         b_tk_dsc_en;
logic  [21:0] b_tk_dsc_base;
wire          is_ve = is_g || is_e || is_k || is_s || is_a || is_c || is_x || is_b || is_v;   // boards rendered by the shared video engine
assign tk_req      = is_ve ? ve_tk_req    : 1'b0;
assign tk_a        = is_ve ? ve_tk_a      : 22'd0;
assign tk_stride   = is_ve ? ve_tk_stride : 20'd0;
assign tk_dsc_en   = is_g ? g_tk_dsc_en   : is_e ? e_tk_dsc_en   : is_k ? k_tk_dsc_en   : is_s ? s_tk_dsc_en   : is_a ? a_tk_dsc_en   : is_c ? c_tk_dsc_en   : is_x ? x_tk_dsc_en
                   : is_b ? b_tk_dsc_en : is_v ? v_tk_dsc_en : 1'b0;
assign tk_dsc_base = is_g ? g_tk_dsc_base : is_e ? e_tk_dsc_base : is_k ? k_tk_dsc_base : is_s ? s_tk_dsc_base : is_a ? a_tk_dsc_base : is_c ? c_tk_dsc_base : is_x ? x_tk_dsc_base
                   : is_b ? b_tk_dsc_base : is_v ? v_tk_dsc_base : 22'd0;

localparam int RD_INFL = 8;                          // DDR3 row reads in flight at most (= ddr_rom ROW_INFL, top)
localparam [2:0] T_CLR = 3'd0, T_IDLE = 3'd1, T_RD = 3'd2, T_CMP = 3'd3, T_FET = 3'd4, T_FIN = 3'd5, T_WAIT = 3'd6;
logic   [2:0] t_st = T_CLR;
logic   [8:0] t_clr;
logic  [21:0] t_a, t_dbase;
logic  [19:0] t_stride;
logic         t_dsc;
logic [255:0] t_line;
logic [255:0] t_data [0:511];
logic  [10:0] t_tag  [0:511];                        // {valid, tag}
logic [255:0] t_dq;
logic  [10:0] t_tq;
wire    [8:0] t_idx    = t_st == T_CLR ? t_clr : t_a[11:3];
wire          t_tag_we = t_st == T_CLR || t_st == T_FIN;

// miss fetch, issue side: plane i_p at byte address i_pa; byte i_b of a gathered (scrambled) plane
logic   [1:0] i_p;
logic   [2:0] i_b;
logic  [21:0] i_pa;
logic         i_done;                                // every read of the tile issued
wire          i_g     = t_dsc && i_pa >= t_dbase && i_pa < t_dbase + 22'h8000;
wire   [14:0] i_off   = i_pa[14:0] + {12'd0, i_b} - t_dbase[14:0];                       // offset in the 32 KB chip
wire   [14:0] i_soff  = (i_off & 15'h4000) | ((i_off << 11) & 15'h3800) | ((i_off >> 3) & 15'h07FF);
wire   [21:0] i_gaddr = t_dbase + {7'd0, i_soff};                                        // scrambled byte address

// answer side: one descriptor per read in flight {gathered, plane, byte, byte offset in the row}, in issue order
logic   [8:0] t_ds [RD_INFL];
logic   [2:0] t_dwp, t_drp;
logic   [3:0] t_out;                                 // tile reads issued, not answered
wire    [8:0] t_dh = t_ds[t_drp];
logic         t_take;                                // the row arbiter takes the read presented this clock

assign t_rreq  = t_st == T_FET && !i_done;           // level: a read to issue (t_raddr), taken on t_take
assign t_raddr = i_g ? i_gaddr[21:3] : i_pa[21:3];

always_ff @(posedge clk) begin
    if (t_st == T_FIN) t_data[t_idx] <= t_line;
    if (t_tag_we) t_tag[t_idx] <= t_st == T_CLR ? 11'd0 : {1'b1, t_a[21:12]};
    t_dq <= t_data[t_idx];
    t_tq <= t_tag[t_idx];
end

always_ff @(posedge clk) begin
    tk_ack <= 1'b0;
    if (reset) begin
        t_st  <= T_CLR;
        t_clr <= 9'd0;
        t_dwp <= 3'd0;
        t_drp <= 3'd0;
        t_out <= 4'd0;
    end
    else case (t_st)
        T_CLR: begin
            t_clr <= t_clr + 9'd1;
            if (t_clr == 9'd511) t_st <= T_IDLE;
        end
        T_IDLE:
            if (tk_req) begin
                t_a      <= tk_a;
                t_stride <= tk_stride;
                t_dsc    <= tk_dsc_en;
                t_dbase  <= tk_dsc_base;
                t_st     <= T_RD;
            end
        T_RD: t_st <= T_CMP;
        T_CMP:
            if (t_tq == {1'b1, t_a[21:12]}) begin
                tk_q   <= t_dq;
                tk_ack <= 1'b1;
                t_st   <= T_WAIT;
            end
            else begin
                i_p    <= 2'd0;
                i_b    <= 3'd0;
                i_pa   <= t_a;
                i_done <= 1'b0;
                t_st   <= T_FET;
            end
        // issue the planes' reads back to back (the arbiter paces them), collect the answers in order
        T_FET: begin
            if (t_take) begin
                t_ds[t_dwp] <= {i_g, i_p, i_b, i_g ? i_gaddr[2:0] : 3'd0};
                t_dwp       <= t_dwp + 3'd1;
                if (i_g && i_b != 3'd7) i_b <= i_b + 3'd1;
                else if (i_p != 2'd3) begin
                    i_p  <= i_p + 2'd1;
                    i_b  <= 3'd0;
                    i_pa <= i_pa + {2'd0, t_stride};
                end
                else i_done <= 1'b1;
            end
            if (t_rdy) begin
                t_drp <= t_drp + 3'd1;
                if (t_dh[8]) t_line[{t_dh[7:6], t_dh[5:3], 3'b000} +: 8] <= rom_q[{t_dh[2:0], 3'b000} +: 8];
                else         t_line[{t_dh[7:6], 6'b000000} +: 64]        <= rom_q;
            end
            t_out <= t_out + {3'd0, t_take} - {3'd0, t_rdy};
            if (i_done && t_out == 4'd0) t_st <= T_FIN;
        end
        T_FIN: begin                                  // the last answer is in t_line: write the line, hand it over
            tk_q   <= t_line;
            tk_ack <= 1'b1;
            t_st   <= T_WAIT;
        end
        T_WAIT: if (!tk_req) t_st <= T_IDLE;
        default: t_st <= T_IDLE;
    endcase
end

// DDR3 row port: up to RD_INFL reads in flight (ddr_rom ROW_INFL), answered in issue order; an owner FIFO routes each
// answer (rom_q is valid with rom_rdy only: the next answer can land on the next clock). The program cache's single
// read goes first when it waits (a CPU stall); the tile cache's reads take every other slot.
logic   [3:0] r_out = 4'd0;                          // reads in flight (not reset: answers still come back)
logic         r_own [RD_INFL];                       // 1 = tile cache
logic   [2:0] r_wp = 3'd0, r_rp = 3'd0;
logic         p_pend;
logic  [18:0] p_raddr_q;
wire          r_can  = r_out < 4'd8;                // RD_INFL
wire          p_want = p_pend || p_rreq;
wire          p_take = p_want && r_can && !reset;
assign        t_take = t_rreq && r_can && !p_want && !reset;
assign        t_rdy  = rom_rdy && r_out != 4'd0 && r_own[r_rp];
assign        p_rdy  = rom_rdy && r_out != 4'd0 && !r_own[r_rp];
always_ff @(posedge clk) begin
    rom_req <= 1'b0;
    if (reset) p_pend <= 1'b0;
    else begin
        if (p_rreq) p_pend <= 1'b1;
        if (p_take) begin
            rom_req     <= 1'b1;
            rom_addr    <= {3'd0, p_rreq ? p_raddr : p_raddr_q, 3'b000};
            r_own[r_wp] <= 1'b0;
            p_pend      <= 1'b0;
        end
        else if (t_take) begin
            rom_req     <= 1'b1;
            rom_addr    <= {3'd0, t_raddr, 3'b000};
            r_own[r_wp] <= 1'b1;
        end
    end
    if (p_take || t_take) r_wp <= r_wp + 3'd1;
    if (rom_rdy && r_out != 4'd0) r_rp <= r_rp + 3'd1;
    r_out <= r_out + {3'd0, p_take || t_take} - {3'd0, rom_rdy && r_out != 4'd0};
    if (p_rreq) p_raddr_q <= p_raddr;
end

// Graphics window: index-0 bytes 0x0000-0x7FFF kept in BRAM as they download (tools/gen_mra.py PACK_ORDER: chars
// first on every machine; Food Fight chars 0x0000, nvram 0x2000, obj 0x3000; System 1 chars 0x0000, proms 0x4000). Port A = the download, then board reads
// (the board is in reset during every download); port B = board reads. One clock to q.
logic [14:0] gw_a0, gw_a1, f_gw_a0, f_gw_a1, g_gw_a0, e_gw_a0, s_gw_a0, s_gw_a1, c_gw_a0, x_gw_a0;
logic [14:0] v_gw_a0;
logic  [7:0] gw_q0, gw_q1;
wire         gw_load = ioctl_wr0 && ioctl_addr[24:15] == 10'd0;
assign gw_a0 = is_g ? g_gw_a0 : is_e ? e_gw_a0 : is_f ? f_gw_a0 : is_s ? s_gw_a0 : is_c ? c_gw_a0 : is_x ? x_gw_a0 : is_v ? v_gw_a0 : 15'd0;
assign gw_a1 = is_f ? f_gw_a1 : is_s ? s_gw_a1 : 15'd0;

dpram_dc #(.widthad_a(15)) gfx_window
(
    .clock_a(clk), .address_a(gw_load ? ioctl_addr[14:0] : gw_a1), .data_a(ioctl_dout), .wren_a(gw_load),
    .q_a(gw_q1),
    .clock_b(clk), .address_b(gw_a0), .data_b(8'd0), .wren_b(1'b0),
    .q_b(gw_q0)
);

dpram_dc #(.widthad_a(ROM_AW)) rom
(
    .clock_a(clk), .address_a(ioctl_addr[ROM_AW-1:0]), .data_a(ioctl_dout), .wren_a(ioctl_wr0 && ioctl_addr[24:ROM_AW] == '0),
    .q_a(),
    .clock_b(clk), .address_b(rom_a[ROM_AW-1:0]), .data_b(8'd0), .wren_b(1'b0),
    .q_b(rom_d)
);

/////////////////////////////  Shared RAM pool  /////////////////////////////

//   block  AW  Gauntlet board                    Escape board                          Food Fight board
//   0      11  EEPROM 2804 512 B                 EEPROM 2804 512 B                     X2212 256 x 4      (port B: NVRAM save, dispatcher)
//   1 / 2  15  work RAM 8 KB (hi / lo)           shared RAM 64 KB (hi / lo; A main, B extra CPU)  RAM 014000 4 KB
//   3 / 4  12  playfield 8 KB                    playfield 8 KB                        playfield 2 KB
//   5 / 6  12  motion objects 8 KB               motion objects 8 KB                   sprite RAM 256 B
//   7 / 8  11  alpha + slip 4 KB                 alpha + slip 4 KB                     RAM 018000 4 KB
//   9 / 10 11  palette 2 KB                      palette 4 KB                          palette 256 B (block 9)
//   11/ 12 13  RAM 904000 4 KB                   RAM 3f5000 12 KB                      -
//   13 / 14 13/12 line buffers (PF+MO / alpha)   playfield_ext 8 KB                    13: line buffers
//   15     13  6502 RAM 4 KB                     JSA 6502 RAM 8 KB                     -
//   16 / 17 13/12 -                              line buffers (PF+MO / alpha)          -
//   18     12  -                                 MO priority line buffers              -
//   Klax board: 0 EEPROM 2816 2 KB, 3/4 playfield + SLIP, 5/6 MO, 7/8 playfield_ext, 9/10 palette (entry hi / lo byte),
//   11/12 RAM 3F2800-3F3FFF, 13 PF + MO line buffers (8-slot ring), 1/2 + 15 program word cache (data, tags); 14, 16-18 unused
//   System 1 board: 0 EEPROM 2804 512 B, 1/2 + 16 program word cache (data, tags), 3/4 playfield, 5/6 MO, 7/8 alpha,
//   9/10 palette, 11/12 RAM 400000, 13 PF + MO line buffers (8-slot ring), 14 alpha line buffers, 15 6502 RAM; 17-18 unused
//   Vindicators board: 0 EEPROM 2804 512 B, 1/2 + 13 program word cache (data, tags), 3/4 playfield, 5/6 MO, 7/8 alpha +
//   SLIP, 9/10 palette, 11/12 RAM 3F5000, 15 6502 RAM, 16 PF + MO / 17 alpha / 18 {stain, priority} line buffers; 14 unused
//   Bad Lands board: 0 EEPROM 2816 2 KB, 1/2 + 16 program word cache (data, tags), 3/4 playfield, 5/6 MO, 9/10 palette
//   (entry hi / lo byte), 11/12 RAM FFF200-FFFFFF, 13 PF + MO line buffers (8-slot ring), 15 6502 RAM; 7/8, 14, 17-18 unused
//   Blasteroids board: 0 EEPROM 2804 512 B, 1/2 + 16 program word cache (data, tags), 3/4 playfield, 5/6 MO, 7 priority
//   RAM, 9/10 palette, 14/17 RAM 806000 (hi / lo), 15 6502 RAM, 13 playfield line buffers {slot, x10}, 11 MO line
//   buffers {slot, x10} (8-slot ring, wide raster); 8, 12, 18 unused
//   Skull & Crossbones board: 0 EEPROM 2816 2 KB, 1/2 + 16 program word cache (data, tags), 3/4 playfield, 5/6 MO (2
//   banks), 7/8 alpha + SLIP, 9/10 palette, 11/12 playfield extension + RAM FFE000, 15 6502 RAM, 13 PF + MO line buffers
//   {layer, slot, x10}, 14 MO {colour bit 3, priority} line buffers, 17 alpha line buffers (4-slot ring, wide raster);
//   18 unused
//   Xybots board: 0 EEPROM 2804 512 B, 1/2 + 16 program word cache (data, tags), 3/4 playfield, 5/6 MO, 7/8 alpha,
//   9/10 palette, 11/12 RAM 801000, 13 PF + MO line buffers (8-slot ring), 14 alpha line buffers, 15 JSA 6502 RAM,
//   17 MO priority line buffers; 18 unused
localparam int RAM_BLOCKS = 19;

ram_pool_pkg::pram_i_t [0:0]            tc_pr_i;
ram_pool_pkg::pram_i_t [RAM_BLOCKS-1:0] tc_pool_i, g_pr_i, e_pr_i, f_pr_i, k_pr_i, s_pr_i, a_pr_i, c_pr_i, x_pr_i, pool_i;
ram_pool_pkg::pram_i_t [RAM_BLOCKS-1:0] v_pr_i;
ram_pool_pkg::pram_o_t [RAM_BLOCKS-1:0] pool_o;
ram_pool_pkg::pram_i_t [RAM_BLOCKS-1:0] b_pr_i;

always_comb begin
    tc_pool_i    = '0;
    tc_pool_i[0] = tc_pr_i[0];
end

// Board NVRAM = RAM block 0 on every board (EEPROM 2804 / X2212). Its port B belongs to the dispatcher: the index-4
// download (.nvm) writes it, nvram.v reads it for the save. nv_loaded tells the boards to skip their power-on NVRAM
// defaults (blank EEPROM fill, the ROM set's default NVRAM region) because a saved image was loaded; a ROM download clears it.
ram_pool_pkg::pram_i_t [RAM_BLOCKS-1:0] pool_sel;
logic nv_loaded = 1'b0;
always_ff @(posedge clk) begin
    if (ioctl_wr0) nv_loaded <= 1'b0;
    if (ioctl_wr4) nv_loaded <= 1'b1;
end

assign pool_sel = is_tc ? tc_pool_i : is_g ? g_pr_i : is_e ? e_pr_i : is_f ? f_pr_i : is_k ? k_pr_i : is_s ? s_pr_i
                : is_a ? a_pr_i : is_c ? c_pr_i : is_x ? x_pr_i : is_b ? b_pr_i : is_v ? v_pr_i : '0;
// Food Fight hiscore: port B of its work RAM blocks (unused by the board) belongs to hiscore.v. 014000-017FFF (mirror
// 3E3000) = blocks 1 / 2, 018000-01BFFF = blocks 7 / 8; even byte = the high block, odd = the low; word = a[11:1].
wire       hs_r1 = hs_a[16:14] == 3'b101;
wire       hs_r2 = hs_a[16:14] == 3'b110;
wire       hs_hb = ~hs_a[0];
logic [1:0] hs_src;                                 // RAM q is one clock behind its address: select registered with it
always_ff @(posedge clk) hs_src <= {hs_r2, hs_hb};
always_comb begin
    pool_i           = pool_sel;
    pool_i[0].b_addr = ioctl_wr4 ? {5'd0, ioctl_addr[10:0]} : {5'd0, nv_addr};
    pool_i[0].b_d    = ioctl_dout;
    pool_i[0].b_we   = ioctl_wr4;
    if (is_f) begin
        pool_i[1].b_addr = {5'd0, hs_a[11:1]};  pool_i[1].b_d = hs_d;  pool_i[1].b_we = hs_we && hs_r1 &&  hs_hb;
        pool_i[2].b_addr = {5'd0, hs_a[11:1]};  pool_i[2].b_d = hs_d;  pool_i[2].b_we = hs_we && hs_r1 && !hs_hb;
        pool_i[7].b_addr = {5'd0, hs_a[11:1]};  pool_i[7].b_d = hs_d;  pool_i[7].b_we = hs_we && hs_r2 &&  hs_hb;
        pool_i[8].b_addr = {5'd0, hs_a[11:1]};  pool_i[8].b_d = hs_d;  pool_i[8].b_we = hs_we && hs_r2 && !hs_hb;
    end
end
assign nv_q = pool_o[0].b_q;
assign hs_q = hs_src[1] ? (hs_src[0] ? pool_o[7].b_q : pool_o[8].b_q) : (hs_src[0] ? pool_o[1].b_q : pool_o[2].b_q);

function automatic int ram_aw(input int n);
    case (n)
        0:              ram_aw = 11;
        1, 2:           ram_aw = 15;
        3, 4, 5, 6:     ram_aw = 12;
        7, 8, 9, 10:    ram_aw = 11;
        11, 12, 13, 15, 16: ram_aw = 13;
        default:        ram_aw = 12;
    endcase
endfunction

genvar pn;
generate
    for (pn = 0; pn < RAM_BLOCKS; pn = pn + 1) begin : rpool
        localparam int AW = ram_aw(pn);
        dpram_dc #(.widthad_a(AW)) ram
        (
            .clock_a(clk), .address_a(pool_i[pn].a_addr[AW-1:0]), .data_a(pool_i[pn].a_d), .wren_a(pool_i[pn].a_we),
            .q_a(pool_o[pn].a_q),
            .clock_b(clk), .address_b(pool_i[pn].b_addr[AW-1:0]), .data_b(pool_i[pn].b_d), .wren_b(pool_i[pn].b_we),
            .q_b(pool_o[pn].b_q)
        );
    end
endgenerate

/////////////////////////////  Shared video engine  /////////////////////////////

// One Atari playfield / motion object / alpha renderer (rtl/dispatcher/atari_video.sv) for the Gauntlet, Escape, Klax,
// System 1, Blasteroids and Skull & Crossbones (wide raster) and Xybots boards. The active board drives ve_i (timing, knobs, its format glue) and maps the engine's RAM indices
// (ve_o) onto its pool blocks; the engine reads the pool data here and owns the tile cache requests. Ports:
// atari_video_pkg (Pool contract in Claude/atari68k_core_2026-11-22.md).
atari_video_pkg::ve_i_t ve_i, g_ve_i, e_ve_i, k_ve_i, s_ve_i, a_ve_i, c_ve_i, x_ve_i;
atari_video_pkg::ve_i_t v_ve_i;
atari_video_pkg::ve_o_t ve_o;
atari_video_pkg::ve_i_t b_ve_i;
logic [10:0] ve_al_rb;
logic  [3:0] ve_st_d;
assign ve_i = is_g ? g_ve_i : is_e ? e_ve_i : is_k ? k_ve_i : is_s ? s_ve_i : is_a ? a_ve_i : is_c ? c_ve_i : is_x ? x_ve_i
            : is_b ? b_ve_i : is_v ? v_ve_i : '0;

atari_video ve
(
    .clk(clk),
    .crt_flip(crt_flip),
    .i(ve_i),
    .o(ve_o),
    .al_rb(ve_al_rb),
    .st_d(ve_st_d),
    .pfq({pool_o[3].b_q, pool_o[4].b_q}),
    .pfxq(is_k ? pool_o[7].b_q : pool_o[13].b_q),   // playfield_ext upper byte (colour): Klax block 7, Escape 13
    .moq({pool_o[5].b_q, pool_o[6].b_q}),
    .alq({pool_o[7].b_q, pool_o[8].b_q}),
    .gw_q0(gw_q0),
    .gw_q1(gw_q1),
    .tk_req(ve_tk_req),
    .tk_a(ve_tk_a),
    .tk_stride(ve_tk_stride),
    .tk_q(tk_q),
    .tk_ack(tk_ack),
    .lbq_mo(pool_o[16].a_q),                     // Escape stain pass: MO line buffer
    .lbq_pri(pool_o[18].a_q[2:0])                // Escape stain pass: priority line buffer
);

/////////////////////////////  Boards  /////////////////////////////

logic        tc_ce, tc_hs, tc_vs, tc_hb, tc_vb;
logic  [7:0] tc_r, tc_g, tc_b, tc_hs_d;
logic signed [15:0] tc_audio;

testcard_board testcard
(
    .clk(clk),
    .reset(reset | ~is_tc),
    .pause(pause),
    .ce_pix(tc_ce),
    .in_ports(in_ports),
    .rom_a(tc_rom_a),
    .rom_d(rom_d),
    .crt_flip(crt_flip),
    .h_adj(h_adj),
    .v_adj(v_adj),
    .video_r(tc_r),
    .video_g(tc_g),
    .video_b(tc_b),
    .video_hs(tc_hs),
    .video_vs(tc_vs),
    .video_hblank(tc_hb),
    .video_vblank(tc_vb),
    .audio(tc_audio),
    .hs_address(16'd0),
    .hs_data_in(8'd0),
    .hs_data_out(tc_hs_d),
    .hs_write(1'b0),
    .pr_i(tc_pr_i),
    .pr_o(pool_o[0:0])
);

// Gauntlet board (variant 1): gauntlet_board in rtl/boards/gauntlet/
logic        g_ce, g_hs, g_vs, g_hb, g_vb;
logic  [7:0] g_r, g_g, g_b;
logic signed [15:0] g_audio_l, g_audio_r;
assign g_rom_a = '0;                            // program from the ROM cache, alpha from the gfx window

gauntlet_board gauntlet
(
    .clk(clk),
    .reset(reset | ~is_g),
    .pause(pause),
    .game_cfg(game_cfg),
    .ce_pix(g_ce),
    .in_ports(in_ports),
    .m68k_0_i(g_m68k_0_i), .m68k_0_o(m68k_0_o), .m68k_0_cen_p(g_m68k_0_cen_p), .m68k_0_cen_n(g_m68k_0_cen_n),
    .rc_req(g_rc_req), .rc_bank(g_rc_bank), .rc_a(g_rc_a), .rc_d(rc_d), .rc_ack(rc_ack),
    .gw_a0(g_gw_a0),
    .tk_dsc_en(g_tk_dsc_en), .tk_dsc_base(g_tk_dsc_base),
    .ve_i(g_ve_i), .ve_o(ve_o), .ve_al_rb(ve_al_rb),
    .t65_0_i(g_t65_0_i), .t65_0_o(t65_0_o),
    .ym2151_0_i(g_ym2151_0_i), .ym2151_0_o(ym2151_0_o),
    .pokey_0_i(g_pokey_0_i), .pokey_0_o(pokey_0_o),
    .tms5220rsws_0_i(g_tms5220rsws_0_i), .tms5220rsws_0_o(tms5220rsws_0_o),
    .slapstic_0_i(g_slapstic_0_i), .slapstic_0_o(slapstic_0_o),
    .slapstic_1_i(g_slapstic_1_i), .slapstic_1_o(slapstic_1_o),
    .slapstic_2_i(g_slapstic_2_i), .slapstic_2_o(slapstic_2_o),
    .slapstic_3_i(g_slapstic_3_i), .slapstic_3_o(slapstic_3_o),
    .pr_i(g_pr_i), .pr_o(pool_o),
    .crt_flip(crt_flip), .h_adj(h_adj), .v_adj(v_adj),
    .video_r(g_r), .video_g(g_g), .video_b(g_b),
    .video_hs(g_hs), .video_vs(g_vs), .video_hblank(g_hb), .video_vblank(g_vb),
    .audio_l(g_audio_l), .audio_r(g_audio_r),
    .nv_loaded(nv_loaded)
);

// Escape board (variant 2): escape_board in rtl/boards/escape/
logic        e_ce, e_hs, e_vs, e_hb, e_vb;
logic  [7:0] e_r, e_g, e_b;
logic signed [15:0] e_audio_l, e_audio_r;
assign e_rom_a = '0;                            // program from the ROM cache, alpha from the gfx window

escape_board escape
(
    .clk(clk),
    .reset(reset | ~is_e),
    .pause(pause),
    .game_cfg(game_cfg),
    .ce_pix(e_ce),
    .in_ports(in_ports),
    .stick(stick),
    .m68k_0_i(e_m68k_0_i), .m68k_0_o(m68k_0_o), .m68k_0_cen_p(e_m68k_0_cen_p), .m68k_0_cen_n(e_m68k_0_cen_n),
    .m68k_1_i(e_m68k_1_i), .m68k_1_o(m68k_1_o), .m68k_1_cen_p(e_m68k_1_cen_p), .m68k_1_cen_n(e_m68k_1_cen_n),
    .rc_req(e_rc_req), .rc_bank(e_rc_bank), .rc_a(e_rc_a), .rc_d(rc_d), .rc_ack(rc_ack),
    .gw_a0(e_gw_a0),
    .tk_dsc_en(e_tk_dsc_en), .tk_dsc_base(e_tk_dsc_base),
    .ve_i(e_ve_i), .ve_o(ve_o), .ve_al_rb(ve_al_rb), .ve_st_d(ve_st_d),
    .t65_0_i(e_t65_0_i), .t65_0_o(t65_0_o),
    .ym2151_0_i(e_ym2151_0_i), .ym2151_0_o(ym2151_0_o),
    .tms5220rsws_0_i(e_tms5220rsws_0_i), .tms5220rsws_0_o(tms5220rsws_0_o),
    .adc_0_i(e_adc_0_i), .adc_0_o(adc_0_o),
    .oki_0_i(e_oki_0_i), .oki_0_o(oki_0_o),
    .pr_i(e_pr_i), .pr_o(pool_o),
    .crt_flip(crt_flip), .h_adj(h_adj), .v_adj(v_adj),
    .video_r(e_r), .video_g(e_g), .video_b(e_b),
    .video_hs(e_hs), .video_vs(e_vs), .video_hblank(e_hb), .video_vblank(e_vb),
    .audio_l(e_audio_l), .audio_r(e_audio_r),
    .nv_loaded(nv_loaded)
);

// Food Fight board (variant 3): foodf_board in rtl/boards/foodf/
logic        f_ce, f_hs, f_vs, f_hb, f_vb;
logic  [7:0] f_r, f_g, f_b;
logic signed [15:0] f_audio_l, f_audio_r;
assign f_rom_a = '0;                            // program from the ROM cache, graphics from the gfx window

foodf_board foodf
(
    .clk(clk),
    .reset(reset | ~is_f),
    .pause(pause),
    .game_cfg(game_cfg),
    .ce_pix(f_ce),
    .in_ports(in_ports),
    .stick(stick),
    .m68k_0_i(f_m68k_0_i), .m68k_0_o(m68k_0_o), .m68k_0_cen_p(f_m68k_0_cen_p), .m68k_0_cen_n(f_m68k_0_cen_n),
    .rc_req(f_rc_req), .rc_bank(f_rc_bank), .rc_a(f_rc_a), .rc_d(rc_d), .rc_ack(rc_ack),
    .gw_a0(f_gw_a0), .gw_q0(gw_q0), .gw_a1(f_gw_a1), .gw_q1(gw_q1),
    .pokey_0_i(f_pokey_0_i), .pokey_0_o(pokey_0_o),
    .pokey_1_i(f_pokey_1_i), .pokey_1_o(pokey_1_o),
    .pokey_2_i(f_pokey_2_i), .pokey_2_o(pokey_2_o),
    .adc_0_i(f_adc_0_i), .adc_0_o(adc_0_o),
    .pr_i(f_pr_i), .pr_o(pool_o),
    .crt_flip(crt_flip), .h_adj(h_adj), .v_adj(v_adj),
    .video_r(f_r), .video_g(f_g), .video_b(f_b),
    .video_hs(f_hs), .video_vs(f_vs), .video_hblank(f_hb), .video_vblank(f_vb),
    .audio_l(f_audio_l), .audio_r(f_audio_r),
    .nv_loaded(nv_loaded)
);

// Klax board (variant 4): klax_board in rtl/boards/klax/
logic        k_ce, k_hs, k_vs, k_hb, k_vb;
logic  [7:0] k_r, k_g, k_b;
logic signed [15:0] k_audio_l, k_audio_r;

klax_board klax
(
    .clk(clk),
    .reset(reset | ~is_k),
    .pause(pause),
    .game_cfg(game_cfg),
    .ce_pix(k_ce),
    .in_ports(in_ports),
    .m68k_0_i(k_m68k_0_i), .m68k_0_o(m68k_0_o), .m68k_0_cen_p(k_m68k_0_cen_p), .m68k_0_cen_n(k_m68k_0_cen_n),
    .rc_req(k_rc_req), .rc_bank(k_rc_bank), .rc_a(k_rc_a), .rc_d(rc_d), .rc_ack(rc_ack),
    .tk_dsc_en(k_tk_dsc_en), .tk_dsc_base(k_tk_dsc_base),
    .ve_i(k_ve_i), .ve_o(ve_o),
    .oki_0_i(k_oki_0_i), .oki_0_o(oki_0_o),
    .pr_i(k_pr_i), .pr_o(pool_o),
    .crt_flip(crt_flip), .h_adj(h_adj), .v_adj(v_adj),
    .video_r(k_r), .video_g(k_g), .video_b(k_b),
    .video_hs(k_hs), .video_vs(k_vs), .video_hblank(k_hb), .video_vblank(k_vb),
    .audio_l(k_audio_l), .audio_r(k_audio_r),
    .nv_loaded(nv_loaded)
);

// System 1 board (variant 5): sys1_board in rtl/boards/sys1/
logic        s_ce, s_hs, s_vs, s_hb, s_vb;
logic  [7:0] s_r, s_g, s_b;
logic signed [15:0] s_audio_l, s_audio_r;

sys1_board sys1
(
    .clk(clk),
    .reset(reset | ~is_s),
    .pause(pause),
    .game_cfg(game_cfg),
    .ce_pix(s_ce),
    .in_ports(in_ports),
    .analog(analog),
    .m68k_0_i(s_m68k_0_i), .m68k_0_o(m68k_0_o), .m68k_0_cen_p(s_m68k_0_cen_p), .m68k_0_cen_n(s_m68k_0_cen_n),
    .rc_req(s_rc_req), .rc_bank(s_rc_bank), .rc_a(s_rc_a), .rc_d(rc_d), .rc_ack(rc_ack),
    .gw_a0(s_gw_a0), .gw_a1(s_gw_a1), .gw_q1(gw_q1),
    .tk_dsc_en(s_tk_dsc_en), .tk_dsc_base(s_tk_dsc_base),
    .ve_i(s_ve_i), .ve_o(ve_o), .ve_al_rb(ve_al_rb),
    .t65_0_i(s_t65_0_i), .t65_0_o(t65_0_o),
    .ym2151_0_i(s_ym2151_0_i), .ym2151_0_o(ym2151_0_o),
    .pokey_0_i(s_pokey_0_i), .pokey_0_o(pokey_0_o),
    .tms5220rsws_0_i(s_tms5220rsws_0_i), .tms5220rsws_0_o(tms5220rsws_0_o),
    .via6522_0_i(s_via6522_0_i), .via6522_0_o(via6522_0_o),
    .adc_0_i(s_adc_0_i), .adc_0_o(adc_0_o),
    .slapstic_2_i(s_slapstic_2_i), .slapstic_2_o(slapstic_2_o),
    .slapstic_4_i(s_slapstic_4_i), .slapstic_4_o(slapstic_4_o),
    .slapstic_5_i(s_slapstic_5_i), .slapstic_5_o(slapstic_5_o),
    .slapstic_6_i(s_slapstic_6_i), .slapstic_6_o(slapstic_6_o),
    .slapstic_7_i(s_slapstic_7_i), .slapstic_7_o(slapstic_7_o),
    .slapstic_8_i(s_slapstic_8_i), .slapstic_8_o(slapstic_8_o),
    .pr_i(s_pr_i), .pr_o(pool_o),
    .crt_flip(crt_flip), .h_adj(h_adj), .v_adj(v_adj),
    .video_r(s_r), .video_g(s_g), .video_b(s_b),
    .video_hs(s_hs), .video_vs(s_vs), .video_hblank(s_hb), .video_vblank(s_vb),
    .audio_l(s_audio_l), .audio_r(s_audio_r),
    .nv_loaded(nv_loaded)
);

// Blasteroids board (variant 9): blstroid_board in rtl/boards/blstroid/
logic        a_ce, a_hs, a_vs, a_hb, a_vb;
logic  [7:0] a_r, a_g, a_b;
logic signed [15:0] a_audio_l, a_audio_r;

blstroid_board blstroid
(
    .clk(clk),
    .reset(reset | ~is_a),
    .pause(pause),
    .game_cfg(game_cfg),
    .ce_pix(a_ce),
    .in_ports(in_ports),
    .analog(analog),
    .m68k_0_i(a_m68k_0_i), .m68k_0_o(m68k_0_o), .m68k_0_cen_p(a_m68k_0_cen_p), .m68k_0_cen_n(a_m68k_0_cen_n),
    .rc_req(a_rc_req), .rc_bank(a_rc_bank), .rc_a(a_rc_a), .rc_d(rc_d), .rc_ack(rc_ack),
    .tk_dsc_en(a_tk_dsc_en), .tk_dsc_base(a_tk_dsc_base),
    .ve_i(a_ve_i), .ve_o(ve_o),
    .t65_0_i(a_t65_0_i), .t65_0_o(t65_0_o),
    .ym2151_0_i(a_ym2151_0_i), .ym2151_0_o(ym2151_0_o),
    .pr_i(a_pr_i), .pr_o(pool_o),
    .crt_flip(crt_flip), .h_adj(h_adj), .v_adj(v_adj),
    .video_r(a_r), .video_g(a_g), .video_b(a_b),
    .video_hs(a_hs), .video_vs(a_vs), .video_hblank(a_hb), .video_vblank(a_vb),
    .audio_l(a_audio_l), .audio_r(a_audio_r),
    .nv_loaded(nv_loaded)
);

// Skull & Crossbones board (variant 10): skullxbo_board in rtl/boards/skullxbo/
logic        c_ce, c_hs, c_vs, c_hb, c_vb;
logic  [7:0] c_r, c_g, c_b;
logic signed [15:0] c_audio_l, c_audio_r;

skullxbo_board skullxbo
(
    .clk(clk),
    .reset(reset | ~is_c),
    .pause(pause),
    .game_cfg(game_cfg),
    .ce_pix(c_ce),
    .in_ports(in_ports),
    .m68k_0_i(c_m68k_0_i), .m68k_0_o(m68k_0_o), .m68k_0_cen_p(c_m68k_0_cen_p), .m68k_0_cen_n(c_m68k_0_cen_n),
    .rc_req(c_rc_req), .rc_bank(c_rc_bank), .rc_a(c_rc_a), .rc_d(rc_d), .rc_ack(rc_ack),
    .gw_a0(c_gw_a0),
    .tk_dsc_en(c_tk_dsc_en), .tk_dsc_base(c_tk_dsc_base),
    .ve_i(c_ve_i), .ve_o(ve_o), .ve_al_rb(ve_al_rb),
    .t65_0_i(c_t65_0_i), .t65_0_o(t65_0_o),
    .ym2151_0_i(c_ym2151_0_i), .ym2151_0_o(ym2151_0_o),
    .oki_0_i(c_oki_0_i), .oki_0_o(oki_0_o),
    .pr_i(c_pr_i), .pr_o(pool_o),
    .crt_flip(crt_flip), .h_adj(h_adj), .v_adj(v_adj),
    .video_r(c_r), .video_g(c_g), .video_b(c_b),
    .video_hs(c_hs), .video_vs(c_vs), .video_hblank(c_hb), .video_vblank(c_vb),
    .audio_l(c_audio_l), .audio_r(c_audio_r),
    .nv_loaded(nv_loaded)
);

// Xybots board (variant 6): xybots_board in rtl/boards/xybots/
logic        x_ce, x_hs, x_vs, x_hb, x_vb;
logic  [7:0] x_r, x_g, x_b;
logic signed [15:0] x_audio_l, x_audio_r;

xybots_board xybots
(
    .clk(clk),
    .reset(reset | ~is_x),
    .pause(pause),
    .game_cfg(game_cfg),
    .ce_pix(x_ce),
    .in_ports(in_ports),
    .m68k_0_i(x_m68k_0_i), .m68k_0_o(m68k_0_o), .m68k_0_cen_p(x_m68k_0_cen_p), .m68k_0_cen_n(x_m68k_0_cen_n),
    .rc_req(x_rc_req), .rc_bank(x_rc_bank), .rc_a(x_rc_a), .rc_d(rc_d), .rc_ack(rc_ack),
    .gw_a0(x_gw_a0),
    .tk_dsc_en(x_tk_dsc_en), .tk_dsc_base(x_tk_dsc_base),
    .ve_i(x_ve_i), .ve_o(ve_o), .ve_al_rb(ve_al_rb),
    .t65_0_i(x_t65_0_i), .t65_0_o(t65_0_o),
    .ym2151_0_i(x_ym2151_0_i), .ym2151_0_o(ym2151_0_o),
    .slapstic_2_i(x_slapstic_2_i), .slapstic_2_o(slapstic_2_o),
    .pr_i(x_pr_i), .pr_o(pool_o),
    .crt_flip(crt_flip), .h_adj(h_adj), .v_adj(v_adj),
    .video_r(x_r), .video_g(x_g), .video_b(x_b),
    .video_hs(x_hs), .video_vs(x_vs), .video_hblank(x_hb), .video_vblank(x_vb),
    .audio_l(x_audio_l), .audio_r(x_audio_r),
    .nv_loaded(nv_loaded)
);

// Bad Lands board (variant 8): badlands_board in rtl/boards/badlands/
logic        b_ce, b_hs, b_vs, b_hb, b_vb;
logic  [7:0] b_r, b_g, b_b;
logic signed [15:0] b_audio_l, b_audio_r;

badlands_board badlands
(
    .clk(clk),
    .reset(reset | ~is_b),
    .pause(pause),
    .game_cfg(game_cfg),
    .ce_pix(b_ce),
    .in_ports(in_ports),
    .analog(analog),
    .m68k_0_i(b_m68k_0_i), .m68k_0_o(m68k_0_o), .m68k_0_cen_p(b_m68k_0_cen_p), .m68k_0_cen_n(b_m68k_0_cen_n),
    .rc_req(b_rc_req), .rc_bank(b_rc_bank), .rc_a(b_rc_a), .rc_d(rc_d), .rc_ack(rc_ack),
    .tk_dsc_en(b_tk_dsc_en), .tk_dsc_base(b_tk_dsc_base),
    .ve_i(b_ve_i), .ve_o(ve_o),
    .t65_0_i(b_t65_0_i), .t65_0_o(t65_0_o),
    .ym2151_0_i(b_ym2151_0_i), .ym2151_0_o(ym2151_0_o),
    .pr_i(b_pr_i), .pr_o(pool_o),
    .crt_flip(crt_flip), .h_adj(h_adj), .v_adj(v_adj),
    .video_r(b_r), .video_g(b_g), .video_b(b_b),
    .video_hs(b_hs), .video_vs(b_vs), .video_hblank(b_hb), .video_vblank(b_vb),
    .audio_l(b_audio_l), .audio_r(b_audio_r),
    .nv_loaded(nv_loaded)
);

// Vindicators board (variant 7): vindictr_board in rtl/boards/vindictr/
logic        v_ce, v_hs, v_vs, v_hb, v_vb;
logic  [7:0] v_r, v_g, v_b;
logic signed [15:0] v_audio_l, v_audio_r;

vindictr_board vindictr
(
    .clk(clk),
    .reset(reset | ~is_v),
    .pause(pause),
    .game_cfg(game_cfg),
    .ce_pix(v_ce),
    .in_ports(in_ports),
    .m68k_0_i(v_m68k_0_i), .m68k_0_o(m68k_0_o), .m68k_0_cen_p(v_m68k_0_cen_p), .m68k_0_cen_n(v_m68k_0_cen_n),
    .rc_req(v_rc_req), .rc_bank(v_rc_bank), .rc_a(v_rc_a), .rc_d(rc_d), .rc_ack(rc_ack),
    .gw_a0(v_gw_a0),
    .tk_dsc_en(v_tk_dsc_en), .tk_dsc_base(v_tk_dsc_base),
    .ve_i(v_ve_i), .ve_o(ve_o), .ve_al_rb(ve_al_rb), .ve_st_d(ve_st_d),
    .t65_0_i(v_t65_0_i), .t65_0_o(t65_0_o),
    .ym2151_0_i(v_ym2151_0_i), .ym2151_0_o(ym2151_0_o),
    .pokey_0_i(v_pokey_0_i), .pokey_0_o(pokey_0_o),
    .pr_i(v_pr_i), .pr_o(pool_o),
    .crt_flip(crt_flip), .h_adj(h_adj), .v_adj(v_adj),
    .video_r(v_r), .video_g(v_g), .video_b(v_b),
    .video_hs(v_hs), .video_vs(v_vs), .video_hblank(v_hb), .video_vblank(v_vb),
    .audio_l(v_audio_l), .audio_r(v_audio_r),
    .nv_loaded(nv_loaded)
);

/* verilator lint_off UNUSED */
wire unused_pool = ^{stick, analog, t65_0_o, ym2151_0_o, pokey_0_o, pokey_1_o, pokey_2_o, tms5220rsws_0_o,
                     slapstic_0_o, slapstic_1_o, slapstic_2_o, slapstic_3_o, slapstic_4_o, slapstic_5_o, slapstic_6_o,
                     slapstic_7_o, slapstic_8_o, via6522_0_o, pool_o, core_byte, game_flags2, game_cfg, tc_hs_d};
/* verilator lint_on UNUSED */

assign ce_pix       = is_tc ? tc_ce    : is_g ? g_ce      : is_e ? e_ce      : is_f ? f_ce      : is_k ? k_ce : is_s ? s_ce      : is_a ? a_ce : is_c ? c_ce : is_x ? x_ce
                    : is_b ? b_ce : is_v ? v_ce : 1'b0;
assign video_r      = is_tc ? tc_r     : is_g ? g_r       : is_e ? e_r       : is_f ? f_r       : is_k ? k_r : is_s ? s_r       : is_a ? a_r : is_c ? c_r : is_x ? x_r
                    : is_b ? b_r : is_v ? v_r : 8'd0;
assign video_g      = is_tc ? tc_g     : is_g ? g_g       : is_e ? e_g       : is_f ? f_g       : is_k ? k_g : is_s ? s_g       : is_a ? a_g : is_c ? c_g : is_x ? x_g
                    : is_b ? b_g : is_v ? v_g : 8'd0;
assign video_b      = is_tc ? tc_b     : is_g ? g_b       : is_e ? e_b       : is_f ? f_b       : is_k ? k_b : is_s ? s_b       : is_a ? a_b : is_c ? c_b : is_x ? x_b
                    : is_b ? b_b : is_v ? v_b : 8'd0;
assign video_hs     = is_tc ? tc_hs    : is_g ? g_hs      : is_e ? e_hs      : is_f ? f_hs      : is_k ? k_hs : is_s ? s_hs      : is_a ? a_hs : is_c ? c_hs : is_x ? x_hs
                    : is_b ? b_hs : is_v ? v_hs : 1'b0;
assign video_vs     = is_tc ? tc_vs    : is_g ? g_vs      : is_e ? e_vs      : is_f ? f_vs      : is_k ? k_vs : is_s ? s_vs      : is_a ? a_vs : is_c ? c_vs : is_x ? x_vs
                    : is_b ? b_vs : is_v ? v_vs : 1'b0;
assign video_hblank = is_tc ? tc_hb    : is_g ? g_hb      : is_e ? e_hb      : is_f ? f_hb      : is_k ? k_hb : is_s ? s_hb      : is_a ? a_hb : is_c ? c_hb : is_x ? x_hb
                    : is_b ? b_hb : is_v ? v_hb : 1'b1;
assign video_vblank = is_tc ? tc_vb    : is_g ? g_vb      : is_e ? e_vb      : is_f ? f_vb      : is_k ? k_vb : is_s ? s_vb      : is_a ? a_vb : is_c ? c_vb : is_x ? x_vb
                    : is_b ? b_vb : is_v ? v_vb : 1'b1;
assign audio_l      = is_tc ? tc_audio : is_g ? g_audio_l : is_e ? e_audio_l : is_f ? f_audio_l : is_k ? k_audio_l : is_s ? s_audio_l
                    : is_a ? a_audio_l : is_c ? c_audio_l : is_x ? x_audio_l : is_b ? b_audio_l : is_v ? v_audio_l : 16'sd0;
assign audio_r      = is_tc ? tc_audio : is_g ? g_audio_r : is_e ? e_audio_r : is_f ? f_audio_r : is_k ? k_audio_r : is_s ? s_audio_r
                    : is_a ? a_audio_r : is_c ? c_audio_r : is_x ? x_audio_r : is_b ? b_audio_r : is_v ? v_audio_r : 16'sd0;

endmodule
