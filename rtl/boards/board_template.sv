//============================================================================
//  board_template.sv - Atari68K board template (NOT in files.qip, never compiled).
//  Copyright (C) 2026 Rodimus
//
//  Boards never instantiate a CPU, sound chip, ROM store or board RAM. Drive the pool ports. Copy this file to start a board.
//  Pools: rtl/atari68k_dispatcher.sv (chip_pool_pkg slots, Shared ROM blocks, Shared RAM pool rpool).
//  Every board goes in rtl/boards/<board>/ (gauntlet, escape, foodf, klax); replace the board's tie-off in the dispatcher.
//  Keep only the pool ports the board uses (dispatcher slot table); unused outputs stay at the idle value.
//  CRT Flip is mandatory: crt_flip mirrors the picture 180 degrees inside the board (HDMI follows).
//  game_cfg = game-ID bytes 64-95: byte 0 submodel, bytes 1-22 ROM role bases in 4 KB pages (tools/gen_mra.py ROLES).
//  m68k_0 = m68ksv 68010 (RES 1) on chip_pool_pkg::m68k_i_t / m68k_o_t + cen_p / cen_n (two-phase, clk >= 2x CPU clock).
//  ROM: the packed index-0 store is in DDR3. Program bytes through the dispatcher's ROM cache: rc_req (level) +
//  rc_bank (0 maincpu_hi, 1 maincpu_lo, 2 sound CPU, 3 extra_hi, 4 extra_lo) + rc_a (byte address in the packed store) until the rc_ack pulse, then drop
//  rc_req for a clock; 16-bit code = one hi + one lo read. Graphics: the gfx window (index-0 0x10000-0x17FFF in
//  BRAM, gw_a0 / gw_a1 -> gw_q0 / gw_q1 one clock later). rom_a / rom_d = the test card's 4 KB store only.
//  Tile cache (graphics in DDR3): tk_req (level) + tk_a (plane-0 byte address of an 8 x 8 tile) + tk_stride (plane
//  stride) until tk_ack; tk_q = 4 planes x 8 rows (plane p row y = tk_q[64p + 8y +: 8]); tk_dsc_* = Vindicators II scramble.
//  stick = {P2 Y, P2 X, P1 Y, P1 X}, signed, left / up negative (analog sticks, a held direction = full scale).
//============================================================================

module board_template
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    input  logic [255:0] game_cfg,
    output logic        ce_pix,

    input  logic [47:0] in_ports,
    input  logic [31:0] stick,

    output chip_pool_pkg::m68k_i_t         m68k_0_i,
    input  chip_pool_pkg::m68k_o_t         m68k_0_o,
    output logic        m68k_0_cen_p,
    output logic        m68k_0_cen_n,

    output logic        rc_req,
    output logic  [2:0] rc_bank,
    output logic [21:0] rc_a,
    input  logic  [7:0] rc_d,
    input  logic        rc_ack,

    output logic [14:0] gw_a0,
    input  logic  [7:0] gw_q0,
    output logic [14:0] gw_a1,
    input  logic  [7:0] gw_q1,

    output logic         tk_req,
    output logic  [21:0] tk_a,
    output logic  [19:0] tk_stride,
    output logic         tk_dsc_en,
    output logic  [21:0] tk_dsc_base,
    input  logic [255:0] tk_q,
    input  logic         tk_ack,

    output chip_pool_pkg::t65_i_t          t65_0_i,
    input  chip_pool_pkg::t65_o_t          t65_0_o,
    output chip_pool_pkg::ym2151_i_t         ym2151_0_i,
    input  chip_pool_pkg::ym2151_o_t         ym2151_0_o,
    output chip_pool_pkg::pokey_i_t        pokey_0_i,
    input  chip_pool_pkg::pokey_o_t        pokey_0_o,
    output chip_pool_pkg::pokey_i_t        pokey_1_i,
    input  chip_pool_pkg::pokey_o_t        pokey_1_o,
    output chip_pool_pkg::pokey_i_t        pokey_2_i,
    input  chip_pool_pkg::pokey_o_t        pokey_2_o,
    output chip_pool_pkg::adc0808_i_t      adc_0_i,
    input  chip_pool_pkg::adc0808_o_t      adc_0_o,
    output chip_pool_pkg::okim6295_i_t     oki_0_i,          // rom_data / rom_ok come from the dispatcher (ddr_rom byte port)
    input  chip_pool_pkg::okim6295_o_t     oki_0_o,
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

endmodule
