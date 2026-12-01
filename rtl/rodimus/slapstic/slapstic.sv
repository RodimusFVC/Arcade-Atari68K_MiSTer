// slapstic.sv — Atari Slapstic (137412-101, -103 .. -118) bank-switch / protection chip
// Copyright (C) 2026 Rodimus
// Ported from MAME src/mame/atari/slapstic.cpp (Aaron Giles, BSD-3-Clause); chip tables copied from it
// mechanically (verify/gen_table.py).
//
// One module for every known slapstic: CHIP = 101, 103 .. 118 (102 was never found; any other value fails
// elaboration). Three logic classes, as in MAME:
//   101-102  SLAPSTIC    direct, alt (1st alt access in range, 2nd OUT of range), bitwise
//   103-110  SLAPSTIC    direct, alt (1st alt access anywhere), bitwise
//   111-118  SLAPSTIC-2  direct, alt (1st + 3rd alt access anywhere), additive
//
// Chip-level interface (the 20-pin part):
//   a[13:0]  slapstic A0..A13. 16-bit CPU (68000 / T-11): a = cpu_addr[14:1]. 8-bit CPU (101: Tetris, ESB):
//            a = cpu_addr[13:0]; the 101 has 13 address pins, a[13] is ignored.
//   cs       the access is inside the slapstic's ROM window (pin /CS low). Accesses outside it must still be
//            strobed (cs = 0): the alt sequences need them and any access can break a sequence.
//   access   one-clk strobe per CPU bus access, reads AND writes, anywhere in the address space (pin CLK; MAME
//            taps every access of the CPU space). a / cs are sampled on that clk.
//   bank     BS1:BS0, registered: changes the clk after the strobe. Strobe at the END of the access (or latch
//            bank for the access) so the access that switches still reads the old bank, as in MAME.
// Reset = MAME device_reset: state idle, bank = 3 (101-110) / 0 (111-118). loaded_bank is not reset (MAME
// keeps it too; it is always written before it can reach bank).
// Not modelled (not in MAME): the DRAM bank cell decaying to the default after ~5 s without CLK.
// MAME enum order is kept for st (S_IDLE = 0 .. S_ADD_SET = 9) so the bench compares it directly.

module slapstic #(
    parameter integer CHIP = 104
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        access,
    input  wire        cs,
    input  wire [13:0] a,
    output wire [1:0]  bank
);

    // ---- chip table: one row per chip, MAME slapstic_data field order, 16 bits per field ----
    //  0 bankstart | 1..4 bank[0..3] | 5,6 alt1 m/v | 7,8 alt2 | 9,10 alt3 | 11,12 alt4 | 13 altshift
    // 14,15 bit1 | 16,17 bit2 | 18,19 bit3c0 | 20,21 bit3s0 | 22,23 bit3c1 | 24,25 bit3s1 | 26,27 bit4
    // 28,29 add1 | 30,31 add2 | 32,33 addplus1 | 34,35 addplus2 | 36,37 add3      (16'hffff = MAME UNKNOWN)
    function [38*16-1:0] slap_row;
        input integer chip;
        begin
            case (chip)
            101: slap_row = {16'h0003, 16'h0080, 16'h0090, 16'h00a0, 16'h00b0, 16'h1f00, 16'h1e00, 16'h1fff, 16'h1fff, 16'h1ffc, 16'h1b5c, 16'h1fcf, 16'h0080, 16'h0000, 16'h1ff0, 16'h1540, 16'h1fcf, 16'h0080, 16'h1ff3, 16'h1540, 16'h1ff3, 16'h1541, 16'h1ff3, 16'h1542, 16'h1ff3, 16'h1543, 16'h1ff8, 16'h1550, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff};
            103: slap_row = {16'h0003, 16'h0040, 16'h0050, 16'h0060, 16'h0070, 16'h007f, 16'h002d, 16'h3fff, 16'h3d14, 16'h3ffc, 16'h3d24, 16'h3fcf, 16'h0040, 16'h0000, 16'h3ff0, 16'h34c0, 16'h3fcf, 16'h0040, 16'h3ff3, 16'h34c0, 16'h3ff3, 16'h34c1, 16'h3ff3, 16'h34c2, 16'h3ff3, 16'h34c3, 16'h3ff8, 16'h34d0, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff};
            104: slap_row = {16'h0003, 16'h0020, 16'h0028, 16'h0030, 16'h0038, 16'h007f, 16'h0069, 16'h3fff, 16'h3735, 16'h3ffc, 16'h3764, 16'h3fe7, 16'h0020, 16'h0000, 16'h3ff0, 16'h3d90, 16'h3fe7, 16'h0020, 16'h3ff3, 16'h3d90, 16'h3ff3, 16'h3d91, 16'h3ff3, 16'h3d92, 16'h3ff3, 16'h3d93, 16'h3ff8, 16'h3da0, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff};
            105: slap_row = {16'h0003, 16'h0010, 16'h0014, 16'h0018, 16'h001c, 16'h007f, 16'h003d, 16'h3fff, 16'h0092, 16'h3ffc, 16'h00a4, 16'h3ff3, 16'h0010, 16'h0000, 16'h3ff0, 16'h35b0, 16'h3ff3, 16'h0010, 16'h3ff3, 16'h35b0, 16'h3ff3, 16'h35b1, 16'h3ff3, 16'h35b2, 16'h3ff3, 16'h35b3, 16'h3ff8, 16'h35c0, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff};
            106: slap_row = {16'h0003, 16'h0008, 16'h000a, 16'h000c, 16'h000e, 16'h007f, 16'h002b, 16'h3fff, 16'h0052, 16'h3ffc, 16'h0064, 16'h3ff9, 16'h0008, 16'h0000, 16'h3ff0, 16'h3da0, 16'h3ff9, 16'h0008, 16'h3ff3, 16'h3da0, 16'h3ff3, 16'h3da1, 16'h3ff3, 16'h3da2, 16'h3ff3, 16'h3da3, 16'h3ff8, 16'h3db0, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff};
            107: slap_row = {16'h0003, 16'h0018, 16'h001a, 16'h001c, 16'h001e, 16'h007f, 16'h006b, 16'h3fff, 16'h3d52, 16'h3ffc, 16'h3d64, 16'h3ff9, 16'h0018, 16'h0000, 16'h3ff0, 16'h00a0, 16'h3ff9, 16'h0018, 16'h3ff3, 16'h00a0, 16'h3ff3, 16'h00a1, 16'h3ff3, 16'h00a2, 16'h3ff3, 16'h00a3, 16'h3ff8, 16'h00b0, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff};
            108: slap_row = {16'h0003, 16'h0028, 16'h002a, 16'h002c, 16'h002e, 16'h007f, 16'h001f, 16'h3fff, 16'h3772, 16'h3ffc, 16'h3764, 16'h3ff9, 16'h0028, 16'h0000, 16'h3ff0, 16'h0060, 16'h3ff9, 16'h0028, 16'h3ff3, 16'h0060, 16'h3ff3, 16'h0061, 16'h3ff3, 16'h0062, 16'h3ff3, 16'h0063, 16'h3ff8, 16'h0070, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff};
            109: slap_row = {16'h0003, 16'h0008, 16'h000a, 16'h000c, 16'h000e, 16'h007f, 16'h002b, 16'h3fff, 16'h0052, 16'h3ffc, 16'h0064, 16'h3ff9, 16'h0008, 16'h0000, 16'h3ff0, 16'h3da0, 16'h3ff9, 16'h0008, 16'h3ff3, 16'h3da0, 16'h3ff3, 16'h3da1, 16'h3ff3, 16'h3da2, 16'h3ff3, 16'h3da3, 16'h3ff8, 16'h3db0, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff};
            110: slap_row = {16'h0003, 16'h0040, 16'h0050, 16'h0060, 16'h0070, 16'h007f, 16'h002d, 16'h3fff, 16'h3d14, 16'h3ffc, 16'h3d24, 16'h3fcf, 16'h0040, 16'h0000, 16'h3ff0, 16'h34c0, 16'h3fcf, 16'h0040, 16'h3ff3, 16'h34c0, 16'h3ff3, 16'h34c1, 16'h3ff3, 16'h34c2, 16'h3ff3, 16'h34c3, 16'h3ff8, 16'h34d0, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff};
            111: slap_row = {16'h0000, 16'h0042, 16'h0052, 16'h0062, 16'h0072, 16'h007f, 16'h000a, 16'h3fff, 16'h28a4, 16'h0784, 16'h0080, 16'h3fcf, 16'h0042, 16'h0000, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'h3fff, 16'h00a1, 16'h3fff, 16'h00a2, 16'h3c4f, 16'h284d, 16'h3a5f, 16'h285d, 16'h3ff8, 16'h2800};
            112: slap_row = {16'h0000, 16'h002c, 16'h003c, 16'h006c, 16'h007c, 16'h007f, 16'h0014, 16'h3fff, 16'h29a0, 16'h0073, 16'h0010, 16'h3faf, 16'h002c, 16'h0002, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'h3fff, 16'h2dce, 16'h3fff, 16'h2dcf, 16'h3def, 16'h15e2, 16'h3fbf, 16'h15a2, 16'h3ffc, 16'h1450};
            113: slap_row = {16'h0000, 16'h0008, 16'h0018, 16'h0028, 16'h0038, 16'h007f, 16'h0059, 16'h3fff, 16'h11a5, 16'h0860, 16'h0800, 16'h3fcf, 16'h0008, 16'h0003, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'h3fff, 16'h049b, 16'h3fff, 16'h049c, 16'h3fcf, 16'h3ec7, 16'h3edf, 16'h3ed7, 16'h3fff, 16'h3fb2};
            114: slap_row = {16'h0000, 16'h0040, 16'h0048, 16'h0050, 16'h0058, 16'h007f, 16'h0016, 16'h3fff, 16'h24de, 16'h3871, 16'h0000, 16'h3fe7, 16'h0040, 16'h0001, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'h3fff, 16'h0ab7, 16'h3fff, 16'h0ab8, 16'h3f63, 16'h0d40, 16'h3fd9, 16'h0dc8, 16'h3fff, 16'h0ab0};
            115: slap_row = {16'h0000, 16'h0020, 16'h0022, 16'h0024, 16'h0026, 16'h007f, 16'h0054, 16'h3fff, 16'h3e01, 16'h3879, 16'h0029, 16'h3ff9, 16'h0020, 16'h0001, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'h3fff, 16'h2591, 16'h3fff, 16'h2592, 16'h3fe6, 16'h3402, 16'h3fb4, 16'h3410, 16'h3fff, 16'h34a2};
            116: slap_row = {16'h0000, 16'h0044, 16'h004c, 16'h0054, 16'h005c, 16'h007f, 16'h0069, 16'h3fff, 16'h2bab, 16'h387c, 16'h0808, 16'h3fe7, 16'h0044, 16'h0000, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'h3fff, 16'h3f7c, 16'h3fff, 16'h3f7d, 16'h3db2, 16'h3c12, 16'h3fe3, 16'h3e43, 16'h3fff, 16'h2ba8};
            117: slap_row = {16'h0000, 16'h0008, 16'h001a, 16'h002c, 16'h003e, 16'h007f, 16'h007d, 16'h3fff, 16'h3580, 16'h0079, 16'h0020, 16'h3fc9, 16'h0008, 16'h0001, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'h3fff, 16'h0676, 16'h3fff, 16'h0677, 16'h3e62, 16'h1a42, 16'h3e35, 16'h1a11, 16'h3fff, 16'h1a42};
            118: slap_row = {16'h0000, 16'h0014, 16'h0034, 16'h0054, 16'h0074, 16'h007f, 16'h0002, 16'h3fff, 16'h1950, 16'h0067, 16'h0020, 16'h3f9f, 16'h0014, 16'h0003, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'hffff, 16'h3fff, 16'h1958, 16'h3fff, 16'h1959, 16'h3f73, 16'h3052, 16'h3f67, 16'h3042, 16'h3ff8, 16'h30e0};
            default: slap_row = {38{16'h0000}};
            endcase
        end
    endfunction

    localparam [38*16-1:0] ROW = slap_row(CHIP);
    // field i sits at ROW[(37-i)*16 +: 16]
`define SLAP_F(i) ROW[(37-(i))*16 +: 14]

    localparam integer CLS = (CHIP <= 102) ? 0 : (CHIP <= 110) ? 1 : 2;   // 101-102 / 103-110 / 111-118
    localparam [13:0] AMASK    = (CHIP == 101) ? 14'h1fff : 14'h3fff;    // address pins (13 on the 101)
    localparam [1:0]  BANKSTART = ROW[37*16 +: 2];
    localparam [13:0] BK0 = `SLAP_F(1),  BK1 = `SLAP_F(2),  BK2 = `SLAP_F(3),  BK3 = `SLAP_F(4);
    localparam [13:0] ALT1_M = `SLAP_F(5),  ALT1_V = `SLAP_F(6),  ALT2_M = `SLAP_F(7),  ALT2_V = `SLAP_F(8);
    localparam [13:0] ALT3_M = `SLAP_F(9),  ALT3_V = `SLAP_F(10), ALT4_M = `SLAP_F(11), ALT4_V = `SLAP_F(12);
    localparam [1:0]  ALTSHIFT = ROW[(37-13)*16 +: 2];
    localparam [13:0] BIT1_M = `SLAP_F(14), BIT1_V = `SLAP_F(15), BIT2_M = `SLAP_F(16), BIT2_V = `SLAP_F(17);
    localparam [13:0] B3C0_M = `SLAP_F(18), B3C0_V = `SLAP_F(19), B3S0_M = `SLAP_F(20), B3S0_V = `SLAP_F(21);
    localparam [13:0] B3C1_M = `SLAP_F(22), B3C1_V = `SLAP_F(23), B3S1_M = `SLAP_F(24), B3S1_V = `SLAP_F(25);
    localparam [13:0] BIT4_M = `SLAP_F(26), BIT4_V = `SLAP_F(27);
    localparam [13:0] ADD1_M = `SLAP_F(28), ADD1_V = `SLAP_F(29), ADD2_M = `SLAP_F(30), ADD2_V = `SLAP_F(31);
    localparam [13:0] ADP1_M = `SLAP_F(32), ADP1_V = `SLAP_F(33), ADP2_M = `SLAP_F(34), ADP2_V = `SLAP_F(35);
    localparam [13:0] ADD3_M = `SLAP_F(36), ADD3_V = `SLAP_F(37);
`undef SLAP_F

    // unknown chip number: elaboration fails on this missing module
    generate
        if (!(CHIP == 101 || (CHIP >= 103 && CHIP <= 118))) begin : g_bad_chip
            slapstic_CHIP_parameter_must_be_101_or_103_to_118 u_bad ();
        end
    endgenerate

    localparam [3:0] S_IDLE = 4'd0, S_ACTIVE = 4'd1, S_ALT_VALID = 4'd2, S_ALT_SELECT = 4'd3, S_ALT_COMMIT = 4'd4,
                     S_BIT_LOAD = 4'd5, S_BIT_SET_ODD = 4'd6, S_BIT_SET_EVEN = 4'd7, S_ADD_LOAD = 4'd8,
                     S_ADD_SET = 4'd9;

    reg [3:0] st;
    reg [1:0] cur_bank;
    reg [1:0] loaded = 2'd0;
    assign bank = cur_bank;

    // MAME checker: test_any = (A & m) == v ; test_in = cs && test_any ; test_reset / test_bank = cs && A == b
    wire [13:0] am = a & AMASK;
    wire h_reset = cs && (am == 14'd0);
    wire h_bk0 = cs && (am == BK0);
    wire h_bk1 = cs && (am == BK1);
    wire h_bk2 = cs && (am == BK2);
    wire h_bk3 = cs && (am == BK3);
    wire m_alt1 = ((a & ALT1_M) == ALT1_V);
    wire m_alt2 = ((a & ALT2_M) == ALT2_V);
    wire m_alt3 = ((a & ALT3_M) == ALT3_V);
    wire h_alt4 = cs && ((a & ALT4_M) == ALT4_V);
    wire h_bit1 = cs && ((a & BIT1_M) == BIT1_V);
    wire h_bit2 = cs && ((a & BIT2_M) == BIT2_V);
    wire h_b3c0 = cs && ((a & B3C0_M) == B3C0_V);
    wire h_b3s0 = cs && ((a & B3S0_M) == B3S0_V);
    wire h_b3c1 = cs && ((a & B3C1_M) == B3C1_V);
    wire h_b3s1 = cs && ((a & B3S1_M) == B3S1_V);
    wire h_bit4 = cs && ((a & BIT4_M) == BIT4_V);
    wire h_add1 = cs && ((a & ADD1_M) == ADD1_V);
    wire h_add2 = cs && ((a & ADD2_M) == ADD2_V);
    wire h_adp1 = cs && ((a & ADP1_M) == ADP1_V);
    wire h_adp2 = cs && ((a & ADP2_M) == ADP2_V);
    wire h_add3 = cs && ((a & ADD3_M) == ADD3_V);

    wire h_alt1  = (CLS == 0) ? (cs && m_alt1) : m_alt1;          // active: 101-102 in range, else anywhere
    wire h_alt3  = (CLS == 2) ? m_alt3 : (cs && m_alt3);          // alt select: 111-118 anywhere, else in range
    // bit_set: odd state  clear0 = bit3c0  set0 = bit3s0  clear1 = bit3c1  set1 = bit3s1
    //          even state clear0 = bit3s1  set0 = bit3c1  clear1 = bit3s0  set1 = bit3c0
    wire odd     = (st == S_BIT_SET_ODD);
    wire b_clr0  = odd ? h_b3c0 : h_b3s1;
    wire b_set0  = odd ? h_b3s0 : h_b3c1;
    wire b_clr1  = odd ? h_b3c1 : h_b3s0;
    wire b_set1  = odd ? h_b3s1 : h_b3c0;
    wire [3:0] b_flip = odd ? S_BIT_SET_EVEN : S_BIT_SET_ODD;
    wire [1:0]  a_sel = (ALTSHIFT == 2'd0) ? a[1:0] : (ALTSHIFT == 2'd1) ? a[2:1] : (ALTSHIFT == 2'd2) ? a[3:2] : a[4:3];

    always @(posedge clk) begin
        if (rst) begin
            st       <= S_IDLE;
            cur_bank <= BANKSTART;
        end else if (access) begin
            case (st)
                S_IDLE:
                    if (h_reset) st <= S_ACTIVE;
                S_ACTIVE:
                    if      (h_bk0) begin cur_bank <= 2'd0; st <= S_IDLE; end
                    else if (h_bk1) begin cur_bank <= 2'd1; st <= S_IDLE; end
                    else if (h_bk2) begin cur_bank <= 2'd2; st <= S_IDLE; end
                    else if (h_bk3) begin cur_bank <= 2'd3; st <= S_IDLE; end
                    else if (h_alt1) st <= S_ALT_VALID;
                    else if (CLS != 2 && h_bit1) st <= S_BIT_LOAD;
                    else if (CLS == 2 && h_add1) st <= S_ADD_LOAD;
                S_ALT_VALID:
                    if      (h_reset) st <= S_ACTIVE;
                    else if (CLS == 0 ? (!cs && m_alt2) : (cs && m_alt2)) st <= S_ALT_SELECT;
                    else if (CLS == 2 && h_add1) st <= S_ADD_LOAD;
                    else st <= S_ACTIVE;                                 // sequence break
                S_ALT_SELECT:
                    if      (h_reset) st <= S_ACTIVE;
                    else if (h_alt3) begin loaded <= a_sel; st <= S_ALT_COMMIT; end
                    else st <= S_ACTIVE;                                 // sequence break
                S_ALT_COMMIT:
                    if      (h_reset) st <= S_ACTIVE;
                    else if (h_alt4) begin cur_bank <= loaded; st <= S_IDLE; end
                S_BIT_LOAD:
                    if      (h_reset) st <= S_ACTIVE;
                    else if (h_bit2) begin loaded <= cur_bank; st <= S_BIT_SET_ODD; end
                S_BIT_SET_ODD, S_BIT_SET_EVEN:
                    if      (h_reset) st <= S_ACTIVE;
                    else if (b_clr0) begin loaded <= {loaded[1], 1'b0}; st <= b_flip; end
                    else if (b_set0) begin loaded <= {loaded[1], 1'b1}; st <= b_flip; end
                    else if (b_clr1) begin loaded <= {1'b0, loaded[0]}; st <= b_flip; end
                    else if (b_set1) begin loaded <= {1'b1, loaded[0]}; st <= b_flip; end
                    else if (h_bit4) begin cur_bank <= loaded; st <= S_IDLE; end
                S_ADD_LOAD:
                    if      (h_reset) st <= S_ACTIVE;
                    else if (h_add2) begin loaded <= cur_bank; st <= S_ADD_SET; end
                    else st <= S_ACTIVE;                                 // sequence break
                S_ADD_SET:
                    if      (h_reset) st <= S_ACTIVE;
                    else if (h_adp1) loaded <= loaded + 2'd1;
                    else if (h_adp2) loaded <= loaded + 2'd2;
                    else if (h_add3) st <= S_ALT_COMMIT;
                default:
                    st <= S_IDLE;
            endcase
        end
    end

endmodule
