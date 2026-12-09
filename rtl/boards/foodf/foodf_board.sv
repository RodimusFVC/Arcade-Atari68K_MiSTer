//============================================================================
//  foodf_board.sv - Atari Food Fight board on the Atari68K pools
//  Copyright (C) 2026 Rodimus
//  Based on MAME atari/foodf.cpp (Aaron Giles, BSD-3-Clause)
//
//  Boards never instantiate a CPU, sound chip, ROM store or board RAM: this board drives the pool ports
//  (rtl/atari68k_dispatcher.sv, Pool contract in Claude/atari68k_core_2026-11-22.md).
//
//  Clock: clock set 1 = 36.288 MHz = 3 x 12.096 MHz. ph = clk / 6 phase: CPU 6.048 MHz (cen_p ph 0, cen_n ph 3),
//  pixel 6.048 MHz, POKEY 604.8 kHz (clk / 60). Raster 384 x 259, visible 256 x 224.
//  Pools used:
//    m68k_0          68000 (68010 build), autovectored interrupts (VPA on IACK)
//    pokey_0/1/2     POKEY 1 (a80000, DIP switches on the pots) / POKEY 2 (a40000) / POKEY 3 (ac0000)
//    adc_0           ADC0809: channels 0-3 = sticks (P2 Y, P1 Y, P2 X, P1 X), 4-7 unconnected (0xFF)
//    ROM cache       program words: maincpu_hi + maincpu_lo bytes from the DDR3 store (rc_*; bases from game_cfg)
//    gfx window      index-0 bytes 0x0000-0x7FFF in BRAM: chars 0x0000, nvram default 0x2000, obj 0x3000
//                    (gw_a0 / gw_q0 playfield + NVRAM init, gw_a1 / gw_q1 sprites; one clock to q)
//    RAM blocks      0 X2212 (low nibble), 1/2 RAM 014000, 3/4 playfield, 5/6 sprite RAM, 7/8 RAM 018000,
//                    9 palette, 13 line buffers (2 x 256 x 8: playfield + sprites rendered one line ahead)
//  X2212: SRAM only (RAM block 0, saved as the MRA's index-4 NVRAM by the dispatcher); without a saved image it is
//  loaded from the ROM set's default NVRAM region at reset. Recall / store ignored.
//============================================================================

module foodf_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    input  logic [255:0] game_cfg,
    output logic        ce_pix,

    input  logic [47:0] in_ports,          // port 0 SYSTEM, port 1 DSW (gen_mra PORTS_BY_MACHINE)
    input  logic [31:0] stick,             // {P2 Y, P2 X, P1 Y, P1 X}, signed, left / up negative

    output chip_pool_pkg::m68k_i_t         m68k_0_i,
    input  chip_pool_pkg::m68k_o_t         m68k_0_o,
    output logic        m68k_0_cen_p,
    output logic        m68k_0_cen_n,

    output logic        rc_req,            // ROM cache: level until rc_ack, then drop for a clock
    output logic  [2:0] rc_bank,           // 0 maincpu_hi, 1 maincpu_lo
    output logic [21:0] rc_a,              // index-0 byte address
    input  logic  [7:0] rc_d,
    input  logic        rc_ack,

    output logic [14:0] gw_a0,
    input  logic  [7:0] gw_q0,
    output logic [14:0] gw_a1,
    input  logic  [7:0] gw_q1,

    output chip_pool_pkg::pokey_i_t        pokey_0_i,
    input  chip_pool_pkg::pokey_o_t        pokey_0_o,
    output chip_pool_pkg::pokey_i_t        pokey_1_i,
    input  chip_pool_pkg::pokey_o_t        pokey_1_o,
    output chip_pool_pkg::pokey_i_t        pokey_2_i,
    input  chip_pool_pkg::pokey_o_t        pokey_2_o,
    output chip_pool_pkg::adc0808_i_t      adc_0_i,
    input  chip_pool_pkg::adc0808_o_t      adc_0_o,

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
logic [5:0] pk_div = 6'd0;
always_ff @(posedge clk) begin
    ph     <= ph == 3'd5 ? 3'd0 : ph + 3'd1;
    pk_div <= pk_div == 6'd59 ? 6'd0 : pk_div + 6'd1;
end

wire run   = ~pause;
wire pk_ce = run && pk_div == 6'd0;
assign m68k_0_cen_p = run && ph == 3'd0;
assign m68k_0_cen_n = run && ph == 3'd3;

/////////////////////////////  NVRAM default load  /////////////////////////////

// After reset: window 0x2000-0x20FF (the ROM set's default NVRAM region) -> RAM block 0, CPU held until done; skipped when a
// saved NVRAM was loaded (nv_loaded)
logic       nv_done = 1'b0;
logic [8:0] nv_i;
logic [1:0] nv_st;
logic       nv_we;
logic [7:0] nv_a;
always_ff @(posedge clk) begin
    nv_we <= 1'b0;
    if (reset) begin
        nv_done <= nv_loaded;
        nv_i    <= 9'd0;
        nv_st   <= 2'd0;
    end
    else if (!nv_done) begin
        case (nv_st)
            2'd0: nv_st <= 2'd1;                        // gw_a1 = 0x2000 + nv_i (combinational below)
            2'd1: nv_st <= 2'd2;
            2'd2: begin
                nv_we <= 1'b1;
                nv_a  <= nv_i[7:0];
                nv_i  <= nv_i + 9'd1;
                nv_st <= nv_i == 9'd255 ? 2'd3 : 2'd0;
            end
            default: nv_done <= 1'b1;                   // 3: after the last byte's write clock

        endcase
    end
end
logic [7:0] nv_d;
always_ff @(posedge clk) if (nv_st == 2'd2) nv_d <= gw_q1;

wire cpu_rst = reset | ~nv_done;

/////////////////////////////  Video timing  /////////////////////////////

logic [8:0] hc = 9'd0, vc = 9'd0;
logic       dbuf = 1'b0;                         // line buffer half on display; the renderer fills ~dbuf
wire        line_start = ph == 3'd5 && hc == 9'd383;
always_ff @(posedge clk) begin
    if (ph == 3'd5) begin
        hc <= hc == 9'd383 ? 9'd0 : hc + 9'd1;
        if (hc == 9'd383) begin
            vc   <= vc == 9'd258 ? 9'd0 : vc + 9'd1;
            dbuf <= ~dbuf;
        end
    end
end

wire [8:0] hs_at = 9'd296 + {{5{h_adj[3]}}, h_adj};
wire [8:0] vs_at = 9'd240 + {{5{v_adj[3]}}, v_adj};

/////////////////////////////  Interrupts  /////////////////////////////

// IRQ1 = scanline timer at 0 / 64 / 128 / 192, IRQ2 = VBLANK start, IRQ3 = both; cleared by digital_w
logic scan_int = 1'b0, vid_int = 1'b0;
logic dig_wr;
logic [7:0] dig_d;
logic pf_flip = 1'b0;
always_ff @(posedge clk) begin
    if (cpu_rst) begin
        scan_int <= 1'b0;
        vid_int  <= 1'b0;
        pf_flip  <= 1'b0;
    end
    else begin
        if (ph == 3'd0 && hc == 9'd0 && vc[5:0] == 6'd0 && vc < 9'd256) scan_int <= 1'b1;
        if (ph == 3'd0 && hc == 9'd0 && vc == 9'd224) vid_int <= 1'b1;
        if (dig_wr) begin
            pf_flip <= dig_d[0];
            if (!dig_d[2]) scan_int <= 1'b0;
            if (!dig_d[3]) vid_int  <= 1'b0;
        end
    end
end
wire [2:0] ipl = (scan_int && vid_int) ? 3'd3 : vid_int ? 3'd2 : scan_int ? 3'd1 : 3'd0;

/////////////////////////////  CPU bus  /////////////////////////////

wire [23:1] ca    = m68k_0_o.a[23:1];
wire        as_n  = m68k_0_o.as_n;
wire        uds_n = m68k_0_o.uds_n;
wire        lds_n = m68k_0_o.lds_n;
wire        rw    = m68k_0_o.rw;
wire [15:0] cd    = m68k_0_o.d[15:0];
wire        iack  = m68k_0_o.fc == 3'b111;

// memory map (foodf.cpp main_map, mirrors applied)
wire r_rom  = ca[23:22] == 2'b00 && !ca[16];                 // 000000-00FFFF, mirror 3E0000
wire r_ram1 = ca[23:22] == 2'b00 && ca[16:14] == 3'b101;     // 014000-014FFF, mirror 3E3000
wire r_ram2 = ca[23:22] == 2'b00 && ca[16:14] == 3'b110;     // 018000-018FFF
wire r_spr  = ca[23:22] == 2'b00 && ca[16:14] == 3'b111;     // 01C000-01C0FF, mirror 3E3F00
wire r_pf   = ca[23:18] == 6'b100000;                        // 800000-8007FF, mirror 03F800
wire r_nv   = ca[23:18] == 6'b100100;                        // 900000-9001FF, mirror 03FE00
wire r_io   = ca[23:18] == 6'b100101;                        // 940000-95FFFF, mirror 020000; ca[16:14] = register
wire r_pk2  = ca[23:18] == 6'b101001;                        // A40000 POKEY 2
wire r_pk1  = ca[23:18] == 6'b101010;                        // A80000 POKEY 1
wire r_pk3  = ca[23:18] == 6'b101011;                        // AC0000 POKEY 3
wire r_pk   = r_pk1 | r_pk2 | r_pk3;
wire [2:0] io_sel = ca[16:14];                               // 0 ADC read, 1 ADC select, 2 inputs / digital_w,
                                                             // 4 palette, 5 NVRAM recall, 6 watchdog
wire [21:0] hi_base = {game_cfg[17:8], 12'h000};             // maincpu_hi page (game_cfg bytes 1-2)
wire [21:0] lo_base = {game_cfg[33:24], 12'h000};            // maincpu_lo page (bytes 3-4)

localparam [2:0] B_IDLE = 3'd0, B_ROMHI = 3'd1, B_ROMGAP = 3'd2, B_ROMLO = 3'd3, B_RAM = 3'd4, B_RAM2 = 3'd5,
                 B_PK = 3'd6, B_DONE = 3'd7;
logic [2:0]  bst = B_IDLE;
logic [15:0] rd;
logic        ram_we;                             // one clock, first clock of B_RAM
logic        adc_aos, adc_rd;
logic  [1:0] adc_a;

wire [7:0] dsw = in_ports[15:8];
wire [7:0] stick_ch [4];
assign stick_ch[0] = stick[31:24] ^ 8'h7F;       // STICK1_Y (PORT_REVERSE: up = 0xFF, centre 0x7F)
assign stick_ch[1] = stick[15:8]  ^ 8'h7F;       // STICK0_Y
assign stick_ch[2] = stick[23:16] ^ 8'h7F;       // STICK1_X
assign stick_ch[3] = stick[7:0]   ^ 8'h7F;       // STICK0_X

wire [7:0] pk_dout = r_pk1 ? (ca[4] ? pokey_0_o.dout : {dsw[ca[3:1]], 7'd0})   // pot_r: (DSW >> n) << 7
                   : r_pk2 ? pokey_1_o.dout : pokey_2_o.dout;

always_ff @(posedge clk) begin
    ram_we  <= 1'b0;
    dig_wr  <= 1'b0;
    adc_aos <= 1'b0;
    adc_rd  <= 1'b0;
    if (cpu_rst) begin
        bst    <= B_IDLE;
        rc_req <= 1'b0;
    end
    else case (bst)
        B_IDLE:
            if (!as_n && !iack && (!uds_n || !lds_n)) begin
                if (r_rom) begin
                    rc_bank <= 3'd0;
                    rc_a    <= hi_base + {7'd0, ca[15:1]};
                    rc_req  <= 1'b1;
                    bst     <= B_ROMHI;
                end
                else if (r_pk) bst <= B_PK;
                else begin
                    ram_we <= ~rw;
                    if (!rw && !lds_n && r_io && io_sel == 3'd2) begin
                        dig_wr <= 1'b1;
                        dig_d  <= cd[7:0];
                    end
                    if (!rw && r_io && io_sel == 3'd1) begin                  // 944000-7: address_offset_start_w
                        adc_aos <= 1'b1;
                        adc_a   <= ca[2:1];
                    end
                    if (rw && r_io && io_sel == 3'd0) adc_rd <= 1'b1;        // 940001: data_r
                    bst <= B_RAM;
                end
            end
        B_ROMHI:
            if (rc_ack) begin
                rd[15:8] <= rc_d;
                rc_req   <= 1'b0;
                bst      <= B_ROMGAP;
            end
        B_ROMGAP: begin
            rc_bank <= 3'd1;
            rc_a    <= lo_base + {7'd0, ca[15:1]};
            rc_req  <= 1'b1;
            bst     <= B_ROMLO;
        end
        B_ROMLO:
            if (rc_ack) begin
                rd[7:0] <= rc_d;
                rc_req  <= 1'b0;
                bst     <= B_DONE;
            end
        B_RAM: bst <= B_RAM2;
        B_RAM2: begin
            rd  <= r_ram1 ? {pr_o[1].a_q, pr_o[2].a_q}
                 : r_ram2 ? {pr_o[7].a_q, pr_o[8].a_q}
                 : r_spr  ? {pr_o[5].a_q, pr_o[6].a_q}
                 : r_pf   ? {pr_o[3].a_q, pr_o[4].a_q}
                 : r_nv   ? {8'hFF, 4'h0, pr_o[0].a_q[3:0]}
                 : (r_io && io_sel == 3'd0) ? {8'hFF, adc_0_o.dout}
                 : (r_io && io_sel == 3'd2) ? {8'h00, in_ports[7:0]}
                 : 16'hFFFF;
            bst <= B_DONE;
        end
        B_PK:
            if (rw) begin
                rd  <= {8'hFF, pk_dout};
                bst <= B_DONE;
            end
            else if (pk_ce) bst <= B_DONE;              // write taken on a POKEY clock edge
        // end of access = data strobes released (not AS): TAS holds AS low across its read and write, and the
        // write half must start a new access
        B_DONE:
            if (as_n || (uds_n && lds_n)) bst <= B_IDLE;
        default: bst <= B_IDLE;
    endcase
end

always_comb begin
    m68k_0_i         = '0;
    m68k_0_i.d       = {16'd0, rd};
    m68k_0_i.dtack_n = bst != B_DONE;
    m68k_0_i.dsack_n = 2'b11;
    m68k_0_i.sterm_n = 1'b1;
    m68k_0_i.berr_n  = 1'b1;
    m68k_0_i.halt_n  = ~cpu_rst;                // external reset = RESET + HALT together (68000 / 68010)
    m68k_0_i.reset_n = ~cpu_rst;
    m68k_0_i.vpa_n   = ~(iack && !as_n);         // interrupt acknowledge: autovector
    m68k_0_i.avec_n  = 1'b1;
    m68k_0_i.cdis_n  = 1'b1;
    m68k_0_i.ipl_n   = ~ipl;
    m68k_0_i.br_n    = 1'b1;
    m68k_0_i.bgack_n = 1'b1;
    m68k_0_i.mode    = 1'b0;
end

/////////////////////////////  ADC0809  /////////////////////////////

always_comb begin
    adc_0_i       = '0;
    adc_0_i.reset = cpu_rst;
    adc_0_i.aos   = adc_aos;
    adc_0_i.rd    = adc_rd;
    adc_0_i.addr  = {1'b0, adc_a};
    adc_0_i.vin   = {32'hFFFFFFFF, stick_ch[3], stick_ch[2], stick_ch[1], stick_ch[0]};
end

/////////////////////////////  POKEYs  /////////////////////////////

wire pk_wr = bst == B_PK && !rw && !lds_n;
always_comb begin
    pokey_0_i         = '0;
    pokey_0_i.reset_n = ~cpu_rst;
    pokey_0_i.ce      = pk_ce;
    pokey_0_i.wr_en   = pk_wr && r_pk1;
    pokey_0_i.addr    = ca[4:1];
    pokey_0_i.din     = cd[7:0];
    pokey_1_i         = pokey_0_i;
    pokey_1_i.wr_en   = pk_wr && r_pk2;
    pokey_2_i         = pokey_0_i;
    pokey_2_i.wr_en   = pk_wr && r_pk3;
end

wire [7:0] snd = {4'd0, pokey_0_o.ch0} + {4'd0, pokey_0_o.ch1} + {4'd0, pokey_0_o.ch2} + {4'd0, pokey_0_o.ch3}
               + {4'd0, pokey_1_o.ch0} + {4'd0, pokey_1_o.ch1} + {4'd0, pokey_1_o.ch2} + {4'd0, pokey_1_o.ch3}
               + {4'd0, pokey_2_o.ch0} + {4'd0, pokey_2_o.ch1} + {4'd0, pokey_2_o.ch2} + {4'd0, pokey_2_o.ch3};
always_ff @(posedge clk) begin
    audio_l <= $signed({1'b0, snd, 7'd0});       // 0..180 x 128, three POKEYs mixed equally
    audio_r <= $signed({1'b0, snd, 7'd0});
end

/////////////////////////////  Line renderer  /////////////////////////////

// Renders the next display line into line buffer half ~dbuf (block 13 port A): the 32 playfield tiles (opaque),
// then the sprites 0x3F -> 0x10 (word pairs 0x7E -> 0x20), front to back: a sprite pixel lands only where no earlier
// sprite pixel landed, and a priority-1 pixel is also hidden by an opaque playfield pixel (pen != 0). Entry =
// palette index: playfield {color6, pen2}, sprite {0, color5, pen2}. Sprite x wraps mod 256 (drawn at x and
// x - 256). CRT flip = the display reads the line mirrored and the renderer draws line 223 - y.
localparam [3:0] R_IDLE = 4'd0, R_PF0 = 4'd1, R_PF1 = 4'd2, R_PF2 = 4'd3, R_PF3 = 4'd4, R_PF4 = 4'd5,
                 R_PF5 = 4'd6, R_PFX = 4'd7, R_SP0 = 4'd8, R_SP1 = 4'd9, R_SP2 = 4'd10, R_SP3 = 4'd11,
                 R_SPG = 4'd12, R_SPX = 4'd13;
logic  [3:0] rst_ = R_IDLE;
logic  [8:0] tv;                                 // target raster line
logic  [7:0] gy;                                 // game line drawn
logic  [4:0] tcol;
logic  [3:0] px;                                 // pixel in tile (0-7) / sprite (0-15)
logic  [8:0] t_code;
logic  [5:0] t_color;
logic  [2:0] t_fy;
logic  [7:0] t_ba, t_bb;                         // tile bytes: +8+y (pixels 0-3), +y (pixels 4-7)
logic  [5:0] sn;                                 // sprite number
logic [15:0] s_d1;
logic  [7:0] s_x;
logic  [3:0] s_r;
logic  [2:0] s_g;                                // gfx fetch step
logic  [7:0] s_l16, s_l0, s_h16, s_h0;
logic [255:0] written;                           // a sprite pixel landed here this line
logic [255:0] pf_opq;                            // playfield pixel here is opaque (pen != 0)
logic        lb_we;
logic  [7:0] lb_x, lb_d;
logic  [9:0] pf_ra;
logic  [6:0] sp_ra;

wire [15:0] pfw   = {pr_o[3].b_q, pr_o[4].b_q};
wire [15:0] s_q   = {pr_o[5].b_q, pr_o[6].b_q};
wire  [7:0] s_ypos = 8'hEF - s_q[7:0];           // (0xFF - data2 - 16) & 0xFF
wire  [7:0] s_row  = gy - s_ypos;

// tile pixel (charlayout: planes {0, 4}, x {64-67, 0-3}, MSB first; plane offset 0 = pen bit 1)
wire  [2:0] t_x  = pf_flip ? ~px[2:0] : px[2:0];
wire  [1:0] t_pen = t_x[2] ? {t_bb[3'd7 - {1'b0, t_x[1:0]}], t_bb[3'd3 - {1'b0, t_x[1:0]}]}
                           : {t_ba[3'd7 - {1'b0, t_x[1:0]}], t_ba[3'd3 - {1'b0, t_x[1:0]}]};
// sprite pixel (spritelayout: planes {half, 0}, x {128-135, 0-7}, MSB first)
wire  [3:0] s_sx = s_d1[15] ? ~px : px;          // hflip
wire  [1:0] s_pen = s_sx[3] ? {s_h0[3'd7 - s_sx[2:0]], s_l0[3'd7 - s_sx[2:0]]}
                            : {s_h16[3'd7 - s_sx[2:0]], s_l16[3'd7 - s_sx[2:0]]};
wire  [7:0] s_dx = s_x + {4'd0, px};

// at line_start the line about to show is vc + 1 (buffer ~dbuf after the toggle); render vc + 2 into the other half
wire [8:0] tv_next = vc == 9'd257 ? 9'd0 : vc == 9'd258 ? 9'd1 : vc + 9'd2;

always_ff @(posedge clk) begin
    lb_we <= 1'b0;
    if (line_start && nv_done) begin
        rst_    <= R_PF0;
        tv      <= tv_next;
        gy      <= crt_flip ? 8'd223 - tv_next[7:0] : tv_next[7:0];
        tcol    <= 5'd0;
        written <= '0;
    end
    else case (rst_)
        R_PF0: begin pf_ra <= {tcol, gy[7:3]}; rst_ <= R_PF1; end          // scan cols: index = col * 32 + row
        R_PF1: rst_ <= R_PF2;
        R_PF2: begin
            t_code  <= {pfw[15], pfw[7:0]};
            t_color <= pfw[13:8];
            t_fy    <= pf_flip ? ~gy[2:0] : gy[2:0];
            rst_    <= R_PF3;
        end
        R_PF3: rst_ <= R_PF4;                                               // gw_a0 = code * 16 + 8 + fy
        R_PF4: begin t_ba <= gw_q0; rst_ <= R_PF5; end                     // gw_a0 = code * 16 + fy
        R_PF5: begin t_bb <= gw_q0; rst_ <= R_PFX; px <= 4'd0; end
        R_PFX: begin
            lb_we <= 1'b1;
            lb_x  <= {tcol, px[2:0]} + 8'd8;                               // screen x = tile x + 8 (scrollx -8)
            lb_d  <= {t_color, t_pen};
            pf_opq[{tcol, px[2:0]} + 8'd8] <= t_pen != 2'd0;
            px    <= px + 4'd1;
            if (px == 4'd7) begin
                tcol <= tcol + 5'd1;
                rst_ <= tcol == 5'd31 ? R_SP0 : R_PF0;
                sn   <= 6'h3F;
            end
        end
        R_SP0: begin sp_ra <= {sn, 1'b0}; rst_ <= R_SP1; end
        R_SP1: begin sp_ra <= {sn, 1'b1}; rst_ <= R_SP2; end
        R_SP2: begin s_d1 <= s_q; rst_ <= R_SP3; end
        R_SP3: begin
            s_x  <= s_q[15:8];
            s_r  <= s_d1[14] ? ~s_row[3:0] : s_row[3:0];                    // vflip
            s_g  <= 3'd0;
            if (s_row[7:4] == 4'd0) rst_ <= R_SPG;
            else begin
                sn   <= sn - 6'd1;
                rst_ <= sn == 6'h10 ? R_IDLE : R_SP0;
            end
        end
        R_SPG: begin                                                        // gw_a1 = fetch s_g (below); q one clock later
            s_g <= s_g + 3'd1;
            if (s_g == 3'd1) s_l16 <= gw_q1;
            if (s_g == 3'd2) s_l0  <= gw_q1;
            if (s_g == 3'd3) s_h16 <= gw_q1;
            if (s_g == 3'd4) begin s_h0 <= gw_q1; px <= 4'd0; rst_ <= R_SPX; end
        end
        R_SPX: begin
            if (s_pen != 2'd0) begin
                written[s_dx] <= 1'b1;                                      // set even where it is hidden
                if (!written[s_dx] && (!s_d1[13] || !pf_opq[s_dx])) begin   // first sprite wins; pri 1 behind playfield
                    lb_we <= 1'b1;
                    lb_x  <= s_dx;
                    lb_d  <= {1'b0, s_d1[12:8], s_pen};
                end
            end
            px <= px + 4'd1;
            if (px == 4'd15) begin
                sn   <= sn - 6'd1;
                rst_ <= sn == 6'h10 ? R_IDLE : R_SP0;
            end
        end
        default: rst_ <= R_IDLE;
    endcase
end

// gfx window port 0: playfield tile bytes; port 1: sprite bytes / NVRAM default load
always_comb begin
    gw_a0 = {2'b00, t_code, rst_ == R_PF3, t_fy};
    // obj at window 0x3000: lo plane 0x3000, hi plane 0x5000; + pict * 32 + 16 (pixels 0-7) / + 0 (pixels 8-15) + r
    gw_a1 = (s_g[1] ? 15'h5000 : 15'h3000) + {2'b00, s_d1[7:0], ~s_g[0], s_r};
    if (!nv_done) gw_a1 = {7'h20, nv_i[7:0]};                               // 0x2000 + i
end

/////////////////////////////  Display  /////////////////////////////

logic [7:0] lb_rx;
logic [7:0] pal_a;
always_ff @(posedge clk) begin
    ce_pix <= ph == 3'd4;
    if (ph == 3'd0) lb_rx <= crt_flip ? ~hc[7:0] : hc[7:0];
    if (ph == 3'd2) pal_a <= pr_o[13].b_q;
    if (ph == 3'd4) begin
        video_hblank <= hc >= 9'd256;
        video_vblank <= vc >= 9'd224;
        video_hs     <= hc >= hs_at && hc < hs_at + 9'd32;
        video_vs     <= vc >= vs_at && vc < vs_at + 9'd3;
        if (hc >= 9'd256 || vc >= 9'd224) {video_r, video_g, video_b} <= 24'd0;
        else begin
            video_r <= lut3(pr_o[9].b_q[2:0]);
            video_g <= lut3(pr_o[9].b_q[5:3]);
            video_b <= lut2(pr_o[9].b_q[7:6]);
        end
    end
end

// resistor weights: 1000 / 470 / 220 ohm for R and G, 470 / 220 for B
function automatic [7:0] lut3(input [2:0] v);
    case (v)
        3'd0: lut3 = 8'd0;    3'd1: lut3 = 8'd33;   3'd2: lut3 = 8'd71;   3'd3: lut3 = 8'd104;
        3'd4: lut3 = 8'd151;  3'd5: lut3 = 8'd184;  3'd6: lut3 = 8'd222;  default: lut3 = 8'd255;
    endcase
endfunction
function automatic [7:0] lut2(input [1:0] v);
    case (v)
        2'd0: lut2 = 8'd0;    2'd1: lut2 = 8'd81;   2'd2: lut2 = 8'd174;  default: lut2 = 8'd255;
    endcase
endfunction

/////////////////////////////  RAM pool  /////////////////////////////

wire cpu_we_hi = ram_we && !uds_n;
wire cpu_we_lo = ram_we && !lds_n;
always_comb begin
    pr_i = '0;
    // 0: X2212 256 x 4 (low byte lane); NVRAM default loaded after reset
    pr_i[0].a_addr = {8'd0, nv_done ? ca[8:1] : nv_a};
    pr_i[0].a_d    = nv_done ? cd[7:0] : nv_d;
    pr_i[0].a_we   = nv_done ? (cpu_we_lo && r_nv) : nv_we;
    // 1 / 2: RAM 014000 (hi / lo)
    pr_i[1].a_addr = {5'd0, ca[11:1]};  pr_i[1].a_d = cd[15:8];  pr_i[1].a_we = cpu_we_hi && r_ram1;
    pr_i[2].a_addr = {5'd0, ca[11:1]};  pr_i[2].a_d = cd[7:0];   pr_i[2].a_we = cpu_we_lo && r_ram1;
    // 3 / 4: playfield 32 x 32 words; B = renderer
    pr_i[3].a_addr = {6'd0, ca[10:1]};  pr_i[3].a_d = cd[15:8];  pr_i[3].a_we = cpu_we_hi && r_pf;
    pr_i[4].a_addr = {6'd0, ca[10:1]};  pr_i[4].a_d = cd[7:0];   pr_i[4].a_we = cpu_we_lo && r_pf;
    pr_i[3].b_addr = {6'd0, pf_ra};
    pr_i[4].b_addr = {6'd0, pf_ra};
    // 5 / 6: sprite RAM 128 words; B = renderer
    pr_i[5].a_addr = {9'd0, ca[7:1]};   pr_i[5].a_d = cd[15:8];  pr_i[5].a_we = cpu_we_hi && r_spr;
    pr_i[6].a_addr = {9'd0, ca[7:1]};   pr_i[6].a_d = cd[7:0];   pr_i[6].a_we = cpu_we_lo && r_spr;
    pr_i[5].b_addr = {9'd0, sp_ra};
    pr_i[6].b_addr = {9'd0, sp_ra};
    // 7 / 8: RAM 018000 (hi / lo)
    pr_i[7].a_addr = {5'd0, ca[11:1]};  pr_i[7].a_d = cd[15:8];  pr_i[7].a_we = cpu_we_hi && r_ram2;
    pr_i[8].a_addr = {5'd0, ca[11:1]};  pr_i[8].a_d = cd[7:0];   pr_i[8].a_we = cpu_we_lo && r_ram2;
    // 9: palette 256 x BBGGGRRR (write-only for the CPU; low byte lane); B = display
    pr_i[9].a_addr = {8'd0, ca[8:1]};   pr_i[9].a_d = cd[7:0];   pr_i[9].a_we = cpu_we_lo && r_io && io_sel == 3'd4;
    pr_i[9].b_addr = {8'd0, pal_a};
    // 13: line buffers {half, x}; A = renderer, B = display
    pr_i[13].a_addr = {7'd0, ~dbuf, lb_x};  pr_i[13].a_d = lb_d;  pr_i[13].a_we = lb_we;
    pr_i[13].b_addr = {7'd0, dbuf, lb_rx};
end

/* verilator lint_off UNUSED */
wire unused = ^{game_cfg, in_ports, adc_0_o.eoc, adc_0_o.eoc_ff, tv, m68k_0_o, pokey_0_o.pot_count,
                pokey_1_o, pokey_2_o.pot_count, pokey_2_o.dout, pr_o};
/* verilator lint_on UNUSED */

endmodule
