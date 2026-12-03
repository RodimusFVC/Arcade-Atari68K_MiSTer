//============================================================================
//  blstroid_board.sv - Atari Blasteroids on the Atari68K pools
//  Copyright (C) 2026 Rodimus
//  Based on MAME atari/blstroid.cpp, atari/atarijsa.cpp and atari/atarimo.cpp (Aaron Giles, BSD-3-Clause)
//
//  Boards never instantiate a CPU, sound chip, ROM store or board RAM: this board drives the pool ports
//  (rtl/atari68k_dispatcher.sv, Pool contract in Claude/atari68k_core_2026-11-22.md).
//
//  Clock: clock set 0 = 42.954545 MHz = 3 x 14.318181 MHz. ph = clk / 6: 68000 7.16 MHz (cen_p ph 0, cen_n ph 3);
//  pixel = clk / 3 = 14.318181 MHz (double horizontal resolution): raster 912 x 262, visible 640 x 240. The beam
//  counter hc counts 7.16 MHz steps (0-455); the wide pixel is {hc, ph >= 3}. clk / 24 = 1.79 MHz (6502 cycle minimum),
//  clk / 12 = 3.58 MHz (YM2151).
//  68000 map (address mask 0x83FFFF): 000000-03FFFF ROM; 800000 watchdog, 800200 scanline IRQ ack, 800400 VBLANK IRQ
//  ack, 800600 EEPROM unlock, 800800-8009FF priority RAM (write only), 800A01 JSA command, 800C00 JSA sound reset,
//  800E00 halt until HBLANK; 801401 JSA response, 801800 / 801804 dials, 801C00 / 801C02 inputs; 802000-8023FF palette,
//  803000-8033FF EEPROM 2804 (low byte), 804000-804FFF playfield, 805000-805FFF motion objects, 806000-807FFF RAM.
//  Unmapped reads give 0xFFFF. IRQ2 (autovectored) = VBLANK start, IRQ4 = JSA response pending; the scanline interrupt
//  (IRQ1, alpha-less band bit in playfield column 40) is not connected. A write to 800E00 stops the 68000 (clock
//  enables held, between bus cycles) until the beam reaches the horizontal blank point (wide pixel 820 = hc 410).
//  Sound: JSA I (6502, YM2151; POKEY and TMS5220 not fitted), stereo, YM 0.60 per side x the MIX volume.
//  Video: playfield 64 x 32 tiles of 16 x 8 (8 x 8 packed 4 bpp tiles drawn 2 x 1; code = word & 0x1FFF, colour =
//  word >> 13, palette 0x100 + entry); motion objects 16 x 8 packed 4 bpp (two half-regions), linked list from entry 0
//  (link = word 2 >> 3, 512 entries), list order = last wins. Merge: a motion object pixel wins when the priority RAM
//  bit 0 at {playfield pen bit 3, playfield colour, MO colour} is set. Palette 512 x xRGB_555.
//  Pools used:
//    m68k_0           68000 main (68010 build); autovectored
//    t65_0, ym2151_0    JSA I 6502 + YM2151
//    ROM cache        banks 0 / 1 main hi / lo (program word cache misses), 2 6502; one board arbiter (main, sound)
//    tile cache       playfield ("tiles" role, 8-bit region: one request = one whole 8 x 8 tile, plane stride 8) and MO
//                     ("obj" role: plane 0 = low half, plane 1 = high half 0x80000 further = 2 rows of 16 pixels)
//    RAM blocks       0 EEPROM 2804, 1/2 + 16 program word cache (data hi / lo, line tags), 3/4 playfield, 5/6 MO,
//                     7 priority RAM, 9/10 palette, 14/17 RAM 806000 (hi / lo), 15 6502 RAM, 13 playfield line
//                     buffers {slot, x}, 11 MO line buffers {slot, x}
//  Bus timing: as the Klax board (writes end at once, RAM / IO reads after 3 clocks, program reads through the word
//  cache: a hit ends in 2 clocks).
//============================================================================

module blstroid_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    input  logic [255:0] game_cfg,
    output logic        ce_pix,

    input  logic [47:0] in_ports,          // IN0 low / IN1 low / JSAI (gen_mra PORTS_BY_MACHINE["blstroid"])
    input  logic [31:0] analog,            // {-, -, DIAL1, DIAL0}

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
wire ce_179 = run && div24 == 5'd0;
wire ce_358 = run && (div24 == 5'd0 || div24 == 5'd12);
logic halt;                                              // 800E00: 68000 stopped until the horizontal blank point
wire  frz = halt && m68k_0_o.as_n;                       // between bus cycles only
assign m68k_0_cen_p = run && ph == 3'd0 && !frz;
assign m68k_0_cen_n = run && ph == 3'd3 && !frz;

/////////////////////////////  Reset-time init  /////////////////////////////

// After reset: EEPROM (block 0, 512 B) filled with 0xFF (a blank 2804) unless a saved NVRAM was loaded, and the
// program word cache tags (block 16, 8K lines) cleared; CPU held until done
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
wire hblank = hc >= 9'd320;                              // wide pixel >= 640

wire [8:0] hs_at = 9'd360 + {{5{h_adj[3]}}, h_adj};
wire [8:0] vs_at = 9'd250 + {{5{v_adj[3]}}, v_adj};

/////////////////////////////  68000 address decode  /////////////////////////////

localparam [3:0] R_NONE = 4'd0, R_ROM = 4'd1, R_EE = 4'd2, R_RSP = 4'd3, R_DIAL = 4'd4, R_IN = 4'd5, R_PAL = 4'd6,
                 R_PF = 4'd7, R_MO = 4'd8, R_RAM = 4'd9, R_CTL = 4'd10, R_PRI = 4'd11;
function automatic [3:0] decode(input [23:1] a);
    decode = R_NONE;
    if (!a[23])                     decode = R_ROM;              // 000000-03FFFF (mirrored through the address mask)
    else case (a[14:12])
        3'd0:    decode = a[11:9] == 3'd4 ? R_PRI : R_CTL;       // 800000-800FFF: write registers, priority RAM
        3'd1:    case (a[11:10])
                     2'd1:    decode = R_RSP;                    // 801400
                     2'd2:    decode = R_DIAL;                   // 801800 / 801804
                     2'd3:    decode = R_IN;                     // 801C00 / 801C02
                     default: decode = R_NONE;
                 endcase
        3'd2:    decode = R_PAL;                                 // 802000-8023FF (mirrored in 802000-802FFF)
        3'd3:    decode = R_EE;                                  // 803000-8033FF (mirrored in 803000-803FFF)
        3'd4:    decode = R_PF;                                  // 804000-804FFF
        3'd5:    decode = R_MO;                                  // 805000-805FFF
        default: decode = R_RAM;                                 // 806000-807FFF
    endcase
endfunction

wire [21:0] mhi_base   = {game_cfg[17:8], 12'h000};        // maincpu_hi page (game_cfg bytes 1-2)
wire [21:0] mlo_base   = {game_cfg[33:24], 12'h000};       // maincpu_lo (bytes 3-4)
wire [21:0] snd_base   = {game_cfg[81:72], 12'h000};       // snd (bytes 9-10)
wire [21:0] obj_base   = {game_cfg[161:152], 12'h000};     // obj (bytes 19-20): sprites, high half + 0x80000
wire [21:0] tiles_base = {game_cfg[177:168], 12'h000};     // tiles (bytes 21-22): playfield

/////////////////////////////  Shared state and events  /////////////////////////////

logic        vbl_irq;                                    // IRQ2
logic        m2s_ready, s2m_ready;                       // JSA command (main -> 6502) / response (6502 -> main)
logic  [7:0] m2s_data, s2m_data;
logic        ee_unl;
logic        snd_reset_pulse;                            // stretched: the 6502 only samples reset on its enable
logic  [5:0] snd_rst_cnt;
logic        m_ev_ack, m_ev_sndrst, m_ev_cmd, m_ev_resp_rd, m_ev_unlock, m_ev_eewr, m_ev_halt;
logic  [7:0] m_ev_d;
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

// IN0 / IN1 (801C00 / 801C02) low byte: {service (IN0) / unused (IN1), JSA command pending (active low), VBLANK,
// HBLANK, buttons 4-1 (active low)}; high byte unused (1s)
wire  [7:0] in0 = {in_ports[7], ~m2s_ready, vblank, hblank, in_ports[3:0]};
wire  [7:0] in1 = {in_ports[15], ~m2s_ready, vblank, hblank, in_ports[11:8]};

localparam [2:0] B_IDLE = 3'd0, B_ROMHI = 3'd1, B_ROMGAP = 3'd2, B_ROMLO = 3'd3, B_RAM = 3'd4, B_RAM2 = 3'd5,
                 B_PC = 3'd6, B_DONE = 3'd7;
logic  [2:0] mbst = B_IDLE;
logic [15:0] mrd;
logic        m_we;                                       // pool write, the clock after the write was seen
logic        m_req, m_ack;
logic  [2:0] m_bank;
logic [21:0] m_a;
logic  [7:0] arb_d;

// program word cache (blocks 1 / 2 data at ma[15:1], block 16 tag at ma[15:3] = {valid word 3..0, ma[17:16]}), read
// at the CPU address every clock; pc_we writes the filled word + updated tag
logic        pc_we;
logic [15:0] pc_d;
logic  [7:0] pc_t;
wire   [7:0] pc_tq  = pr_o[16].a_q;
wire   [3:0] pc_wb  = 4'd1 << ma[2:1];
wire         pc_hit = pc_tq[1:0] == ma[17:16] && |(pc_tq[5:2] & pc_wb);

always_ff @(posedge clk) begin
    m_we  <= 1'b0;
    pc_we <= 1'b0;
    {m_ev_ack, m_ev_sndrst, m_ev_cmd, m_ev_resp_rd, m_ev_unlock, m_ev_eewr, m_ev_halt} <= 7'd0;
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
                        if (m_reg == R_CTL)
                            case (ma[11:9])
                                3'd2: m_ev_ack <= 1'b1;                                      // 800400 VBLANK ack
                                3'd3: m_ev_unlock <= 1'b1;                                   // 800600
                                3'd5: if (!m68k_0_o.lds_n) begin m_ev_cmd <= 1'b1; m_ev_d <= md[7:0]; end   // 800A01
                                3'd6: m_ev_sndrst <= 1'b1;                                   // 800C00
                                3'd7: m_ev_halt <= 1'b1;                                     // 800E00
                                default: ;                                                   // watchdog, IRQ1 ack
                            endcase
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
                m_a    <= mhi_base + {5'd0, ma[17:1]};
                m_req  <= 1'b1;
                pc_t   <= pc_tq[1:0] == ma[17:16] ? (pc_tq | {2'b00, pc_wb, 2'b00}) : {2'b00, pc_wb, ma[17:16]};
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
            m_a    <= mlo_base + {5'd0, ma[17:1]};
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
                R_EE:   mrd <= {8'hFF, ee_unl ? 8'hFF : pr_o[0].a_q};     // /OE inactive while unlocked: unmapped
                R_RSP:  mrd <= {8'hFF, s2m_data};
                R_DIAL: mrd <= ma[2:1] == 2'd0 ? {8'hFF, analog[7:0]} : ma[2:1] == 2'd2 ? {8'hFF, analog[15:8]} : 16'hFFFF;
                R_IN:   mrd <= {8'hFF, ma[1] ? in1 : in0};
                R_PAL:  mrd <= {pr_o[9].a_q, pr_o[10].a_q};
                R_PF:   mrd <= {pr_o[3].a_q, pr_o[4].a_q};
                R_MO:   mrd <= {pr_o[5].a_q, pr_o[6].a_q};
                R_RAM:  mrd <= {pr_o[14].a_q, pr_o[17].a_q};
                default: mrd <= 16'hFFFF;
            endcase
            mbst <= B_DONE;
        end
        // end of access = data strobes released (not AS): TAS holds AS low across its read and write
        B_DONE: if (!m_as || !m_ds) mbst <= B_IDLE;
        default: mbst <= B_IDLE;
    endcase
end

wire [2:0] m_ipl = s2m_ready ? 3'd4 : vbl_irq ? 3'd2 : 3'd0;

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

/////////////////////////////  JSA I sound board (6502)  /////////////////////////////

// atarijsa1_map: 0000-1FFF RAM, 2000-2001 YM2151, 2800 (mirror 01F9): 2802 command read, 2804 RDIO, 2806 IRQ ack;
// 2A00: 2A00 TMS data (not fitted), 2A02 response write, 2A04 WRIO, 2A06 MIX; 2C00 POKEY (not fitted: reads 0xFF);
// 3000-3FFF bank (WRIO 7:6); 4000-FFFF ROM.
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
logic  [7:0] wrio;                                       // 7:6 bank, 0 YM /reset
logic  [7:0] mix;                                        // 3:1 YM volume
logic        ym_wr;
logic        timed_int;
logic [17:0] tint_cnt;
logic        s_ev_irq_ack;

// RDIO: 7 self test (0: the test line is inverted twice), 6 command pending (active low), 5 response full, 4 TMS ready
// (not fitted: 0), 3 0, 2:0 coins (JSAI port)
wire [7:0] s_rdio = {1'b0, ~m2s_ready, s2m_ready, 1'b0, 1'b0, in_ports[18:16]};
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
                        default: ;                               // TMS5220 data: not fitted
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

// main 68000 (word cache misses), 6502; a grant runs one cache read, then a clock with rc_req low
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

/////////////////////////////  Latches and interrupts  /////////////////////////////

always_ff @(posedge clk) begin
    if (snd_rst_cnt != 6'd0) snd_rst_cnt <= snd_rst_cnt - 6'd1;
    snd_reset_pulse <= snd_rst_cnt != 6'd0;
    if (cpu_rst) begin
        vbl_irq   <= 1'b0;
        m2s_ready <= 1'b0;
        s2m_ready <= 1'b0;
        ee_unl    <= 1'b0;
        halt      <= 1'b0;
    end
    else begin
        if (ph == 3'd0 && hc == 9'd0 && vc == 9'd240) vbl_irq <= 1'b1;
        if (m_ev_ack) vbl_irq <= 1'b0;
        if (m_ev_unlock) ee_unl <= 1'b1;
        if (m_ev_eewr) ee_unl <= 1'b0;                     // 2804: locks after a write
        if (m_ev_halt) halt <= 1'b1;
        else if (ph == 3'd0 && hc == 9'd410) halt <= 1'b0;  // 9/10 of the 912-pixel line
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

// stereo: each YM2151 output x 0.60 x (mix[3:1] / 7) = x g x 351 / 4096 (shift-add, no multiplier)
always_ff @(posedge clk) begin
    audio_l <= sat16(kym(ych(ym2151_0_o.left, mix[3:1])) >>> 12);
    audio_r <= sat16(kym(ych(ym2151_0_o.right, mix[3:1])) >>> 12);
end

function automatic [15:0] sat16(input signed [31:0] v);
    sat16 = v > 32'sd32767 ? 16'h7FFF : v < -32'sd32768 ? 16'h8000 : v[15:0];
endfunction

// x x 3-bit gain g (0-7)
function automatic signed [18:0] ych(input signed [15:0] x, input [2:0] g);
    logic signed [18:0] s;
    s = $signed({{3{x[15]}}, x});
    ych = (g[0] ? s : 19'sd0) + (g[1] ? s <<< 1 : 19'sd0) + (g[2] ? s <<< 2 : 19'sd0);
endfunction

// x * 351 (256 + 64 + 32 - 1)
function automatic signed [31:0] kym(input signed [18:0] v);
    logic signed [31:0] x;
    x = $signed({{13{v[18]}}, v});
    kym = (x <<< 8) + (x <<< 6) + (x <<< 5) - x;
endfunction

/////////////////////////////  Video engine glue  /////////////////////////////

// The shared video engine (dispatcher, rtl/dispatcher/atari_video.sv) renders in its wide-raster mode (k_wide) into
// the line buffers (render-ahead ring, slot = display line & 7):
//   block 13 {slot, x}: playfield {0, colour3, pen4} (opaque, every pixel)
//   block 11 {slot, x}: motion objects {colour4, pen4}, 0 = none (cleared by the display as it reads)
// Per line: the 43 playfield tiles of map row y / 8 (scan rows, no scroll: word row * 64 + column), each 8 x 8 tile
// drawn 16 pixels wide; then the MO list from entry 0 (4 consecutive words per entry: w0 y [15:7] / height - 1 [3:0],
// w1 hflip [15] / vflip [14] / code [13:0], w2 link [11:3], w3 x [15:6] / colour [3:0]), each object one 16-pixel
// tile column (fetched as two 8-pixel halves), list order, last wins.
// Playfield tile c row r: bytes 32c + 4r .. +3 of the tiles region (pixel 0 = high nibble of the first byte); one tile
// cache request with plane stride 8 returns the whole tile. MO tile c row R: bytes 32c + 4R .. +3 of the low half and
// of the high half (0x80000 further); pixels {hi[0] hi nibble, hi[0] lo, lo[0] hi, lo[0] lo, hi[1] ..}; one request
// (plane 0 = low half at 32c + 8 (R / 2), stride 0x80000) returns rows 2 (R / 2) and 2 (R / 2) + 1.
wire [15:0] pfq   = {pr_o[3].b_q, pr_o[4].b_q};
wire [15:0] mw0   = ve_o.w0, mw1 = ve_o.w1, mw2 = ve_o.w2, mw3 = ve_o.w3;
wire  [4:0] m_h1  = {1'b0, mw0[3:0]} + 5'd1;                         // height in tiles, 1-16
wire  [8:0] m_row = {1'b0, ve_o.gy} + mw0[15:7] + {1'b0, m_h1, 3'b000};
wire  [7:0] m_rv  = {m_h1, 3'b000} - 8'd1 - {1'b0, m_row[6:0]};
wire  [6:0] m_rr  = mw1[14] ? m_rv[6:0] : m_row[6:0];               // vflip: rows reversed
wire [13:0] m_tc  = ve_o.t_code[13:0];

always_comb begin
    ve_i            = '0;
    ve_i.en         = ee_done;
    ve_i.vc         = vc;
    ve_i.line_start = line_start;
    ve_i.k_wide     = 1'b1;
    ve_i.k_wpf      = 2'd1;                                          // packed 4 bpp, whole tile per request
    ve_i.k_wmo      = 2'd2;                                          // packed 4 bpp, two half-regions
    ve_i.k_mo16     = 1'b1;
    ve_i.pf_nohf    = 1'b1;
    ve_i.k_wait     = 1'b1;
    ve_i.pf_tk_a    = tiles_base + {4'd0, pfq[12:0], 5'b00000};
    ve_i.pf_tk_s    = 20'h00008;
    ve_i.pf_attr    = {1'b0, pfq[15:13], 4'd0};
    ve_i.t_tk_a     = obj_base + {3'd0, m_tc, ve_o.t_row[2:1], 3'b000};
    ve_i.t_tk_s     = 20'h80000;
    ve_i.m_vis      = m_row < {1'b0, m_h1, 3'b000};
    ve_i.m_r        = m_rr[2:0];
    ve_i.m_code     = {1'b0, mw1[13:0] + {10'd0, m_rr[6:3]}};
    ve_i.m_w        = 3'd1;                                          // one 16-pixel column = two halves
    ve_i.m_xw       = mw3[15:6];
    ve_i.m_hf       = mw1[15];
    ve_i.m_attr     = {mw3[3:0], 4'd0};
    ve_i.m_link     = {1'b0, mw2[11:3]};
end
assign tk_dsc_en   = 1'b0;
assign tk_dsc_base = 22'd0;

/////////////////////////////  Display  /////////////////////////////

// Per wide pixel (3 clocks, sp = ph % 3), pipelined: sp 0 line buffer addresses (slot vc & 7, x; CRT flip = mirrored),
// sp 2 playfield / MO data (MO entry cleared at the next sp 0), next sp 0 priority RAM read at {pf pen bit 3, pf
// colour, MO colour}, sp 1 palette address (MO when its pixel is drawn and the priority bit is set, else 0x100 +
// playfield), sp 2 palette read, sp 0 RGB out. Output = the pixel addressed two pixels earlier.
logic [9:0] lb_rx;
logic [7:0] pf8, mo8;
logic [8:0] pal_a;
logic       mo_clr;

wire  [2:0] sp3   = ph >= 3'd3 ? ph - 3'd3 : ph;
wire  [1:0] sp    = sp3[1:0];                                     // clock of the wide pixel
wire  [9:0] wx    = {hc, ph >= 3'd3};                               // wide pixel 0-911
wire  [9:0] ox    = wx >= 10'd2 ? wx - 10'd2 : wx + 10'd910;        // pixel leaving the pipeline
wire        mo_v  = mo8[3:0] != 4'd0;
wire        pri_q = pr_o[7].b_q[0];
wire [15:0] pal_q = {pr_o[9].b_q, pr_o[10].b_q};

always_ff @(posedge clk) begin
    ce_pix <= sp == 2'd2;
    mo_clr <= 1'b0;
    case (sp)
        2'd0: lb_rx <= crt_flip ? 10'd639 - wx : wx;
        2'd1: pal_a <= (mo_v && pri_q) ? {1'b0, mo8} : {1'b1, pf8};
        default: begin
            pf8    <= pr_o[13].b_q;
            mo8    <= pr_o[11].b_q;
            mo_clr <= !vblank && wx < 10'd640;               // visible only: vblank lines alias slots being rendered ahead
        end
    endcase
    if (sp == 2'd2) begin
        video_hblank <= ox >= 10'd640;
        video_vblank <= vblank;
        video_hs     <= hc >= hs_at && hc < hs_at + 9'd32;
        video_vs     <= vc >= vs_at && vc < vs_at + 9'd3;
        if (ox >= 10'd640 || vblank) {video_r, video_g, video_b} <= 24'd0;
        else begin
            video_r <= {pal_q[14:10], pal_q[14:12]};
            video_g <= {pal_q[9:5],   pal_q[9:7]};
            video_b <= {pal_q[4:0],   pal_q[4:2]};
        end
    end
end

/////////////////////////////  RAM pool  /////////////////////////////

wire m_we_hi = m_we && !m68k_0_o.uds_n;
wire m_we_lo = m_we && !m68k_0_o.lds_n;
always_comb begin
    pr_i = '0;
    // 0: EEPROM 2804 512 B (low byte lane)
    pr_i[0].a_addr = {7'd0, ee_fill ? ee_i[8:0] : ma[9:1]};
    pr_i[0].a_d    = ee_fill ? 8'hFF : md[7:0];
    pr_i[0].a_we   = ee_fill ? 1'b1 : (m_we && m_reg == R_EE);
    // 1 / 2: program word cache data (hi / lo) at ma[15:1]; 16: its line tags at ma[15:3] (cleared after reset)
    pr_i[1].a_addr  = {1'b0, ma[15:1]};  pr_i[1].a_d  = pc_d[15:8];  pr_i[1].a_we  = pc_we;
    pr_i[2].a_addr  = {1'b0, ma[15:1]};  pr_i[2].a_d  = pc_d[7:0];   pr_i[2].a_we  = pc_we;
    pr_i[16].a_addr = {3'd0, ee_done ? ma[15:3] : ee_i};
    pr_i[16].a_d    = ee_done ? pc_t : 8'h00;
    pr_i[16].a_we   = ee_done ? pc_we : 1'b1;
    // 3 / 4: playfield 64 x 32 (scan rows); B = video engine
    pr_i[3].a_addr = {5'd0, ma[11:1]};  pr_i[3].a_d = md[15:8];  pr_i[3].a_we = m_we_hi && m_reg == R_PF;
    pr_i[4].a_addr = {5'd0, ma[11:1]};  pr_i[4].a_d = md[7:0];   pr_i[4].a_we = m_we_lo && m_reg == R_PF;
    pr_i[3].b_addr = {5'd0, ve_o.pf_row[4:0], ve_o.pf_col};
    pr_i[4].b_addr = {5'd0, ve_o.pf_row[4:0], ve_o.pf_col};
    // 5 / 6: motion objects (512 x 4 words)
    pr_i[5].a_addr = {5'd0, ma[11:1]};  pr_i[5].a_d = md[15:8];  pr_i[5].a_we = m_we_hi && m_reg == R_MO;
    pr_i[6].a_addr = {5'd0, ma[11:1]};  pr_i[6].a_d = md[7:0];   pr_i[6].a_we = m_we_lo && m_reg == R_MO;
    pr_i[5].b_addr = {5'd0, ve_o.mo_l[8:0], ve_o.mo_w};              // engine: entry = 4 consecutive words
    pr_i[6].b_addr = {5'd0, ve_o.mo_l[8:0], ve_o.mo_w};
    // 7: priority RAM (256 x bit 0, low byte, write only); B = display
    pr_i[7].a_addr = {8'd0, ma[8:1]};  pr_i[7].a_d = md[7:0];  pr_i[7].a_we = m_we_lo && m_reg == R_PRI;
    pr_i[7].b_addr = {8'd0, pf8[3], pf8[6:4], mo8[7:4]};
    // 9 / 10: palette 512 words; B = display
    pr_i[9].a_addr  = {7'd0, ma[9:1]};  pr_i[9].a_d  = md[15:8];  pr_i[9].a_we  = m_we_hi && m_reg == R_PAL;
    pr_i[10].a_addr = {7'd0, ma[9:1]};  pr_i[10].a_d = md[7:0];   pr_i[10].a_we = m_we_lo && m_reg == R_PAL;
    pr_i[9].b_addr  = {7'd0, pal_a};
    pr_i[10].b_addr = {7'd0, pal_a};
    // 14 / 17: RAM 806000-807FFF (hi / lo)
    pr_i[14].a_addr = {4'd0, ma[12:1]};  pr_i[14].a_d = md[15:8];  pr_i[14].a_we = m_we_hi && m_reg == R_RAM;
    pr_i[17].a_addr = {4'd0, ma[12:1]};  pr_i[17].a_d = md[7:0];   pr_i[17].a_we = m_we_lo && m_reg == R_RAM;
    // 15: JSA 6502 RAM 8 KB
    pr_i[15].a_addr = {3'd0, sa[12:0]};  pr_i[15].a_d = t65_0_o.dout;  pr_i[15].a_we = s_ram_we;
    // 13: playfield line buffers {slot, x}; A = video engine draw stage, B = display
    pr_i[13].a_addr = {3'd0, ve_o.slot, ve_o.lb_xh, ve_o.lb_a[8:0]};
    pr_i[13].a_d    = ve_o.lb_d;
    pr_i[13].a_we   = ve_o.lb_we && !ve_o.lb_a[9];
    pr_i[13].b_addr = {3'd0, vc[2:0], lb_rx};
    // 11: MO line buffers {slot, x}; A = video engine draw stage, B = display (clears the entry it read)
    pr_i[11].a_addr = {3'd0, ve_o.slot, ve_o.lb_xh, ve_o.lb_a[8:0]};
    pr_i[11].a_d    = ve_o.lb_d;
    pr_i[11].a_we   = ve_o.lb_we && ve_o.lb_a[9];
    pr_i[11].b_addr = {3'd0, vc[2:0], lb_rx};
    pr_i[11].b_d    = 8'd0;
    pr_i[11].b_we   = mo_clr;
end

/* verilator lint_off UNUSED */
wire unused = ^{game_cfg, in_ports, analog, m68k_0_o, pr_o, mw0[6:4], mw1[15], mw2, mw3[5:4], ve_o, t65_0_o.sync,
                ym2151_0_o.ct1, ym2151_0_o.ct2, wrio[5:1], mix};
/* verilator lint_on UNUSED */

endmodule
