//============================================================================
//  via6522.sv -- 6522 VIA (Versatile Interface Adapter): two 8-bit ports with CA1/CA2/CB1/CB2 control lines,
//  two 16-bit timers, an 8-bit shift register, interrupt logic
//  SPDX-License-Identifier: BSD-3-Clause
//  Copyright (C) 2026 Rodimus
//  Port of MAME src/devices/machine/6522via.cpp (license:BSD-3-Clause, copyright-holders: Peter Trauner,
//  Mathis Rosenhauer), MAME 0.289.
//
//  One clock domain: clk + ce (one pulse per phi2 / E cycle). Per ce cycle, in this order (verify/via_ref.h, the
//  MAME transcription it is checked against, uses the same order):
//    1. the timers due this cycle (MAME's timer callbacks: T1, T2, CA2 pulse end, delayed SR IRQ, shift clock),
//    2. the bus access (cs: read side effects / write) -- dout is the read value after step 1,
//    3. the pins, sampled once per ce: PA, PB (PB6 falling edge counts T2), CA2, CB2, CA1, CB1 (CB1 clocks the
//       shift register in modes 0, 3, 7 -- MAME also shifts in on CB1 rising edges in mode 0),
//    4. res (RES pin = MAME device_reset): the bus is ignored, the state after steps 1 and 3 is reset.
//  MAME schedules timers in time; here each is a countdown in ce cycles (fires at 1, 0 = never). The T1 / T2
//  counters MAME computes from the time since a write are kept as registers holding this cycle's value:
//    c1       T1 (MAME m_time1 / m_t1_value): 17 bits, 0x1FFFF = the $FFFF cycle after 0, then the latch
//    c2f      T2 counting down from $FFFF since its last underflow (MAME m_time2)
//    hi8:lo9  T2 in the shift-register T2 modes, 8-bit (MAME m_t2_start / m_t2_load closed form): lo9 0x1FF =
//             the $FF after a low-byte underflow (high byte borrows), then T2LL. The new T2LL applies from the
//             next reload (RULE-1 in verify/via_ref.h; MAME re-derives the past with it -- see REPORT.md)
//    pcnt     T2 counting PB6 pulses (MAME m_t2ch:m_t2cl)
//  MAME behaviour kept where datasheets differ (REPORT.md): CB2 pulse mode = handshake (MAME's CB2 pulse timer has
//  no callback); T1 reloads in one-shot mode; T1 / T2 run N+2 cycles; PA reads output bits AND the pins.
//  rst = power-on (MAME device_start + device_reset), any clock; the pin trackers take the pins' levels (no
//  edge at release). No declaration initialisers: hold rst at power-up.
//============================================================================
`default_nettype none

module via6522 (
    input  wire       clk,
    input  wire       rst,          // power-on state, active high, any clock
    input  wire       ce,           // phi2 / E: one pulse per VIA cycle
    input  wire       res,          // RES pin, active high (MAME device_reset), sampled on ce
    input  wire       cs,           // chip select (CS1 & /CS2), sampled on ce
    input  wire       rw,           // 1 = read
    input  wire [3:0] rs,
    input  wire [7:0] din,
    output wire [7:0] dout,         // value a read of rs returns at this ce (combinational)
    output wire       irq_n,

    input  wire [7:0] pa_i,         // pin levels (MAME write_pa); output bits read back AND'ed with these
    output wire [7:0] pa_o,         // (ORA & DDRA) | ~DDRA (MAME output_pa value)
    output wire [7:0] pa_oe,        // DDRA
    input  wire [7:0] pb_i,
    output wire [7:0] pb_o,         // (ORB & DDRB) | ~DDRB, bit 7 = T1 output while ACR7 (MAME output_pb value)
    output wire [7:0] pb_oe,        // DDRB, bit 7 also while ACR7
    input  wire       ca1,
    input  wire       ca2_i,
    output wire       ca2_o,
    output wire       ca2_oe,       // PCR3
    input  wire       cb1_i,
    output wire       cb1_o,        // shift clock out (SR modes 1, 2, 4, 5, 6)
    output wire       cb1_oe,
    input  wire       cb2_i,
    output wire       cb2_o,
    output wire       cb2_oe        // SR modes 4-7, or SR mode 0 with PCR7
);

    // ---------------- ACR shift register mode decode (ACR[4:2]) ----------------
    function automatic sr_off(input [2:0] m); sr_off = (m == 3'd0); endfunction   // SR_DISABLED
    function automatic si_t2 (input [2:0] m); si_t2  = (m == 3'd1); endfunction
    function automatic si_o2 (input [2:0] m); si_o2  = (m == 3'd2); endfunction
    function automatic si_ext(input [2:0] m); si_ext = (m == 3'd3); endfunction
    function automatic so_rt (input [2:0] m); so_rt  = (m == 3'd4); endfunction   // SO_T2_RATE (free-run)
    function automatic so_t2 (input [2:0] m); so_t2  = (m == 3'd5); endfunction
    function automatic so_o2 (input [2:0] m); so_o2  = (m == 3'd6); endfunction
    function automatic so_ext(input [2:0] m); so_ext = (m == 3'd7); endfunction
    // T2 is 8-bit while it clocks the shift register (modes 1, 4, 5)
    function automatic t2_8b (input [2:0] m); t2_8b  = (m[1:0] == 2'b01) || (m == 3'd4); endfunction

    // ---------------- state (power-on values come from rst) ----------------
    reg  [7:0]  pcr, acr, sr, ora, orb, ddra, ddrb, lat_a, lat_b, t1ll, t1lh, t2ll, t2lh, in_a, in_b;
    reg  [6:0]  ier, ifr;
    reg         in_ca1, in_ca2, in_cb1, in_cb2;
    reg         out_ca2, out_cb1, out_cb2;
    reg         t1pb7;                  // T1 PB7 output level
    reg         t2act;                  // T2 armed for one interrupt (MAME m_t2_active)
    reg         sdone;                  // shift done (MAME m_shift_done)
    reg  [3:0]  scnt;                   // shift counter, 8 after an SR access (MAME m_shift_counter)
    reg         ca2p;                   // CA2 pulse ends next cycle (MAME m_ca2_timer)
    reg         sirq;                   // delayed SR IRQ next cycle (MAME m_shift_irq_timer)
    reg  [16:0] c1;                     // T1 count, this cycle
    reg  [16:0] t1tmr, t2tmr;           // T1 / T2 interrupt timers: ce cycles to the tick, 0 = never
    reg  [8:0]  shtmr;                  // shift clock timer
    reg  [15:0] c2f, pcnt;
    reg  [7:0]  hi8;
    reg  [8:0]  lo9;

    // T2CH write in an 8-bit T2 mode: interrupt after lo + hi * (T2LL + 2) + 2 cycles (MAME t2_underflow_delay);
    // t2p = T2LL + 2 is kept in a register (follows every T2LL change) so no adder sits before the multiplier
    reg  [8:0]  t2p;
    wire [16:0] t2mul = din * t2p;
    wire [16:0] t2dly8 = t2mul + {9'd0, t2ll} + 17'd2;
    wire [15:0] t2m2  = t2tmr[15:0] - 16'd2;   // T2 read while armed: MAME u16(remaining - 1)

    // ---------------- next state ----------------
    reg  [7:0]  n_pcr, n_acr, n_sr, n_ora, n_orb, n_ddra, n_ddrb, n_lat_a, n_lat_b, n_t1ll, n_t1lh, n_t2ll, n_t2lh;
    reg  [7:0]  n_in_a, n_in_b;
    reg  [6:0]  n_ier, n_ifr;
    reg         n_in_ca1, n_in_ca2, n_in_cb1, n_in_cb2, n_out_ca2, n_out_cb1, n_out_cb2;
    reg         n_t1pb7, n_t2act, n_sdone, n_ca2p, n_sirq;
    reg  [3:0]  n_scnt;
    reg  [16:0] n_c1, n_t1tmr, n_t2tmr;
    reg  [8:0]  n_shtmr;
    reg  [15:0] n_c2f, n_pcnt;
    reg  [7:0]  n_hi8;
    reg  [8:0]  n_lo9;

    reg  [7:0]  rdv;                    // read value
    reg  [15:0] c2now;                  // c2f after step 1
    reg  [15:0] t2v;                    // T2 read value (MAME get_counter2_value)
    reg  [7:0]  pa_in, pb_in;           // MAME input_pa / input_pb after step 1
    reg  [7:0]  pb_pin;                 // input_pb at the CB1 edge (step 3)
    reg  [16:0] c1cur;
    reg  [15:0] l1;
    reg         t1_anchor, t1_load, t2_load8, c2f_ld;
    reg  [15:0] c2f_val;
    reg  [3:0]  sdec;

    always @(*) begin
        n_pcr = pcr;   n_acr = acr;   n_sr = sr;       n_ora = ora;     n_orb = orb;
        n_ddra = ddra; n_ddrb = ddrb; n_lat_a = lat_a; n_lat_b = lat_b;
        n_t1ll = t1ll; n_t1lh = t1lh; n_t2ll = t2ll;   n_t2lh = t2lh;   n_in_a = in_a; n_in_b = in_b;
        n_ier = ier;   n_ifr = ifr;
        n_in_ca1 = in_ca1; n_in_ca2 = in_ca2; n_in_cb1 = in_cb1; n_in_cb2 = in_cb2;
        n_out_ca2 = out_ca2; n_out_cb1 = out_cb1; n_out_cb2 = out_cb2;
        n_t1pb7 = t1pb7; n_t2act = t2act; n_sdone = sdone; n_scnt = scnt;
        n_pcnt = pcnt; n_hi8 = hi8; n_lo9 = lo9; n_c1 = c1; n_c2f = c2f;
        t1_anchor = 1'b0; t1_load = 1'b0; t2_load8 = 1'b0; c2f_ld = 1'b0; c2f_val = 16'd0;
        sdec = 4'd0; c1cur = c1; l1 = 16'd0; pb_pin = 8'd0;

        // ======== 1. timers due this cycle ========
        n_t1tmr = (t1tmr != 17'd0) ? t1tmr - 17'd1 : 17'd0;
        n_t2tmr = (t2tmr != 17'd0) ? t2tmr - 17'd1 : 17'd0;
        n_shtmr = (shtmr != 9'd0)  ? shtmr - 9'd1  : 9'd0;
        n_ca2p  = 1'b0;
        n_sirq  = 1'b0;
        c2now   = c2f;

        if (ca2p) n_out_ca2 = 1'b1;                                         // ca2_tick

        if (t1tmr == 17'd1) begin                                           // t1_tick
            if (acr[7]) n_t1pb7 = ~t1pb7;
            if (acr[6]) n_t1tmr = {1'b0, t1lh, t1ll} + 17'd2;
            n_ifr[6] = 1'b1;
        end

        if (t2tmr == 17'd1) begin                                           // t2_tick
            n_t2act  = 1'b0;
            c2now    = 16'hFFFF;
            n_ifr[5] = 1'b1;
        end

        if (sirq) n_ifr[2] = 1'b1;                                          // shift_irq_tick

        if (shtmr == 9'd1) begin                                            // shift_tick
            if (!(sdone && !(so_rt(acr[4:2]) || si_ext(acr[4:2]) || so_ext(acr[4:2])))) begin
                n_out_cb1 = ~out_cb1;
                sdec = {1'b0, scnt[2:0] - 3'd1};
                if (so_rt(acr[4:2]) || so_t2(acr[4:2]) || so_o2(acr[4:2])) begin           // shift_out (clock = CB1 out)
                    if (!n_out_cb1) begin
                        n_out_cb2 = sr[7];
                        n_sr      = {sr[6:0], sr[7]};
                        n_scnt    = sdec;
                    end else if (!so_rt(acr[4:2]) && scnt == 4'd0) begin         // last rising edge (modes 5, 6)
                        n_sdone  = 1'b1;
                        n_ifr[2] = 1'b1;
                    end
                end else if (si_t2(acr[4:2]) || si_o2(acr[4:2])) begin                // shift_in (clock = CB1 out)
                    if (n_out_cb1) begin
                        n_sr   = {sr[6:0], in_cb2};
                        n_scnt = sdec;
                        if (sdec == 4'd0) begin
                            n_sdone = 1'b1;
                            n_sirq  = 1'b1;                                 // SR IRQ one cycle later
                        end
                    end
                end
            end
            if (so_rt(acr[4:2]) || so_t2(acr[4:2]) || si_t2(acr[4:2]))
                n_shtmr = {1'b0, t2ll} + 9'd2;
            else if ((si_o2(acr[4:2]) || so_o2(acr[4:2])) && !n_sdone)
                n_shtmr = 9'd1;
            else
                n_shtmr = 9'd0;
        end

        // ======== 2. read value, bus access ========
        pa_in = (ora | ~ddra) & in_a;
        pb_in = (in_b & ~ddrb) | (orb & ddrb);
        if (acr[7]) pb_in[7] = n_t1pb7;

        if (acr[5])         t2v = pcnt;
        else if (t2_8b(acr[4:2])) t2v = {hi8, lo9[7:0]};
        else if (n_t2act && t2tmr != 17'd0) t2v = t2m2;
        else                t2v = c2now;

        case (rs)
            4'd0:    rdv = acr[1] ? lat_b : pb_in;
            4'd1:    rdv = acr[0] ? lat_a : pa_in;
            4'd2:    rdv = ddrb;
            4'd3:    rdv = ddra;
            4'd4:    rdv = c1[7:0];
            4'd5:    rdv = c1[15:8];
            4'd6:    rdv = t1ll;
            4'd7:    rdv = t1lh;
            4'd8:    rdv = t2v[7:0];
            4'd9:    rdv = t2v[15:8];
            4'd10:   rdv = n_sr;
            4'd11:   rdv = acr;
            4'd12:   rdv = pcr;
            4'd13:   rdv = {|(ier & n_ifr), n_ifr};
            4'd14:   rdv = {1'b1, ier};
            default: rdv = acr[0] ? lat_a : pa_in;
        endcase

        if (cs && !res) begin
            if (rw) begin
                case (rs)
                    4'd0: begin                                             // IRB: clear CB1 (and CB2)
                        n_ifr[4] = 1'b0;
                        if (!(!pcr[7] && pcr[5])) n_ifr[3] = 1'b0;
                    end
                    4'd1: begin                                             // IRA: clear CA1 (and CA2), handshake
                        n_ifr[1] = 1'b0;
                        if (!(!pcr[3] && pcr[1])) n_ifr[0] = 1'b0;
                        if (n_out_ca2 && pcr[3:2] == 2'b10) n_out_ca2 = 1'b0;
                        if (pcr[3:1] == 3'b101) n_ca2p = 1'b1;
                    end
                    4'd4: n_ifr[6] = 1'b0;                                  // T1CL
                    4'd8: n_ifr[5] = 1'b0;                                  // T2CL
                    4'd10: begin                                            // SR
                        if (si_ext(acr[4:2]) || so_ext(acr[4:2]) || n_ifr[2] || (n_sdone && !sr_off(acr[4:2]))) begin
                            n_scnt  = 4'd8;
                            n_sdone = 1'b0;
                        end
                        n_ifr[2] = 1'b0;
                        if (si_o2(acr[4:2]) || so_o2(acr[4:2])) begin
                            if (n_shtmr == 9'd0) n_shtmr = 9'd2;
                        end else if (si_t2(acr[4:2]) || so_t2(acr[4:2])) begin
                            if (n_shtmr == 9'd0) n_shtmr = {1'b0, t2ll} + 9'd2;
                        end else if (!so_rt(acr[4:2]))
                            n_shtmr = 9'd0;
                    end
                    default: ;
                endcase
            end else begin
                case (rs)
                    4'd0: begin                                             // ORB
                        n_orb    = din;
                        n_ifr[4] = 1'b0;
                        if (!(!pcr[7] && pcr[5])) n_ifr[3] = 1'b0;
                        if (n_out_cb2 && pcr[7:6] == 2'b10) n_out_cb2 = 1'b0;   // handshake and "pulse" (MAME)
                    end
                    4'd1: begin                                             // ORA
                        n_ora    = din;
                        n_ifr[1] = 1'b0;
                        if (!(!pcr[3] && pcr[1])) n_ifr[0] = 1'b0;
                        if (n_out_ca2 && pcr[3:2] == 2'b10) n_out_ca2 = 1'b0;
                        if (pcr[3:1] == 3'b101) n_ca2p = 1'b1;
                    end
                    4'd2:  n_ddrb = din;
                    4'd3:  n_ddra = din;
                    4'd4, 4'd6: begin                                       // T1CL / T1LL
                        t1_anchor = 1'b1;
                        n_t1ll    = din;
                    end
                    4'd7: begin                                             // T1LH
                        t1_anchor = 1'b1;
                        n_t1lh    = din;
                        n_ifr[6]  = 1'b0;
                    end
                    4'd5: begin                                             // T1CH: load and start
                        n_t1lh   = din;
                        n_ifr[6] = 1'b0;
                        n_t1pb7  = ~acr[7];
                        t1_load  = 1'b1;
                        n_t1tmr  = {1'b0, din, t1ll} + 17'd2;
                    end
                    4'd8:  n_t2ll = din;                                    // T2CL (latch)
                    4'd9: begin                                             // T2CH: load and start
                        n_t2lh   = din;
                        n_pcnt   = {din, t2ll};
                        n_ifr[5] = 1'b0;
                        n_t2act  = 1'b1;
                        if (!acr[5]) begin
                            t2_load8 = 1'b1;
                            n_t2tmr  = t2_8b(acr[4:2]) ? t2dly8 : ({1'b0, din, t2ll} + 17'd2);
                        end else begin
                            n_t2tmr = 17'd0;
                            c2f_ld  = 1'b1;
                            c2f_val = 16'hFFFE;
                        end
                    end
                    4'd10: begin                                            // SR
                        n_sr     = din;
                        n_scnt   = 4'd8;
                        n_sdone  = sr_off(acr[4:2]);
                        n_ifr[2] = 1'b0;
                        if (so_o2(acr[4:2]) || si_o2(acr[4:2])) begin
                            if (n_shtmr == 9'd0) n_shtmr = 9'd2;
                        end else if (so_rt(acr[4:2]) || so_t2(acr[4:2]) || si_t2(acr[4:2])) begin
                            if (n_shtmr == 9'd0) n_shtmr = {1'b0, t2ll} + 9'd2;
                        end else
                            n_shtmr = 9'd0;
                    end
                    4'd11: begin                                            // ACR
                        if (!acr[0] && din[0]) n_lat_a = pa_in;
                        if (!acr[1] && din[1]) n_lat_b = pb_in;
                        n_acr = din;
                        if (sr_off(din[4:2]) || si_ext(din[4:2]) || so_ext(din[4:2])) begin
                            n_shtmr = 9'd0;
                            if (sr_off(din[4:2])) n_out_cb1 = 1'b1;
                        end else if ((so_rt(din[4:2]) || so_t2(din[4:2]) || si_t2(din[4:2])) && n_shtmr == 9'd0)
                            n_shtmr = {1'b0, t2v[7:0]} + 9'd3;
                        if (din[5] != acr[5]) begin
                            if (din[5]) begin
                                n_pcnt  = t2v - 16'd1;
                                n_t2tmr = 17'd0;
                            end else if (n_t2act)
                                n_t2tmr = {1'b0, t2v} + 17'd2;
                            else begin
                                c2f_ld  = 1'b1;
                                c2f_val = t2v;
                            end
                        end
                        if (si_t2(din[4:2]) || si_o2(din[4:2]) || si_ext(din[4:2])) n_out_cb2 = 1'b1;
                    end
                    4'd12: begin                                            // PCR
                        n_pcr = din;
                        if (din[3:2] == 2'b11) n_out_ca2 = din[1];
                        if (din[7:6] == 2'b11) n_out_cb2 = din[5];
                    end
                    4'd13: n_ifr = n_ifr & ~din[6:0];                       // IFR
                    4'd14: n_ier = din[7] ? (ier | din[6:0]) : (ier & ~din[6:0]);   // IER
                    default: n_ora = din;                                   // ORA, no handshake
                endcase
            end
        end

        // T1 count for the next cycle (MAME re-anchors on latch writes: a $FFFF count becomes the post-0 state)
        l1 = {n_t1lh, n_t1ll};
        if (t1_anchor && c1[15:0] == 16'hFFFF) c1cur = 17'h1FFFF;
        if (t1_load)                n_c1 = (l1 == 16'hFFFF) ? 17'h1FFFF : {1'b0, l1};
        else if (c1cur == 17'h1FFFF) n_c1 = {1'b0, l1};
        else                        n_c1 = c1cur - 17'd1;

        // T2 free count, T2 8-bit count for the next cycle
        n_c2f = c2f_ld ? c2f_val : c2now - 16'd1;
        if (t2_load8) begin
            n_hi8 = din;
            n_lo9 = {1'b0, t2ll};
        end else if (lo9 == 9'h1FF)
            n_lo9 = {1'b0, n_t2ll};
        else if (lo9 == 9'd0) begin
            n_lo9 = 9'h1FF;
            n_hi8 = hi8 - 8'd1;
        end else
            n_lo9 = lo9 - 9'd1;

        // ======== 3. pins: PA, PB, CA2, CB2, CA1, CB1 ========
        n_in_a = pa_i;
        if (in_b[6] && !pb_i[6] && n_acr[5]) begin                         // PB6 falling: count T2
            if (n_pcnt == 16'd0 && n_t2act) begin
                n_t2act  = 1'b0;
                n_ifr[5] = 1'b1;
            end
            n_pcnt = n_pcnt - 16'd1;
        end
        n_in_b = pb_i;

        if (ca2_i != in_ca2) begin
            n_in_ca2 = ca2_i;
            if (!n_pcr[3] && (ca2_i ? (n_pcr[3:2] == 2'b01) : (n_pcr[3:2] == 2'b00))) n_ifr[0] = 1'b1;
        end
        if (cb2_i != in_cb2) begin
            n_in_cb2 = cb2_i;
            if (!n_pcr[7] && (cb2_i ? (n_pcr[7:6] == 2'b01) : (n_pcr[7:6] == 2'b00))) n_ifr[3] = 1'b1;
        end

        if (ca1 != in_ca1) begin
            n_in_ca1 = ca1;
            if (ca1 == n_pcr[0]) begin
                if (n_acr[0]) n_lat_a = (n_ora | ~n_ddra) & pa_i;
                n_ifr[1] = 1'b1;
                if (!n_out_ca2 && n_pcr[3:2] == 2'b10) n_out_ca2 = 1'b1;
            end
        end

        if (cb1_i != in_cb1) begin
            n_in_cb1 = cb1_i;
            if (cb1_i == n_pcr[4]) begin
                pb_pin = (pb_i & ~n_ddrb) | (n_orb & n_ddrb);
                if (n_acr[7]) pb_pin[7] = n_t1pb7;
                if (n_acr[1]) n_lat_b = pb_pin;
                n_ifr[4] = 1'b1;
                if (!n_out_cb2 && n_pcr[7:6] == 2'b10) n_out_cb2 = 1'b1;
            end
            sdec = {1'b0, n_scnt[2:0] - 3'd1};
            if (so_ext(n_acr[4:2])) begin                                        // shift_out on the falling edge
                if (!cb1_i) begin
                    n_out_cb2 = n_sr[7];
                    n_sr      = {n_sr[6:0], n_sr[7]};
                    n_scnt    = sdec;
                    if (sdec == 4'd0) begin
                        n_sdone  = 1'b1;
                        n_ifr[2] = 1'b1;
                    end
                end
            end else if (si_ext(n_acr[4:2]) || sr_off(n_acr[4:2])) begin              // shift_in on the rising edge
                if (cb1_i) begin
                    n_sr   = {n_sr[6:0], n_in_cb2};
                    n_scnt = sdec;
                    if (sdec == 4'd0 && !sr_off(n_acr[4:2])) begin
                        n_sdone  = 1'b1;
                        n_ifr[2] = 1'b1;
                    end
                end
            end
        end

        // ======== 4. RES (MAME device_reset) ========
        if (res) begin
            n_ora = 8'h00;  n_ddra = 8'h00; n_lat_a = 8'h00; n_out_ca2 = 1'b1;
            n_orb = 8'h00;  n_ddrb = 8'h00; n_lat_b = 8'h00; n_out_cb1 = 1'b1; n_out_cb2 = 1'b1;
            n_pcr = 8'h00;  n_acr = 8'h00;  n_ier = 7'h00;   n_ifr = 7'h00;
            n_t1pb7 = 1'b1; n_t2act = 1'b0; n_sdone = 1'b1;
            n_t1tmr = 17'd0; n_t2tmr = 17'd0; n_shtmr = 9'd0; n_ca2p = 1'b0; n_sirq = 1'b0;
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            pcr <= 8'h00;  acr <= 8'h00;  sr <= 8'h00;    ora <= 8'h00;   orb <= 8'h00;
            ddra <= 8'h00; ddrb <= 8'h00; lat_a <= 8'h00; lat_b <= 8'h00;
            t1ll <= 8'hF3; t1lh <= 8'hB5; t2ll <= 8'hFF;  t2lh <= 8'hFF;   // MAME device_start
            in_a <= pa_i;  in_b <= pb_i;
            in_ca1 <= ca1; in_ca2 <= ca2_i; in_cb1 <= cb1_i; in_cb2 <= cb2_i;
            ier <= 7'h00;  ifr <= 7'h00;
            out_ca2 <= 1'b1; out_cb1 <= 1'b1; out_cb2 <= 1'b1;
            t1pb7 <= 1'b1; t2act <= 1'b0; sdone <= 1'b1; scnt <= 4'd0; ca2p <= 1'b0; sirq <= 1'b0;
            c1 <= 17'd0;   t1tmr <= 17'd0; t2tmr <= 17'd0; shtmr <= 9'd0;
            c2f <= 16'hFFFE; pcnt <= 16'hFFFF; hi8 <= 8'hFF; lo9 <= 9'h0FF;
            t2p <= 9'd257;
        end else if (ce) begin
            pcr <= n_pcr;   acr <= n_acr;   sr <= n_sr;       ora <= n_ora;     orb <= n_orb;
            ddra <= n_ddra; ddrb <= n_ddrb; lat_a <= n_lat_a; lat_b <= n_lat_b;
            t1ll <= n_t1ll; t1lh <= n_t1lh; t2ll <= n_t2ll;   t2lh <= n_t2lh;
            in_a <= n_in_a; in_b <= n_in_b;
            in_ca1 <= n_in_ca1; in_ca2 <= n_in_ca2; in_cb1 <= n_in_cb1; in_cb2 <= n_in_cb2;
            ier <= n_ier;   ifr <= n_ifr;
            out_ca2 <= n_out_ca2; out_cb1 <= n_out_cb1; out_cb2 <= n_out_cb2;
            t1pb7 <= n_t1pb7; t2act <= n_t2act; sdone <= n_sdone; scnt <= n_scnt; ca2p <= n_ca2p; sirq <= n_sirq;
            c1 <= n_c1;     t1tmr <= n_t1tmr; t2tmr <= n_t2tmr; shtmr <= n_shtmr;
            c2f <= n_c2f;   pcnt <= n_pcnt;   hi8 <= n_hi8;     lo9 <= n_lo9;
            t2p <= {1'b0, n_t2ll} + 9'd2;
        end
    end

    wire [7:0] pb_drv = (orb & ddrb) | ~ddrb;

    assign dout   = rdv;
    assign irq_n  = ~|(ier & ifr);
    assign pa_o   = (ora & ddra) | ~ddra;
    assign pa_oe  = ddra;
    assign pb_o   = {acr[7] ? t1pb7 : pb_drv[7], pb_drv[6:0]};
    assign pb_oe  = {ddrb[7] | acr[7], ddrb[6:0]};
    assign ca2_o  = out_ca2;
    assign ca2_oe = pcr[3];
    assign cb1_o  = out_cb1;
    assign cb1_oe = si_t2(acr[4:2]) || si_o2(acr[4:2]) || so_rt(acr[4:2]) || so_t2(acr[4:2]) || so_o2(acr[4:2]);
    assign cb2_o  = out_cb2;
    assign cb2_oe = acr[4] || (sr_off(acr[4:2]) && pcr[7]);

endmodule
`default_nettype wire
