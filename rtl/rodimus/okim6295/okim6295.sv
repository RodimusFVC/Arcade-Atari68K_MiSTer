//============================================================================
//
//  okim6295.sv -- OKI MSM6295 4-voice ADPCM sample player
//  Copyright (C) 2026 Rodimus
//
//  Port of MAME src/devices/sound/okim6295.cpp (license:BSD-3-Clause, copyright-holders: Mirko Buffoni, Aaron Giles)
//  and src/devices/sound/okiadpcm.cpp (license:BSD-3-Clause, copyright-holders: Andrew Gardner, Aaron Giles).
//
//  MAME applies a command the instant it is written and makes every voice's sample at each stream tick (chip clock
//  / 132 or / 165). Here every voice reset, write and tick goes into one event queue in arrival order (in one clock:
//  voice reset, write, tick), and a sequencer applies the events one at a time with MAME's rules, fetching ROM
//  bytes through a request port of any latency. So each sample is MAME's sample for that tick; the status byte is
//  MAME's whenever the chip is idle and lags the queue by the ROM fetch time otherwise.
//
//  Redistribution and use in source and synthesized forms, with or without modification, are permitted provided
//  that the above copyright notice is retained (BSD-3-Clause, see LICENSE). THIS SOFTWARE IS PROVIDED "AS IS".
//
//============================================================================

module okim6295
(
    input  wire               clk,
    input  wire               reset,      // power-on state: voices off, no command pending, queue empty
    input  wire               cen,        // the chip clock: one pulse per MSM6295 clock
    input  wire               pin7,       // SS pin: 1 = a sample every 132 chip clocks, 0 = every 165
    input  wire               vrst,       // 1-clk strobe: MAME device_reset (voices stop; a pending command stays)
    input  wire               wr,         // 1-clk strobe: write din to the command register
    input  wire         [7:0] din,
    output wire         [7:0] dout,       // status: 0xF0 | voice n playing in bit n
    output wire               idle,       // nothing queued or in progress: dout is MAME's status for now
    output reg         [17:0] rom_addr,
    output reg                rom_rd,     // level: rom_addr is valid, waiting for rom_ok
    input  wire         [7:0] rom_data,
    input  wire               rom_ok,     // rom_data is the byte at rom_addr (any number of clocks after rom_rd)
    output reg  signed [19:0] sample,     // sum over the voices of signal x volume step (MAME's output = sample / 65536)
    output reg                sample_ce   // 1-clk pulse: sample holds a new value
);

// ---------------------------------------------------------------- tables
// step size floor(16 x 1.1^n), n = 0..48 (oki_adpcm_state::compute_tables)
function automatic [10:0] stepval(input [5:0] s);
    case (s)
        6'd0: stepval = 11'd16;
        6'd1: stepval = 11'd17;
        6'd2: stepval = 11'd19;
        6'd3: stepval = 11'd21;
        6'd4: stepval = 11'd23;
        6'd5: stepval = 11'd25;
        6'd6: stepval = 11'd28;
        6'd7: stepval = 11'd31;
        6'd8: stepval = 11'd34;
        6'd9: stepval = 11'd37;
        6'd10: stepval = 11'd41;
        6'd11: stepval = 11'd45;
        6'd12: stepval = 11'd50;
        6'd13: stepval = 11'd55;
        6'd14: stepval = 11'd60;
        6'd15: stepval = 11'd66;
        6'd16: stepval = 11'd73;
        6'd17: stepval = 11'd80;
        6'd18: stepval = 11'd88;
        6'd19: stepval = 11'd97;
        6'd20: stepval = 11'd107;
        6'd21: stepval = 11'd118;
        6'd22: stepval = 11'd130;
        6'd23: stepval = 11'd143;
        6'd24: stepval = 11'd157;
        6'd25: stepval = 11'd173;
        6'd26: stepval = 11'd190;
        6'd27: stepval = 11'd209;
        6'd28: stepval = 11'd230;
        6'd29: stepval = 11'd253;
        6'd30: stepval = 11'd279;
        6'd31: stepval = 11'd307;
        6'd32: stepval = 11'd337;
        6'd33: stepval = 11'd371;
        6'd34: stepval = 11'd408;
        6'd35: stepval = 11'd449;
        6'd36: stepval = 11'd494;
        6'd37: stepval = 11'd544;
        6'd38: stepval = 11'd598;
        6'd39: stepval = 11'd658;
        6'd40: stepval = 11'd724;
        6'd41: stepval = 11'd796;
        6'd42: stepval = 11'd876;
        6'd43: stepval = 11'd963;
        6'd44: stepval = 11'd1060;
        6'd45: stepval = 11'd1166;
        6'd46: stepval = 11'd1282;
        6'd47: stepval = 11'd1411;
        default: stepval = 11'd1552;      // 48
    endcase
endfunction

// difference for a nibble: sign x (step x b2 + step/2 x b1 + step/4 x b0 + step/8) (compute_tables, nbl2bit)
function automatic signed [12:0] diffval(input [5:0] s, input [3:0] n);
    reg [10:0] v;
    reg [11:0] d;
    begin
        v = stepval(s);
        d = (n[2] ? {1'b0, v} : 12'd0) + (n[1] ? {2'b00, v[10:1]} : 12'd0) + (n[0] ? {3'b000, v[10:2]} : 12'd0) +
            {4'b0000, v[10:3]};
        diffval = n[3] ? -$signed({1'b0, d}) : $signed({1'b0, d});
    end
endfunction

// step index change for a nibble (s_index_shift: -1, -1, -1, -1, 2, 4, 6, 8)
function automatic signed [4:0] shiftval(input [2:0] n);
    case (n)
        3'd4:    shiftval = 5'sd2;
        3'd5:    shiftval = 5'sd4;
        3'd6:    shiftval = 5'sd6;
        3'd7:    shiftval = 5'sd8;
        default: shiftval = -5'sd1;
    endcase
endfunction

// volume steps out of 32 (s_volume_table: 0x20, 0x16, 0x10, 0x0b, 0x08, 0x06, 0x04, 0x03, 0x02, then silence)
function automatic [5:0] volstep(input [3:0] i);
    case (i)
        4'd0:    volstep = 6'd32;
        4'd1:    volstep = 6'd22;
        4'd2:    volstep = 6'd16;
        4'd3:    volstep = 6'd11;
        4'd4:    volstep = 6'd8;
        4'd5:    volstep = 6'd6;
        4'd6:    volstep = 6'd4;
        4'd7:    volstep = 6'd3;
        4'd8:    volstep = 6'd2;
        default: volstep = 6'd0;
    endcase
endfunction

// ---------------------------------------------------------------- sample clock and event queue
// queue entry: {voice reset, tick, write byte}
reg   [7:0] div;
wire  [7:0] div_end = pin7 ? 8'd131 : 8'd164;
wire        tick    = cen && div >= div_end;

reg   [9:0] q_d [0:7];
reg   [2:0] q_wp, q_rp;
reg   [3:0] q_n;
wire  [3:0] q_room = 4'd8 - q_n;
// events this clock, in order: voice reset, write, tick (a full queue drops what does not fit)
wire  [1:0] q_nev  = {1'b0, vrst} + {1'b0, wr} + {1'b0, tick};
wire  [1:0] q_push = {2'b00, q_nev} > q_room ? q_room[1:0] : q_nev;
wire  [9:0] q_wrd  = {2'b00, din};
wire  [9:0] q_ev0  = vrst ? 10'h200 : wr ? q_wrd : 10'h100;       // first event
wire  [9:0] q_ev1  = vrst && wr ? q_wrd : 10'h100;                 // second (if any)

// ---------------------------------------------------------------- voices
reg   [3:0] playing;
reg  [17:0] v_base [0:3];                                         // m_base_offset
reg  [19:0] v_idx  [0:3];                                         // m_sample (nibble index)
reg  [19:0] v_cnt  [0:3];                                         // m_count = 2 x (stop - start + 1)
reg  signed [11:0] v_sig [0:3];                                   // ADPCM m_signal
reg   [5:0] v_stp  [0:3];                                         // ADPCM m_step
reg   [5:0] v_vol  [0:3];                                         // volume step

// ---------------------------------------------------------------- sequencer
localparam [3:0] S_IDLE = 4'd0, S_EV = 4'd1, S_LA = 4'd2, S_LW = 4'd3, S_LS = 4'd4, S_VA = 4'd5, S_VW = 4'd6,
                 S_VD = 4'd7, S_VN = 4'd8;
reg   [3:0] st;
reg   [9:0] ev;
reg         cmd_pend;                                             // m_command != -1
reg   [6:0] cmd;
reg   [3:0] smask;                                                // voices to start (were stopped at the write)
reg   [5:0] svol;
reg   [2:0] k;                                                    // phrase table byte
reg   [1:0] lb0, lb3;                                             // start / stop bits 17-16 (& 0x3ffff)
reg   [7:0] lb1, lb2, lb4;
reg  [17:0] lstart, lstop;
reg         lok;                                                  // start < stop
reg   [1:0] v;
reg   [3:0] nib;
reg  signed [19:0] acc;
wire        q_pop = st == S_IDLE && q_n != 4'd0;                  // the sequencer takes the oldest event

wire [17:0] p_start = {lb0, lb1, lb2};
wire [17:0] p_stop  = {lb3, lb4, rom_data};                       // with the last byte as it lands
wire signed [12:0] n_diff = diffval(v_stp[v], nib);
wire signed [13:0] n_sum  = {{2{v_sig[v][11]}}, v_sig[v]} + {n_diff[12], n_diff};
wire signed [11:0] n_sig  = n_sum > 14'sd2047 ? 12'sd2047 : n_sum < -14'sd2048 ? -12'sd2048 : n_sum[11:0];
wire signed  [4:0] n_shift = shiftval(nib[2:0]);
wire signed  [6:0] n_stps = {1'b0, v_stp[v]} + {{2{n_shift[4]}}, n_shift};
wire  [5:0] n_stp  = n_stps < 7'sd0 ? 6'd0 : n_stps > 7'sd48 ? 6'd48 : n_stps[5:0];
wire signed [18:0] n_out = n_sig * $signed({1'b0, v_vol[v]});
wire [19:0] n_idx  = v_idx[v] + 20'd1;

assign dout = {4'hF, playing};
assign idle = q_n == 4'd0 && st == S_IDLE;

always @(posedge clk) begin
    sample_ce <= 1'b0;
    if (reset) begin
        div      <= 8'd0;
        q_wp     <= 3'd0;
        q_rp     <= 3'd0;
        q_n      <= 4'd0;
        st       <= S_IDLE;
        playing  <= 4'd0;
        cmd_pend <= 1'b0;
        rom_rd   <= 1'b0;
        sample   <= 20'sd0;
    end
    else begin
        // sample clock
        if (cen) div <= tick ? 8'd0 : div + 8'd1;

        // event queue
        if (q_push != 2'd0) q_d[q_wp] <= q_ev0;
        if (q_push[1])      q_d[q_wp + 3'd1] <= q_ev1;
        if (q_push == 2'd3) q_d[q_wp + 3'd2] <= 10'h100;
        q_wp <= q_wp + {1'b0, q_push};
        q_n  <= q_n + {2'b00, q_push} - {3'd0, q_pop};
        if (q_pop) q_rp <= q_rp + 3'd1;

        case (st)
            S_IDLE:
                if (q_pop) begin
                    ev <= q_d[q_rp];
                    st <= S_EV;
                end
            S_EV:
                if (ev[9]) begin                                  // voice reset (device_reset): voices off
                    playing <= 4'd0;
                    st      <= S_IDLE;
                end
                else if (ev[8]) begin                             // tick: one sample of every voice
                    v   <= 2'd0;
                    acc <= 20'sd0;
                    st  <= S_VA;
                end
                else if (cmd_pend) begin                          // second byte: voices (7-4) and volume (3-0)
                    cmd_pend <= 1'b0;
                    smask    <= ev[7:4] & ~playing;
                    svol     <= volstep(ev[3:0]);
                    k        <= 3'd0;
                    st       <= (ev[7:4] & ~playing) != 4'd0 ? S_LA : S_IDLE;
                end
                else if (ev[7]) begin                             // first byte: phrase number
                    cmd      <= ev[6:0];
                    cmd_pend <= 1'b1;
                    st       <= S_IDLE;
                end
                else begin                                        // stop the voices in bits 6-3
                    playing  <= playing & ~ev[6:3];
                    st       <= S_IDLE;
                end
            // phrase table: start (bytes 0-2) and stop (3-5), 18 bits each, at phrase x 8
            S_LA: begin
                rom_addr <= {8'd0, cmd, k};
                rom_rd   <= 1'b1;
                st       <= S_LW;
            end
            S_LW:
                if (rom_ok) begin
                    rom_rd <= 1'b0;
                    case (k)
                        3'd0: lb0 <= rom_data[1:0];
                        3'd1: lb1 <= rom_data;
                        3'd2: lb2 <= rom_data;
                        3'd3: lb3 <= rom_data[1:0];
                        3'd4: lb4 <= rom_data;
                        default: ;
                    endcase
                    if (k == 3'd5) begin
                        lstart <= p_start;
                        lstop  <= p_stop;
                        lok    <= p_start < p_stop;
                        v      <= 2'd0;
                        st     <= S_LS;
                    end
                    else begin
                        k  <= k + 3'd1;
                        st <= S_LA;
                    end
                end
            S_LS: begin                                           // set up each voice of the mask (invalid: none)
                if (lok && smask[v]) begin
                    playing[v] <= 1'b1;
                    v_base[v]  <= lstart;
                    v_idx[v]   <= 20'd0;
                    v_cnt[v]   <= {1'b0, lstop - lstart, 1'b0} + 20'd2;
                    v_sig[v]   <= 12'sd0;
                    v_stp[v]   <= 6'd0;
                    v_vol[v]   <= svol;
                end
                v <= v + 2'd1;
                if (v == 2'd3) st <= S_IDLE;
            end
            // tick: per voice, fetch the byte of nibble m_sample (high nibble first), decode, add signal x volume
            S_VA:
                if (playing[v]) begin
                    rom_addr <= v_base[v] + v_idx[v][18:1];
                    rom_rd   <= 1'b1;
                    st       <= S_VW;
                end
                else st <= S_VN;
            S_VW:
                if (rom_ok) begin
                    rom_rd <= 1'b0;
                    nib    <= v_idx[v][0] ? rom_data[3:0] : rom_data[7:4];
                    st     <= S_VD;
                end
            S_VD: begin
                v_sig[v] <= n_sig;
                v_stp[v] <= n_stp;
                acc      <= acc + {n_out[18], n_out};
                v_idx[v] <= n_idx;
                if (n_idx >= v_cnt[v]) playing[v] <= 1'b0;
                st       <= S_VN;
            end
            S_VN:
                if (v == 2'd3) begin
                    sample    <= acc;
                    sample_ce <= 1'b1;
                    st        <= S_IDLE;
                end
                else begin
                    v  <= v + 2'd1;
                    st <= S_VA;
                end
            default: st <= S_IDLE;
        endcase
    end
end

endmodule
