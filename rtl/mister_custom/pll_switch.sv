//============================================================================
//
//  pll_switch.sv - per-board core clock: reprograms the core PLL through sys/pll_cfg after an MRA load
//  Copyright (C) 2026 Rodimus
//
//  For a core whose boards run from different crystals. The core PLL (rtl/pll/pll_0002.v) must be Reconfigurable +
//  fractional (structure of sys/pll_hdmi/pll_hdmi_0002.v) and compiled at clock set 0, the FASTEST set, so STA covers
//  every other set. tools/pllcalc.py prints M_REG / C_REG / K_REG and the pll_0002.v values from the frequencies.
//
//  When the load is quiet (busy low for QUIET clocks) and the wanted set differs from the running one: hold the game
//  in reset, write mode / M / N / C0 / charge pump / bandwidth / K, start, wait for lock and SETTLE, release reset.
//  CLK_SYS keeps running through the relock, as sys does with the HDMI PLL. Do not put a clock gate on CLK_SYS: a
//  cyclonev_clkena there hard-locked the MiSTer at core load. Register values and order as Main_MiSTer video.cpp
//  setPLL(): Fout = 50 MHz x (M + K / 2^32) / C, N bypassed, charge pump 2, bandwidth 7.
//
//  Top level: pll (outclk_0 = CLK_SYS, reconfig_to/from_pll) <-> sys pll_cfg (mgmt_clk = CLK_50M, mgmt_reset 0:
//  it resets itself) <-> pll_switch on CLK_50M; reset |= hold; busy_in = ioctl_download | status[0].
//
//  Redistribution and use in source and synthesized forms, with or without modification, are permitted
//  provided that the above copyright notice is retained. THIS SOFTWARE IS PROVIDED "AS IS" WITHOUT WARRANTY.
//
//============================================================================

module pll_switch #(
    parameter int              QUIET = 1750000,   // CLK_50M clocks of quiet load before a switch (35 ms)
    parameter bit [3:0][31:0]  M_REG = '0,        // per set {set3, set2, set1, set0}: pll_cfg address 4 (M counter)
    parameter bit [3:0][31:0]  C_REG = '0,        // address 5 (C0 counter)
    parameter bit [3:0][31:0]  K_REG = '0         // address 7 (fractional K)
)
(
    input             clk,               // CLK_50M: pll_cfg's mgmt clock, never the switched clock

    input       [1:0] sel_in,            // wanted clock set (CLK_SYS domain, stable long before the load is quiet)
    input             busy_in,           // ioctl_download | status[0] (any domain)
    input             locked_in,         // PLL locked (async)

    output reg        hold = 1'b0,       // game reset while switching (async to CLK_SYS)

    output reg        mgmt_write     = 1'b0,
    output reg  [5:0] mgmt_address   = 6'd0,
    output reg [31:0] mgmt_writedata = 32'd0,
    input             mgmt_waitrequest
);

reg [1:0] sel_s1 = 2'd0, sel_s2 = 2'd0;
reg [1:0] busy_s = 2'b11, lock_s = 2'b00;
always @(posedge clk) begin
    sel_s1 <= sel_in;
    sel_s2 <= sel_s1;
    busy_s <= {busy_s[0], busy_in};
    lock_s <= {lock_s[0], locked_in};
end

reg [20:0] quiet = 21'd0;
always @(posedge clk) quiet <= busy_s[1] ? 21'd0 : (quiet == QUIET[20:0]) ? quiet : quiet + 21'd1;

localparam S_IDLE = 3'd0, S_HOLD = 3'd1, S_WRITE = 3'd2, S_START = 3'd3, S_LOCK = 3'd4, S_SETTLE = 3'd5,
           S_RUN = 3'd6;

reg  [2:0] state = S_IDLE;
reg  [1:0] cur = 2'd0, nxt = 2'd0;   // power-up = the compiled set 0
reg  [2:0] wi = 3'd0;
reg [16:0] t = 17'd0;

always @(posedge clk) begin
    t <= t + 17'd1;
    case (state)
        S_IDLE:
            if (quiet == QUIET[20:0] && sel_s2 != cur) begin
                nxt <= sel_s2; hold <= 1'b1; t <= 17'd0; state <= S_HOLD;
            end
        S_HOLD:                                   // reset reaches the CLK_SYS logic first
            if (&t[7:0]) begin wi <= 3'd0; state <= S_WRITE; end
        S_WRITE:
            if (!mgmt_write) begin
                mgmt_write <= 1'b1;
                case (wi)
                    3'd0: begin mgmt_address <= 6'd0; mgmt_writedata <= 32'd0;        end // waitrequest mode
                    3'd1: begin mgmt_address <= 6'd4; mgmt_writedata <= M_REG[nxt];    end // M
                    3'd2: begin mgmt_address <= 6'd3; mgmt_writedata <= 32'h0001_0000; end // N bypass
                    3'd3: begin mgmt_address <= 6'd5; mgmt_writedata <= C_REG[nxt];    end // C0
                    3'd4: begin mgmt_address <= 6'd9; mgmt_writedata <= 32'd2;         end // charge pump
                    3'd5: begin mgmt_address <= 6'd8; mgmt_writedata <= 32'd7;         end // bandwidth
                    default: begin mgmt_address <= 6'd7; mgmt_writedata <= K_REG[nxt]; end // K
                endcase
            end else if (!mgmt_waitrequest) begin
                mgmt_write <= 1'b0;
                if (wi == 3'd6) state <= S_START; else wi <= wi + 3'd1;
            end
        S_START:
            if (!mgmt_write) begin
                mgmt_write <= 1'b1; mgmt_address <= 6'd2; mgmt_writedata <= 32'd0;
            end else if (!mgmt_waitrequest) begin
                mgmt_write <= 1'b0; t <= 17'd0; state <= S_LOCK;
            end
        S_LOCK:                                   // waitrequest is not valid for ~16 clocks after start
            if (t[5] && !mgmt_waitrequest && lock_s[1]) begin t <= 17'd0; state <= S_SETTLE; end
        S_SETTLE:                                 // 1.3 ms of lock before the game runs again
            if (&t[15:0]) begin t <= 17'd0; state <= S_RUN; end
        default:                                  // S_RUN
            if (&t[7:0]) begin hold <= 1'b0; cur <= nxt; state <= S_IDLE; end
    endcase
end

endmodule
