//============================================================================
//  adc0808.sv -- ADC0808 / ADC0809 8-bit A/D converter with 8-channel multiplexer
//  SPDX-License-Identifier: BSD-3-Clause
//  Copyright (C) 2026 Rodimus
//  Port of MAME src/devices/machine/adc0808.cpp (license:BSD-3-Clause, copyright-holders: Dirk Best).
//
//  MAME's cycle timer runs in ADC clocks from the moment of each event; here it is a countdown in fabric clocks,
//  DIV fabric clocks per ADC clock: "one ADC clock from now" = DIV, the conversion = 64 x DIV, "never" = 0.
//  A start rising edge -> START; 1 ADC clock -> READY; 1 ADC clock -> RUNNING (sar = input, EOC low);
//  64 ADC clocks -> IDLE (sar = input again = the result, EOC high, EOC flip-flop set). A start falling edge
//  re-arms the timer to one ADC clock in any state (MAME: also cuts a running conversion short). A read clears
//  the EOC flip-flop. The ADC0808 and ADC0809 behave the same here (they differ only in accuracy).
//
//  Per fabric clock, in this order (verify/adc_ref.h does the same): timer step (update_state at expiry),
//  rd (data_r), start level (start_w), ale (address_w), aos (address_offset_start_w: start_w(1), address_w,
//  start_w(0) in the same clock; also MAME's address_data_start_w with the address from the data bus).
//  reset = MAME device_start (the device has no device_reset): IDLE, start 0, address 0, sar 0xFF, EOC 1.
//  Unconnected channels read 0xFF in MAME: tie their vin bytes to 8'hFF.
//============================================================================
`default_nettype none

module adc0808 #(
    parameter int DIV = 48                     // fabric clocks per ADC clock, 1-1023
)(
    input  wire        clk,
    input  wire        reset,                  // active-high (power-on state)
    input  wire        start,                  // START pin, level
    input  wire        ale,                    // 1-clk strobe: latch addr (address_w)
    input  wire        aos,                    // 1-clk strobe: start + latch addr + end start (address_offset_start_w)
    input  wire        rd,                     // 1-clk strobe: data read (data_r: clears the EOC flip-flop)
    input  wire  [2:0] addr,
    input  wire [63:0] vin,                    // channel n = vin[8n +: 8]
    output wire  [7:0] dout,                   // SAR register (data_r value)
    output wire        eoc,
    output wire        eoc_ff                  // EOC flip-flop (MAME eoc_ff callback): set at conversion end, read clears
);

    localparam [1:0]  S_IDLE = 2'd0, S_START = 2'd1, S_READY = 2'd2, S_RUN = 2'd3;   // MAME enum order
    localparam int    T64I = 64 * DIV;
    localparam [15:0] T1   = DIV[15:0];
    localparam [15:0] T64  = T64I[15:0];

    // state (power-on values come from reset: hold it at power-up)
    reg  [1:0]  st;
    reg         m_start;
    reg  [2:0]  adr;
    reg  [7:0]  sar;
    reg         eoc_r;
    reg         eff;
    reg  [15:0] t;                             // 0 = timer off ("never")

    wire [7:0] vsel = vin[{adr, 3'b000} +: 8];  // m_in_cb[m_address], current address

    reg  [1:0]  n_st;
    reg         n_start;
    reg  [2:0]  n_adr;
    reg  [7:0]  n_sar;
    reg         n_eoc, n_eff;
    reg  [15:0] n_t;

    always @(*) begin
        n_st    = st;
        n_start = m_start;
        n_adr   = adr;
        n_sar   = sar;
        n_eoc   = eoc_r;
        n_eff   = eff;
        n_t     = t;

        // 1. timer: update_state when the countdown reaches 0
        if (t != 16'd0) begin
            n_t = t - 16'd1;
            if (t == 16'd1) begin
                case (st)
                    S_IDLE:  n_t = 16'd0;
                    S_READY: begin n_st = S_RUN;  n_sar = vsel; n_eoc = 1'b0; n_t = T64; end
                    S_START: begin n_st = S_READY; n_t = T1; end
                    default: begin n_st = S_IDLE; n_sar = vsel; n_eoc = 1'b1; n_eff = 1'b1; n_t = 16'd0; end
                endcase
            end
        end

        // 2. data_r
        if (rd) n_eff = 1'b0;

        // 3. start_w(start)
        if (start != n_start) begin
            if (start) n_st = S_START;
            n_t     = T1;
            n_start = start;
        end

        // 4. address_w(addr)
        if (ale) n_adr = addr;

        // 5. address_offset_start_w(addr): start_w(1) (no-op when already high), address_w, start_w(0)
        if (aos) begin
            if (!n_start) n_st = S_START;
            n_adr   = addr;
            n_t     = T1;
            n_start = 1'b0;
        end
    end

    always @(posedge clk) begin
        if (reset) begin
            st      <= S_IDLE;
            m_start <= 1'b0;
            adr     <= 3'd0;
            sar     <= 8'hFF;
            eoc_r   <= 1'b1;
            eff     <= 1'b0;
            t       <= 16'd0;
        end else begin
            st      <= n_st;
            m_start <= n_start;
            adr     <= n_adr;
            sar     <= n_sar;
            eoc_r   <= n_eoc;
            eff     <= n_eff;
            t       <= n_t;
        end
    end

    assign dout   = sar;
    assign eoc    = eoc_r;
    assign eoc_ff = eff;

endmodule
`default_nettype wire
