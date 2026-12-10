//============================================================================
//
//  Atari68K: arcade hardware for MiSTer
//  Copyright (C) 2026 Rodimus
//
//  Top level from the RodimusCoresMaster template (Konami82 / Pac-Man lineage, MikeJ / Sorgelig)
//
//  Permission is hereby granted, free of charge, to any person obtaining a
//  copy of this software and associated documentation files (the "Software"),
//  to deal in the Software without restriction, including without limitation
//  the rights to use, copy, modify, merge, publish, distribute, sublicense,
//  and/or sell copies of the Software, and to permit persons to whom the
//  Software is furnished to do so, subject to the following conditions:
//
//  The above copyright notice and this permission notice shall be included in
//  all copies or substantial portions of the Software.
//
//  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
//  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
//  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
//  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
//  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
//  FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
//  DEALINGS IN THE SOFTWARE.
//
//============================================================================

module emu
(
    `include "sys/emu_ports.vh"
);

wire        CLK_SYS;
wire        locked;
wire [127:0] status;
wire  [1:0] buttons;
wire        forced_scandoubler;
wire [10:0] ps2_key;
wire        ioctl_download;
wire        ioctl_upload;
wire        ioctl_upload_req;
wire  [7:0] ioctl_din;
wire        ioctl_wr;
wire  [7:0] ioctl_index;
wire [26:0] ioctl_addr27;
wire [24:0] ioctl_addr = ioctl_addr27[24:0];
wire  [7:0] ioctl_dout;
wire [15:0] joystick_0, joystick_1, joystick_2, joystick_3;
wire [15:0] joystick_r_analog_0, joystick_r_analog_1;
wire [15:0] joystick_l_analog_0, joystick_l_analog_1;
wire  [7:0] joystick_rt_analog_0;
wire [24:0] ps2_mouse;
wire [21:0] gamma_bus;
wire        direct_video;
wire        video_rotated;
wire        pause_cpu;
wire        hblank, vblank;

assign ADC_BUS  = 'Z;
assign USER_OUT = '1;
assign {UART_RTS, UART_TXD, UART_DTR} = 0;
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
assign {SDRAM_DQ, SDRAM_A, SDRAM_BA, SDRAM_CLK, SDRAM_CKE, SDRAM_DQML, SDRAM_DQMH, SDRAM_nWE, SDRAM_nCAS, SDRAM_nRAS, SDRAM_nCS} = 'Z;

assign VGA_F1 = 0;
assign VGA_SCALER = 0;
assign VGA_DISABLE = 0;
assign FB_FORCE_BLANK = 0;
assign HDMI_FREEZE = 0;
assign HDMI_BLACKOUT = 0;
assign HDMI_BOB_DEINT = 0;

wire signed [15:0] audio_l, audio_r;
assign AUDIO_L = pause_cpu ? 16'd0 : audio_l;
assign AUDIO_R = pause_cpu ? 16'd0 : audio_r;
assign AUDIO_S = 1;
assign AUDIO_MIX = 0;

assign LED_DISK  = 0;
assign LED_POWER = 0;
assign LED_USER  = ioctl_download;
assign BUTTONS = 0;

reg [7:0] game_var    = 8'd0;
reg [7:0] game_flags  = 8'h90;
reg [7:0] core_byte   = 8'd0;
reg [7:0] game_flags2 = 8'd0;
reg [255:0] game_cfg  = 256'd0;
reg [6:0] in_map[48];
reg [7:0] port_idle[6] = '{8'hFF,8'hFF,8'hFF,8'hFF,8'hFF,8'h00};
reg [7:0] port_dip[6]  = '{8'h80,8'h80,8'h80,8'h80,8'h80,8'h80};
wire [5:0] map_idx  = ioctl_addr[5:0] - 6'd16;
wire [2:0] idle_idx = ioctl_addr[2:0] - 3'd4;
wire [3:0] dip_idx4 = ioctl_addr[3:0] - 4'd10;
wire [2:0] dip_idx  = dip_idx4[2:0];

always @(posedge CLK_SYS) begin
    if (ioctl_wr && ioctl_index == 8'd1) begin
        if (ioctl_addr == 25'd0) game_var    <= ioctl_dout;
        if (ioctl_addr == 25'd1) game_flags  <= ioctl_dout;
        if (ioctl_addr == 25'd2) core_byte   <= ioctl_dout;
        if (ioctl_addr == 25'd3) game_flags2 <= ioctl_dout;
        if (ioctl_addr >= 25'd4  && ioctl_addr < 25'd10) port_idle[idle_idx] <= ioctl_dout;
        if (ioctl_addr >= 25'd10 && ioctl_addr < 25'd16) port_dip[dip_idx]   <= ioctl_dout;
        if (ioctl_addr >= 25'd16 && ioctl_addr < 25'd64) in_map[map_idx] <= ioctl_dout[6:0];
        if (ioctl_addr >= 25'd64 && ioctl_addr < 25'd96) game_cfg[{ioctl_addr[4:0], 3'b000} +: 8] <= ioctl_dout;
    end
end

wire game_vert = game_flags[4];
wire [2:0] an_mode = game_cfg[194:192];            // System 1 input mode (game_cfg byte 24), see the analog section
wire       osd_tb  = game_var == 8'd5 && an_mode == 3'd1;   // trackball options (Marble Madness)
wire       osd_st  = game_var == 8'd5 && an_mode == 3'd4;   // steering options (Road Blasters)
wire [7:0] paddle_0;
wire [8:0] spinner_0;
wire [10:0] nv_address;                  // NVRAM save (index 4): RAM block 0 of every board (2 KB), read by nvram.v
wire  [7:0] nv_data;
wire        nv_pause;
// Food Fight (variant 3) keeps its scores in work RAM, not in the X2212 (scores were lost on reload): its save file is
// the X2212 image (bytes 0-255, block 0 before the CPUs start) + the hiscore.dat ranges (hiscore.v), split here
localparam  NV_FF = 25'd256;
wire        sv_ff    = game_var == 8'd3;
wire        sv_split = sv_ff && ioctl_index == 8'd4;
wire        sv_hi    = !sv_split || ioctl_addr >= NV_FF;
wire [24:0] hs_ioaddr = sv_split ? ioctl_addr - NV_FF : ioctl_addr;
wire  [7:0] nv_din, hs_din;
wire        nv_upreq, hs_upreq;
// hs_dl rises only with the first real score byte: an NVRAM-only file from before must never arm a restore
reg         hs_got = 1'b0;
always @(posedge CLK_SYS) begin
	if (!ioctl_download) hs_got <= 1'b0;
	else if (ioctl_wr && sv_split && ioctl_addr >= NV_FF) hs_got <= 1'b1;
end
wire        hs_dl = ioctl_download && sv_ff && (!sv_split || hs_got || (ioctl_wr && ioctl_addr >= NV_FF));
// hiscore.v keeps a config / dump across MRA loads (one rbf): both flags restart at each index-0 download
reg         hs_cfg_now = 1'b0, hs_dump_now = 1'b0;
always @(posedge CLK_SYS) begin
	if (ioctl_download && ioctl_index == 8'd0) begin hs_cfg_now <= 1'b0; hs_dump_now <= 1'b0; end
	if (ioctl_download && ioctl_index == 8'd3) hs_cfg_now <= 1'b1;
	if (hs_dl && ioctl_index == 8'd4) hs_dump_now <= 1'b1;
end
wire        hs_live = hs_cfg_now && sv_ff;
wire [16:0] hs_address;
wire  [7:0] hs_data_in, hs_data_out;
wire        hs_write, hs_pause;
/* verilator lint_off UNUSED */
wire        hs_access_read, hs_access_write, hs_configured;
/* verilator lint_on UNUSED */
assign ioctl_din        = (sv_split && ioctl_addr >= NV_FF) ? hs_din : nv_din;
// First save of a game: nvram.v uploads only when the RAM changed since its last OSD-open snapshot and Autosave was
// already on, so a board that never writes its NVRAM (Blasteroids: blank EEPROM fill) never got a file after Autosave
// was turned on. With Autosave on and no .nvm loaded or written yet for this game, the end of an OSD-open snapshot
// (nv_pause falling) requests one upload: nvram.v sends its snapshot = the current defaults.
reg         nv_have = 1'b0, nv_force = 1'b0, nv_pause_d = 1'b0;
always @(posedge CLK_SYS) begin
	nv_pause_d <= nv_pause;
	if (ioctl_download && ioctl_index == 8'd0) nv_have <= 1'b0;
	if (ioctl_wr && ioctl_index == 8'd4)       nv_have <= 1'b1;
	if (ioctl_upload && ioctl_index == 8'd4) begin
		nv_have  <= 1'b1;
		nv_force <= 1'b0;
	end
	else if (nv_pause_d && !nv_pause && status[21] && !nv_have) nv_force <= 1'b1;
end
assign ioctl_upload_req = nv_upreq | (hs_live & hs_upreq) | nv_force;
wire turned    = game_vert ^ status[12];

wire [1:0] ar = status[9:8];

wire        art_fb;
wire        art_wait, art_avail;
wire        ddr_wait;
wire [11:0] art_cw, art_ch;
assign VIDEO_ARX = (!ar) ? (art_fb ? art_cw : turned ? 12'd3 : 12'd4) : (ar - 1'd1);
assign VIDEO_ARY = (!ar) ? (art_fb ? art_ch : turned ? 12'd4 : 12'd3) : 12'd0;

`include "build_id.v"
localparam CONF_STR = {
	"ATARI68K;;",
	"P1,Video Options;",
	"P1O89,Aspect Ratio,Original,Full screen,[ARC1],[ARC2];",
	"H4P1OC,Orientation,Vert,Horz;",
	"H5P1OC,Orientation,Horz,Vert;",
	"P1OM,Flip Screen,Off,On;",
	"P1O[40:37],H Position (CRT),0,+1,+2,+3,+4,+5,+6,+7,-8,-7,-6,-5,-4,-3,-2,-1;",
	"P1O[44:41],V Position (CRT),0,+1,+2,+3,+4,+5,+6,+7,-8,-7,-6,-5,-4,-3,-2,-1;",
	"P1OGI,Scandoubler Fx,None,HQ2x,CRT 25%,CRT 50%,CRT 75%;",
	"-;",
	"H6P2,Game Options;",
	"H7P2O[72:69],Trackball Speed,1.0x,0.75x,0.5x,0.25x,0.125x,1.25x,1.5x,2.0x,2.5x,3.0x,3.5x,4.0x,5.0x,6.0x,7.0x,8.0x;",
	"H7P2O[62],Trackball X,Normal,Reversed;",
	"H7P2O[63],Trackball Y,Normal,Reversed;",
	"H8P2O[64],Steering Control,Stick / Wheel,Spinner / Paddle / Mouse;",
	"H8P2O[76:73],Steering Speed,1.0x,0.75x,0.5x,0.25x,0.125x,1.25x,1.5x,2.0x,2.5x,3.0x,3.5x,4.0x,5.0x,6.0x,7.0x,8.0x;",
	"H8P2O[68],Steering Direction,Normal,Reversed;",
	"H3P2-,Artwork (MAME layout views);",
	"H3P2O[52:49],View,Off,View 1,View 2,View 3,View 4,View 5,View 6,View 7,View 8,View 9,View 10,View 11,View 12,View 13,View 14,View 15;",
	"H3P2O[53],Backdrop,On,Off;",
	"H3P2O[54],Overlay,On,Off;",
	"H3P2O[55],Bezel,On,Off;",
	"H3P2O[58],Control Panel,On,Off;",
	"H3P2O[56],Side Art,On,Off;",
	"H3P2O[57],Zoom to Screen,Off,On;",
	"H6-;",
	"P3,Pause Options;",
	"P3OJ,Pause when OSD is open,On,Off;",
	"P3OK,Dim video after 10s,On,Off;",
	"-;",
	"P4,NVRAM Options;",
	"P4OL,Autosave NVRAM,Off,On;",
	"-;",
	"DIP;",
	"-;",
	"R0,Reset;",
	"J1,Button 1,Button 2,Button 3,Button 4,Coin,Start 1P,Start 2P,Pause,Button 5,Button 6,Rack Test;",
	"jn,A,B,X,Y,Select,Start,R,L;",
	"V,v",`BUILD_DATE
};

hps_io #(.CONF_STR(CONF_STR)) hps_io
(
	.clk_sys(CLK_SYS),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(),
	.gamma_bus(gamma_bus),
	.direct_video(direct_video),
	.video_rotated(video_rotated),

	.forced_scandoubler(forced_scandoubler),

	.buttons(buttons),
	.status(status),
	.status_menumask({~osd_st, ~osd_tb, ~(art_avail | osd_tb | osd_st), game_vert, ~game_vert, ~art_avail, 1'b1, ~art_avail,
	                  direct_video}),

	.ioctl_download(ioctl_download),
	.ioctl_upload(ioctl_upload),
	.ioctl_upload_req(ioctl_upload_req),
	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr27),
	.ioctl_dout(ioctl_dout),
	.ioctl_din(ioctl_din),
	.ioctl_index(ioctl_index),
	.ioctl_wait(art_wait | ddr_wait),

	.joystick_0(joystick_0),
	.joystick_1(joystick_1),
	.joystick_2(joystick_2),
	.joystick_3(joystick_3),
	.joystick_r_analog_0(joystick_r_analog_0),
	.joystick_r_analog_1(joystick_r_analog_1),
	.joystick_l_analog_0(joystick_l_analog_0),
	.joystick_l_analog_1(joystick_l_analog_1),
	.joystick_rt_analog_0(joystick_rt_analog_0),
	.ps2_key(ps2_key),
	.paddle_0(paddle_0),
	.spinner_0(spinner_0),
	.ps2_mouse(ps2_mouse)
);

// Core clock per board (rtl/mister_custom/pll_switch.sv, values from tools/pllcalc.py): PLL compiled at set 0, reprogrammed
// through pll_cfg after an MRA load; the game is held in reset while the PLL relocks.
wire        pll_hold;
wire [63:0] reconfig_to_pll, reconfig_from_pll;
wire        cfg_waitrequest, cfg_write;
wire  [5:0] cfg_address;
wire [31:0] cfg_data;

pll pll
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(CLK_SYS),
	.locked(locked),
	.reconfig_to_pll(reconfig_to_pll),
	.reconfig_from_pll(reconfig_from_pll)
);

pll_cfg pll_cfg
(
	.mgmt_clk(CLK_50M),
	.mgmt_reset(1'b0),
	.mgmt_waitrequest(cfg_waitrequest),
	.mgmt_read(1'b0),
	.mgmt_readdata(),
	.mgmt_write(cfg_write),
	.mgmt_address(cfg_address),
	.mgmt_writedata(cfg_data),
	.reconfig_to_pll(reconfig_to_pll),
	.reconfig_from_pll(reconfig_from_pll)
);

// variant -> clock set: 0 = 3 x 14.318181 = 42.954545 MHz (test card, Gauntlet, Escape, Klax), 1 = 3 x 12.096 = 36.288 MHz (Food Fight)
wire [1:0] clk_set = (game_var == 8'd3) ? 2'd1 : 2'd0;

pll_switch #(
	.M_REG({32'h00000404, 32'h00000404, 32'h00000404, 32'h00000404}),
	.C_REG({32'h00000505, 32'h00000505, 32'h00000606, 32'h00000505}),
	.K_REG({32'h9745CFED, 32'h9745CFED, 32'hB588E368, 32'h9745CFED})
) pll_switch
(
	.clk(CLK_50M),
	.sel_in(clk_set),
	.busy_in(ioctl_download | status[0]),
	.locked_in(locked),
	.hold(pll_hold),
	.mgmt_write(cfg_write),
	.mgmt_address(cfg_address),
	.mgmt_writedata(cfg_data),
	.mgmt_waitrequest(cfg_waitrequest)
);

wire reset = RESET | status[0] | buttons[1] | ioctl_download | ~locked | pll_hold;

wire [12:0] kb;
/* verilator lint_off PINCONNECTEMPTY */
ctl_keyboard keyboard(.clk(CLK_SYS), .ps2_key(ps2_key), .pause(pause_cpu), .kb(kb), .kbx());
/* verilator lint_on PINCONNECTEMPTY */

wire [3:0] dir1_raw = {joystick_0[3] | kb[0], joystick_0[2] | kb[1], joystick_0[1] | kb[2], joystick_0[0] | kb[3]};
wire [3:0] dir2_raw = joystick_1[3:0];
wire [3:0] dir1, dir2, dir3, dir4;

ctl_joy4way joy4way_1(.clk(CLK_SYS), .en(game_flags[0]), .in(dir1_raw), .out(dir1));
ctl_joy4way joy4way_2(.clk(CLK_SYS), .en(game_flags[0]), .in(dir2_raw), .out(dir2));
ctl_joy4way joy4way_3(.clk(CLK_SYS), .en(game_flags[0]), .in(joystick_2[3:0]), .out(dir3));
ctl_joy4way joy4way_4(.clk(CLK_SYS), .en(game_flags[0]), .in(joystick_3[3:0]), .out(dir4));

// Xybots (variant 6) only: twist on the shoulders. The MRA keeps the standard layout; the remap is
// here. Both pads: R (Start 2P slot, bit 10) = Twist Right (button 3, bit 6), L (Pause slot, bit 11) = Twist Left
// (button 2, bit 5). Pad 1's Y (button 4 slot, bit 7; Xybots has 3 buttons) = Pause. Start 2P = pad 2's Start only.
wire xy_pad = game_var == 8'd6;
function automatic [15:0] xy_joy(input [15:0] j);
	xy_joy = {j[15:12], 2'b00, j[9:7], j[6] | j[10], j[5] | j[11], j[4:0]};
endfunction
wire [15:0] joy0_c = xy_pad ? (xy_joy(joystick_0) & ~16'h0080) : joystick_0;
wire [15:0] joy1_c = xy_pad ?  xy_joy(joystick_1)              : joystick_1;

wire m_pause = (xy_pad ? joystick_0[7] : joystick_0[11]) | kb[12];

// analog sticks for the boards ({P2 Y, P2 X, P1 Y, P1 X}, signed, left / up negative); a held direction (pad /
// keyboard, dir1 / dir2 = {U, D, L, R}) pins its axis to full scale
function automatic [7:0] stick_axis(input [7:0] an, input neg, input pos);
	stick_axis = neg ? 8'h80 : pos ? 8'h7F : an;
endfunction
wire [31:0] stick =
{
	stick_axis(joystick_l_analog_1[15:8], dir2[3], dir2[2]),
	stick_axis(joystick_l_analog_1[7:0],  dir2[1], dir2[0]),
	stick_axis(joystick_l_analog_0[15:8], dir1[3], dir1[2]),
	stick_axis(joystick_l_analog_0[7:0],  dir1[1], dir1[0])
};

// System 1 analog ports {IN3, IN2, IN1, IN0} by input mode (game_cfg byte 24): 1 = Marble Madness trackballs
// (IPT_TRACKBALL, sensitivity 30, key delta 30, X reversed; P1 = mouse + left stick + D-pad, P2 = left stick + D-pad;
// OSD Trackball Speed (16 steps, 0.125x-8x: bit 72 = ctl_dial_mame sens_fast) = osd_sens, Trackball X / Y = direction, XORed with the board's own reversed X);
wire       ms_ev;
wire [9:0] ms_dx, ms_dy;
/* verilator lint_off PINCONNECTEMPTY */
ctl_mouse mouse(.clk(CLK_SYS), .ps2_mouse(ps2_mouse), .ev(ms_ev), .dx(ms_dx), .dy(ms_dy), .btn());
/* verilator lint_on PINCONNECTEMPTY */
wire an_tick;
ctl_tick an_tk(.clk(CLK_SYS), .pause(pause_cpu), .vblank(vblank), .period(18'd0), .tick(an_tick));
wire [7:0] tb_p1x, tb_p1y, tb_p2x, tb_p2y;
ctl_dial_mame tb1x(.clk(CLK_SYS), .reset(reset), .pause(pause_cpu), .frame(an_tick), .sens(8'd38), .keyd(8'd30),
                   .reverse(~status[62]), .osd_sens(status[71:69]), .sens_fast(status[72]), .wheel(1'b0), .spinner(9'd0), .mouse_ev(ms_ev), .mouse_d(ms_dx[8:0]),
                   .stick(joystick_l_analog_0[7:0]), .paddle(8'd0), .use_paddle(1'b0), .dec(dir1[1]), .inc(dir1[0]),
                   .pos(tb_p1x));
ctl_dial_mame tb1y(.clk(CLK_SYS), .reset(reset), .pause(pause_cpu), .frame(an_tick), .sens(8'd38), .keyd(8'd30),
                   .reverse(status[63]), .osd_sens(status[71:69]), .sens_fast(status[72]), .wheel(1'b0), .spinner(9'd0), .mouse_ev(ms_ev), .mouse_d(ms_dy[8:0]),
                   .stick(joystick_l_analog_0[15:8]), .paddle(8'd0), .use_paddle(1'b0), .dec(dir1[3]), .inc(dir1[2]),
                   .pos(tb_p1y));
ctl_dial_mame tb2x(.clk(CLK_SYS), .reset(reset), .pause(pause_cpu), .frame(an_tick), .sens(8'd38), .keyd(8'd30),
                   .reverse(~status[62]), .osd_sens(status[71:69]), .sens_fast(status[72]), .wheel(1'b0), .spinner(9'd0), .mouse_ev(1'b0), .mouse_d(9'd0),
                   .stick(joystick_l_analog_1[7:0]), .paddle(8'd0), .use_paddle(1'b0), .dec(dir2[1]), .inc(dir2[0]),
                   .pos(tb_p2x));
ctl_dial_mame tb2y(.clk(CLK_SYS), .reset(reset), .pause(pause_cpu), .frame(an_tick), .sens(8'd38), .keyd(8'd30),
                   .reverse(status[63]), .osd_sens(status[71:69]), .sens_fast(status[72]), .wheel(1'b0), .spinner(9'd0), .mouse_ev(1'b0), .mouse_d(9'd0),
                   .stick(joystick_l_analog_1[15:8]), .paddle(8'd0), .use_paddle(1'b0), .dec(dir2[3]), .inc(dir2[2]),
                   .pos(tb_p2y));
// 3 = Road Runner Hall-effect stick (IPT_AD_STICK 0x10-0xF0, rest 0x80, key delta 10; IN0 = Y, IN1 = X reversed)
wire [7:0] ad_p1y, ad_p1x;
ctl_ad_stick ad1y(.clk(CLK_SYS), .reset(reset), .pause(pause_cpu), .tick(an_tick), .rest(8'h80), .lo(8'h10), .hi(8'hF0),
                  .keyd(8'd10), .stick(joystick_l_analog_0[15:8]), .inc(dir1[2]), .dec(dir1[3]), .val(ad_p1y));
ctl_ad_stick ad1x(.clk(CLK_SYS), .reset(reset), .pause(pause_cpu), .tick(an_tick), .rest(8'h80), .lo(8'h10), .hi(8'hF0),
                  .keyd(8'd10), .stick(8'd0 - joystick_l_analog_0[7:0]), .inc(dir1[1]), .dec(dir1[0]), .val(ad_p1x));
// 4 = Road Blasters: IN0 steering (IPT_AD_STICK_X 0x00-0x7F single scale, reversed: rest 0x40, right = 0x00), IN1
// pedal (IPT_PEDAL 0x00-0xFF: right analog trigger, left stick up, D-pad up or button 1, named "Gas" in the MRA;
// the larger analog level wins, a held button overrides). No brake on this board.
// OSD Steering Control: Stick / Wheel = ctl_ad_stick (left stick or wheel as an absolute position, D-pad, recentres);
// Spinner / Paddle / Mouse = ctl_paddle (paddle knob absolute, spinner and mouse X relative, stick / D-pad as a rate;
// the yoke holds where it is left). Steering Direction flips both paths; Steering Speed scales the ctl_paddle path.
wire [7:0] st_val, st_ad, st_pd, pd_acc;
wire       st_rev = status[68];
ctl_ad_stick st1(.clk(CLK_SYS), .reset(reset), .pause(pause_cpu), .tick(an_tick), .rest(8'h40), .lo(8'h00), .hi(8'h7F),
                 .keyd(8'd5), .stick(st_rev ? joystick_l_analog_0[7:0] : 8'd0 - joystick_l_analog_0[7:0]),
                 .inc(st_rev ? dir1[0] : dir1[1]), .dec(st_rev ? dir1[1] : dir1[0]), .val(st_ad));
ctl_paddle #(.PMIN(8'h00), .PMAX(8'h7F), .PCEN(8'h40), .PAUSE_MODE(1)) st2(.clk(CLK_SYS), .reset(reset),
                 .pause(pause_cpu), .tick(an_tick), .sensitivity(status[75:73]), .sens_fast(status[76]), .reverse(~st_rev), .paddle(paddle_0),
                 .spinner(spinner_0), .mouse_ev(ms_ev), .mouse_dx(ms_dx), .stick_x(joystick_l_analog_0[7:0]),
                 .left(dir1[1]), .right(dir1[0]), .pos(st_pd));
assign st_val = status[64] ? st_pd : st_ad;
/* verilator lint_off PINCONNECTEMPTY */
ctl_pedal #(.FULL(8'hFF), .RAMP(8'd64), .PAUSE_MODE(1)) pd1(.clk(CLK_SYS), .pause(pause_cpu), .tick(an_tick),
                 .accel_btn(dir1[3] | joystick_0[4] | kb[4]), .brake_btn(1'b0), .analog_en(1'b1), .axis(joystick_l_analog_0[15:8]),
                 .trig_en(1'b1), .accel_trig(joystick_rt_analog_0), .accel(pd_acc), .brake());
/* verilator lint_on PINCONNECTEMPTY */
// Blasteroids (variant 9): rotation dials DIAL0 / DIAL1 (IPT_DIAL, sensitivity 60, key delta 10); P1 = mouse X +
// spinner + left stick X + D-pad left / right, P2 = left stick X + D-pad left / right
wire [7:0] bd_p1, bd_p2;
ctl_dial_mame bd1(.clk(CLK_SYS), .reset(reset), .pause(pause_cpu), .frame(an_tick), .sens(8'd60), .keyd(8'd10),
                  .reverse(1'b0), .osd_sens(3'd0), .wheel(1'b0), .spinner(spinner_0), .mouse_ev(ms_ev), .mouse_d(ms_dx[8:0]),
                  .stick(joystick_l_analog_0[7:0]), .paddle(8'd0), .use_paddle(1'b0), .dec(dir1[1]), .inc(dir1[0]),
                  .pos(bd_p1));
ctl_dial_mame bd2(.clk(CLK_SYS), .reset(reset), .pause(pause_cpu), .frame(an_tick), .sens(8'd60), .keyd(8'd10),
                  .reverse(1'b0), .osd_sens(3'd0), .wheel(1'b0), .spinner(9'd0), .mouse_ev(1'b0), .mouse_d(9'd0),
                  .stick(joystick_l_analog_1[7:0]), .paddle(8'd0), .use_paddle(1'b0), .dec(dir2[1]), .inc(dir2[0]),
                  .pos(bd_p2));
// Bad Lands (variant 8): two steering wheels, IPT_DIAL (sensitivity 50, key delta 10) = free-running 8-bit counters:
// P1 = mouse X + spinner + left stick X (rate) + D-pad left / right, P2 = its left stick X + D-pad; analog = {-, -, P2, P1}
wire [7:0] bl_st1, bl_st2;
ctl_dial_mame bl1(.clk(CLK_SYS), .reset(reset), .pause(pause_cpu), .frame(an_tick), .sens(8'd64), .keyd(8'd10),
                  .reverse(1'b0), .osd_sens(3'd0), .wheel(1'b0), .spinner(spinner_0), .mouse_ev(ms_ev), .mouse_d(ms_dx[8:0]),
                  .stick(joystick_l_analog_0[7:0]), .paddle(8'd0), .use_paddle(1'b0), .dec(dir1[1]), .inc(dir1[0]),
                  .pos(bl_st1));
ctl_dial_mame bl2(.clk(CLK_SYS), .reset(reset), .pause(pause_cpu), .frame(an_tick), .sens(8'd64), .keyd(8'd10),
                  .reverse(1'b0), .osd_sens(3'd0), .wheel(1'b0), .spinner(9'd0), .mouse_ev(1'b0), .mouse_d(9'd0),
                  .stick(joystick_l_analog_1[7:0]), .paddle(8'd0), .use_paddle(1'b0), .dec(dir2[1]), .inc(dir2[0]),
                  .pos(bl_st2));
wire [31:0] analog  = game_var == 8'd8 ? {16'h0000, bl_st2, bl_st1}
                    : game_var == 8'd9 ? {16'h0000, bd_p2, bd_p1}
                    : an_mode == 3'd1 ? {tb_p2y, tb_p2x, tb_p1y, tb_p1x}
                    : an_mode == 3'd3 ? {16'h8080, ad_p1x, ad_p1y}
                    : an_mode == 3'd4 ? {16'h8080, pd_acc, st_val} : 32'h80808080;

wire coin1, coin2, coin3, coin4;
ctl_coin_impulse #(.PAUSE_MODE(1)) coin_imp1(.clk(CLK_SYS), .pause(pause_cpu), .vblank(vblank), .en(game_flags[2]),
                           .coin_raw(joystick_0[8] | kb[8]), .coin(coin1));
ctl_coin_impulse #(.PAUSE_MODE(1)) coin_imp2(.clk(CLK_SYS), .pause(pause_cpu), .vblank(vblank), .en(game_flags[2]),
                           .coin_raw(joystick_1[8] | kb[9]), .coin(coin2));
ctl_coin_impulse #(.PAUSE_MODE(1)) coin_imp3(.clk(CLK_SYS), .pause(pause_cpu), .vblank(vblank), .en(game_flags[2]),
                           .coin_raw(joystick_2[8]), .coin(coin3));
ctl_coin_impulse #(.PAUSE_MODE(1)) coin_imp4(.clk(CLK_SYS), .pause(pause_cpu), .vblank(vblank), .en(game_flags[2]),
                           .coin_raw(joystick_3[8]), .coin(coin4));

wire rack_btn = joystick_0[14] | joystick_1[14];
wire rack_tog;
ctl_toggle rack_toggle(.clk(CLK_SYS), .clear(ioctl_download), .btn(rack_btn), .pause(pause_cpu), .q(rack_tog));

wire [3:0] rstick0, rstick1;
ctl_stick_dirs #(.MODE(0), .THRESH(7'd48)) rstick_0(.stick(joystick_r_analog_0), .dir(rstick0));
ctl_stick_dirs #(.MODE(0), .THRESH(7'd48)) rstick_1(.stick(joystick_r_analog_1), .dir(rstick1));

wire [35:0] ctl36;
ctl_ids ids(.joy0(joy0_c), .joy1(joy1_c), .kb(kb), .dir1(dir1), .dir2(dir2),
            .coin1(coin1), .coin2(coin2), .coin3(coin3), .ctl(ctl36));
wire [22:0] ctl34;
ctl_ids34 ids34(.joy2(joystick_2), .joy3(joystick_3), .dir3(dir3), .dir4(dir4), .coin4(coin4), .ctl(ctl34));
wire [127:0] ctl =
{
	41'd0,
	ctl34,
	14'd0,
	joystick_1[5]  | rstick1[1],
	joystick_1[4]  | rstick1[0],
	joystick_0[5]  | rstick0[1],
	joystick_0[4]  | rstick0[0],
	joystick_1[13] | rstick1[3],
	joystick_1[12] | rstick1[2],
	joystick_1[7]  | rstick1[1],
	joystick_1[6]  | rstick1[0],
	joystick_0[13] | rstick0[3],
	joystick_0[12] | rstick0[2],
	joystick_0[7]  | rstick0[1],
	joystick_0[6]  | rstick0[0],
	rack_tog,
	rack_btn,
	ctl36
};

reg [7:0] dip_sw[8] = '{8'hFF,8'hFF,8'hFF,8'hFF,8'h00,8'h00,8'h00,8'h00};
always @(posedge CLK_SYS) begin
	if (ioctl_wr && (ioctl_index == 8'd254) && !ioctl_addr[24:3])
		dip_sw[ioctl_addr[2:0]] <= ioctl_dout;
end

wire [47:0]  port_idle_flat, port_sel_flat, in_ports;
wire [63:0]  dip_bytes_flat;
wire [383:0] in_map_flat;
genvar gi;
generate
	for (gi = 0; gi < 6; gi = gi + 1) begin : g_port
		assign port_idle_flat[gi*8 +: 8] = port_idle[gi];
		assign port_sel_flat[gi*8 +: 8]  = port_dip[gi];
	end
	for (gi = 0; gi < 8; gi = gi + 1) begin : g_dip
		assign dip_bytes_flat[gi*8 +: 8] = dip_sw[gi];
	end
	for (gi = 0; gi < 48; gi = gi + 1) begin : g_map
		assign in_map_flat[gi*8 +: 8] = {1'b0, in_map[gi]};
	end
endgenerate
ctl_port_map #(.NP(6), .IDW(7), .BASE_MODE(1)) port_map
(
	.clk(CLK_SYS), .idle(port_idle_flat), .in_map(in_map_flat), .dips(32'd0), .port_sel(port_sel_flat),
	.dip_bytes(dip_bytes_flat), .dip_bit(144'd0), .ctl(ctl), .ovr_mask(48'd0), .ovr_val(48'd0), .ports(in_ports)
);

wire [23:0] rgb_out;
pause #(8,8,8,43) pause   // CLKSPD = fastest set (42.95 MHz); Food Fight's slower set only stretches the 10 s dim timer
(
	.*,
	.clk_sys(CLK_SYS),
	.user_button(m_pause),
	.pause_request(nv_pause | (hs_live & hs_pause)),
	.options(~status[20:19])
);

wire hs, vs;
wire [7:0] r, g, b;
wire ce_pix;
wire        bd_hs, bd_vs, bd_hbl, bd_vbl;
wire  [7:0] bd_r, bd_g, bd_b;

wire        art_run;
wire [31:0] art_fb_base;
wire  [7:0] art_burstcnt, art_be;
wire [28:0] art_addr;
wire [63:0] art_din, art_dout;
wire        art_rd, art_we, art_clk, art_busy, art_dout_ready;
artwork #(.IDX(8'd5)) artwork
(
	.clk(CLK_SYS),
	.sel(status[52:49]), .layer_off({status[58], status[55:53]}), .side_off(status[56]), .zoom(status[57]),
	.crt_flip(status[22]), .hdmi_flip(1'b0), .turn(status[12]), .avail(art_avail),
	.hdmi_w(HDMI_WIDTH), .hdmi_h(HDMI_HEIGHT),
	.ioctl_download(ioctl_download), .ioctl_index(ioctl_index), .ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr27), .ioctl_dout(ioctl_dout), .ioctl_wait(art_wait),
	.ce_pix(ce_pix),
	.hs_in(bd_hs), .vs_in(bd_vs), .hblank_in(bd_hbl), .vblank_in(bd_vbl), .rgb_in({bd_r, bd_g, bd_b}),
	.hs_out(hs), .vs_out(vs), .hblank_out(hblank), .vblank_out(vblank), .rgb_out({r, g, b}),
	.running(art_run), .ddr_owner(), .canvas_w(art_cw), .canvas_h(art_ch),
	.fb_base(art_fb_base), .fb_vbl(FB_VBL),
	.DDRAM_CLK(art_clk), .DDRAM_BUSY(art_busy), .DDRAM_BURSTCNT(art_burstcnt), .DDRAM_ADDR(art_addr),
	.DDRAM_DOUT(art_dout), .DDRAM_DOUT_READY(art_dout_ready), .DDRAM_RD(art_rd),
	.DDRAM_DIN(art_din), .DDRAM_BE(art_be), .DDRAM_WE(art_we)
);
assign art_fb = art_run & ~direct_video;

wire rotate_ccw = ~game_flags[7];
wire no_rotate  = ~turned | direct_video;
wire flip       = 1'b0;
wire        sr_fb_en, sr_clk, sr_rd, sr_we;
wire  [4:0] sr_fb_format;
wire [11:0] sr_fb_w, sr_fb_h;
wire [31:0] sr_fb_base;
wire [13:0] sr_fb_stride;
wire  [7:0] sr_burstcnt, sr_be;
wire [28:0] sr_addr;
wire [63:0] sr_din;
screen_rotate screen_rotate
(
	.*,
	.FB_EN(sr_fb_en), .FB_FORMAT(sr_fb_format), .FB_WIDTH(sr_fb_w), .FB_HEIGHT(sr_fb_h),
	.FB_BASE(sr_fb_base), .FB_STRIDE(sr_fb_stride),
	.DDRAM_CLK(sr_clk), .DDRAM_BUSY(1'b0), .DDRAM_BURSTCNT(sr_burstcnt), .DDRAM_ADDR(sr_addr), .DDRAM_DIN(sr_din),
	.DDRAM_BE(sr_be), .DDRAM_WE(sr_we), .DDRAM_RD(sr_rd)
);

assign FB_EN     = art_fb | sr_fb_en;
assign FB_FORMAT = art_fb ? 5'b00110  : sr_fb_format;
assign FB_WIDTH  = art_fb ? art_cw    : sr_fb_w;
assign FB_HEIGHT = art_fb ? art_ch    : sr_fb_h;
assign FB_BASE   = art_fb ? art_fb_base : sr_fb_base;
assign FB_STRIDE = art_fb ? 14'd8192  : sr_fb_stride;
// Packed index-0 ROM store: mirrored to DDR3 by ddr_rom (master) during the download, read by the dispatcher through
// its row port; ddr_arb (master, single-clock mode) shares the DDRAM port between ddr_rom, the artwork and
// screen_rotate, game reads first.
wire        rom_req, rom_rdy;
wire [24:0] rom_addr;
wire        rom_b_en, rom_b_rdy;              // ddr_rom byte port: OKI samples
wire [24:0] rom_b_addr;
wire  [7:0] rom_b_q;
wire [63:0] rom_q;
wire        g_rd, g_we, g_busy, g_dout_ready;
wire [63:0] g_dout, g_din;
wire  [7:0] g_burstcnt, g_be;
wire [28:0] g_addr;
/* verilator lint_off PINCONNECTEMPTY */
// ROW_INFL 8: the tile cache issues a tile's plane reads (or a Vindicators II gather's byte reads) back to back
ddr_rom #(.ROW_INFL(8)) ddr_rom
(
	.clk(CLK_SYS),
	.ioctl_download(ioctl_download), .ioctl_wr0(ioctl_wr & (ioctl_index == 8'd0)), .ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout), .ioctl_wait(ddr_wait),
	.row_req(rom_req), .row_addr(rom_addr), .row_q(rom_q), .row_rdy(rom_rdy),
	.byte_en(rom_b_en), .byte_addr(rom_b_addr), .byte_q(rom_b_q), .byte_rdy(rom_b_rdy),
	.sr_we(1'b0), .sr_addr(29'd0), .sr_din(64'd0), .sr_be(8'd0),
	.DDRAM_CLK(), .DDRAM_BUSY(g_busy), .DDRAM_BURSTCNT(g_burstcnt), .DDRAM_ADDR(g_addr),
	.DDRAM_DOUT(g_dout), .DDRAM_DOUT_READY(g_dout_ready), .DDRAM_RD(g_rd), .DDRAM_DIN(g_din),
	.DDRAM_BE(g_be), .DDRAM_WE(g_we)
);
/* verilator lint_on PINCONNECTEMPTY */

// single-clock mode: the board clock (36.3-43.0 MHz) drives the whole DDRAM side; this PLL has no 2x clock.
ddr_arb #(.SAME_CLK(1'b1), .CHUNK(8), .RWIN(64), .RWIN_G(8), .G_HOLD(4096), .SDEPTH(8), .G_INFL(8)) ddr_arb
(
	.clk(CLK_SYS), .clk_sys(CLK_SYS),
	.sr_we(sr_we & ~art_fb), .sr_addr(sr_addr), .sr_din(sr_din), .sr_be(sr_be),
	.g_rd(g_rd), .g_we(g_we), .g_addr(g_addr), .g_din(g_din), .g_be(g_be),
	.g_busy(g_busy), .g_dout(g_dout), .g_dout_ready(g_dout_ready),
	.a_rd(art_rd), .a_we(art_we), .a_burstcnt(art_burstcnt), .a_addr(art_addr), .a_din(art_din), .a_be(art_be),
	.a_busy(art_busy), .a_dout(art_dout), .a_dout_ready(art_dout_ready),
	.DDRAM_CLK(DDRAM_CLK), .DDRAM_BUSY(DDRAM_BUSY), .DDRAM_BURSTCNT(DDRAM_BURSTCNT), .DDRAM_ADDR(DDRAM_ADDR),
	.DDRAM_DOUT(DDRAM_DOUT), .DDRAM_DOUT_READY(DDRAM_DOUT_READY), .DDRAM_RD(DDRAM_RD), .DDRAM_DIN(DDRAM_DIN),
	.DDRAM_BE(DDRAM_BE), .DDRAM_WE(DDRAM_WE)
);

arcade_video #(256,24) arcade_video
(
	.*,

	.clk_video(CLK_SYS),

	.RGB_in(rgb_out),
	.HBlank(hblank),
	.VBlank(vblank),
	.HSync(hs),
	.VSync(vs),

	.fx(status[18:16])
);

atari68k_dispatcher board
(
	.clk(CLK_SYS),
	.reset(reset),
	.pause(pause_cpu),
	.variant(game_var),
	.core_byte(core_byte),
	.game_flags2(game_flags2),
	.game_cfg(game_cfg),
	.ce_pix(ce_pix),

	.in_ports(in_ports),
	.stick(stick),
	.analog(analog),

	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_wr0(ioctl_wr & (ioctl_index == 8'd0)),

	.rom_req(rom_req),
	.rom_addr(rom_addr),
	.rom_q(rom_q),
	.rom_rdy(rom_rdy),
	.rom_b_en(rom_b_en),
	.rom_b_addr(rom_b_addr),
	.rom_b_q(rom_b_q),
	.rom_b_rdy(rom_b_rdy),

	.crt_flip(status[22]),
	.h_adj(status[40:37]),
	.v_adj(status[44:41]),

	.video_r(bd_r),
	.video_g(bd_g),
	.video_b(bd_b),
	.video_hs(bd_hs),
	.video_vs(bd_vs),
	.video_hblank(bd_hbl),
	.video_vblank(bd_vbl),

	.audio_l(audio_l),
	.audio_r(audio_r),

	.ioctl_wr4(ioctl_wr & (ioctl_index == 8'd4) & (!sv_split || ioctl_addr < NV_FF)),
	.nv_addr(nv_address),
	.nv_q(nv_data),
	.hs_a(hs_address),
	.hs_d(hs_data_in),
	.hs_we(hs_write),
	.hs_q(hs_data_out)
);

// Board NVRAM (EEPROM 2804 / 2816 / X2212 in RAM block 0) saved as the MRA's index-4 .nvm: the download is written into the
// block by the dispatcher; nvram.v reads it back when the OSD opens and uploads it if it changed (autosave option).
// CONFIGINDEX 252 (never sent): index 3 is the hiscore config, which nvram.v must not take as its compare mask
nvram #(.DUMPWIDTH(11), .CONFIGINDEX(252), .DUMPINDEX(4), .PAUSEPAD(4)) nvram
(
	.clk(CLK_SYS),
	.paused(pause_cpu),
	.reset(reset),
	.autosave(status[21]),
	.ioctl_upload(ioctl_upload),
	.ioctl_upload_req(nv_upreq),
	.ioctl_download(ioctl_download),
	.ioctl_wr(ioctl_wr & (!sv_split || ioctl_addr < NV_FF)),
	.ioctl_addr(ioctl_addr),
	.ioctl_index(ioctl_index),
	.ioctl_din(nv_din),
	.ioctl_dout(ioctl_dout),
	.OSD_STATUS(OSD_STATUS),
	.nvram_address(nv_address),
	.nvram_data_out(nv_data),
	.pause_cpu(nv_pause)
);

// Food Fight scores (hiscore.dat ranges in work RAM 014000 / 018000, through the dispatcher's hs port)
hiscore #(
	.HS_ADDRESSWIDTH(17),
	.CFG_ADDRESSWIDTH(4),
	.CFG_LENGTHWIDTH(2)
) hi (
	.clk(CLK_SYS),
	.paused(pause_cpu),
	.reset(reset | ~hs_dump_now),
	.autosave(status[21]),
	.ioctl_upload(ioctl_upload & sv_ff),
	.ioctl_upload_req(hs_upreq),
	.ioctl_download(hs_dl),
	.ioctl_wr(ioctl_wr & sv_ff & sv_hi),
	.ioctl_addr(hs_ioaddr),
	.ioctl_index(ioctl_index),
	.OSD_STATUS(OSD_STATUS & hs_live),
	.data_from_hps(ioctl_dout),
	.data_from_ram(hs_data_out),
	.ram_address(hs_address),
	.data_to_hps(hs_din),
	.data_to_ram(hs_data_in),
	.ram_write(hs_write),
	.ram_intent_read(hs_access_read),
	.ram_intent_write(hs_access_write),
	.pause_cpu(hs_pause),
	.configured(hs_configured)
);

endmodule
