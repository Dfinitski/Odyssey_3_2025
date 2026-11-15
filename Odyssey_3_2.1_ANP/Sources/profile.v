//
//  HPSDR - High Performance Software Defined Radio
//
//  Hermes code. 
//
//  This program is free software; you can redistribute it and/or modify
//  it under the terms of the GNU General Public License as published by
//  the Free Software Foundation; either version 2 of the License, or
//  (at your option) any later version.
//
//  This program is distributed in the hope that it will be useful,
//  but WITHOUT ANY WARRANTY; without even the implied warranty of
//  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
//  GNU General Public License for more details.
//
//  You should have received a copy of the GNU General Public License
//  along with this program; if not, write to the Free Software
//  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA


//  Profile - 2014  (C) Phil Harman VK6PH
//
// Raised cosine is applied over 5 ms: the profile has 240 samples (48 kHz) and is read from ROM,
// forwards for the leading edge and backwards for the trailing edge.
//
// 2026 Oct, Odyssey-3 (N7DDC): RF delay rewritten as a real key memory (delay line).
//   The old code did not delay the keying. It held the start of the profile for "delay" ms
//   and then extended the element by the same time, and it did not look at the key during
//   these waits. It only worked when the delay was shorter than a dot: with a longer delay
//   the elements merged into one long carrier and the key presses in between were lost.
//   Now:
//   * CW_char is written into a 1-bit x 16384 RAM ring (up to 341 ms at 48 kHz, 2 x M9K)
//     and read back "delay" ms later. Every element keeps its own length and spacing,
//     only shifted by the delay, for any delay 0..255 ms and any speed.
//   * PTT (relay) goes on at the key press, so the relay has "delay" ms to close before RF.
//     PTT stays on while the key is pressed, while the delayed element is sent, during
//     the trailing profile and then for "hang" ms. A new key press restarts the hang.
//   * delay and hang come from the Ethernet clock domain: synchronized here. A new delay
//     is taken only after the key has been up for the whole ring (341 ms), so stale key
//     history can never be replayed with a different delay.
//
module profile (
	input clock,								// 48kHz clock from PLL
	input CW_char,								// active when dot or dash key pressed
	input [7:0]delay,							// delay of the RF after the key, ms (0..255)
	input [9:0]hang,							// keep PTT active at end of character for these mS
	output [15:0]profile,			      // profile out
	output PTT									// PTT active from key press, through delay to end of profile and hang
	);

profile_ROM	profile_ROM_inst (.address (profile_count),.clock (clock), .q(profile));

//---------------- settings from the other clock domain ----------------
reg  [7:0] d_s1 = 0, d_s2 = 0, d_r = 0;
reg  [9:0] h_s1 = 0, h_s2 = 0, h_r = 0;
reg [13:0] d_smp = 0;						// delay in samples, max 255 * 48 = 12240
reg [13:0] idle_cnt = 0;					// samples since the key was last down (saturates)
wire       idle_full = &idle_cnt;			// ring holds no key-down any more

always @(posedge clock) begin
	d_s1 <= delay;  d_s2 <= d_s1;
	h_s1 <= hang;   h_s2 <= h_s1;
	if (CW_char)         idle_cnt <= 14'd0;
	else if (!idle_full) idle_cnt <= idle_cnt + 14'd1;
	if (d_s1 == d_s2 && idle_full) begin
		d_r   <= d_s2;
		d_smp <= {d_s2, 5'd0} + {1'b0, d_s2, 4'd0};	// delay * 48
	end
	if (h_s1 == h_s2)              h_r <= h_s2;
end

//---------------- key memory: 1-bit delay line ----------------
reg        ring [0:16383];
reg [13:0] wp = 14'd0;
reg        ring_q = 1'b0;
// M9K without a MIF is all zeros after configuration; the loop is for simulation only
// synthesis translate_off
integer i;
initial for (i = 0; i < 16384; i = i + 1) ring[i] = 1'b0;
// synthesis translate_on
always @(posedge clock) begin
	ring[wp] <= CW_char;
	ring_q   <= ring[wp - d_smp - 14'd1];	// never the cell being written now
	wp       <= wp + 14'd1;
end

wire key_d = (d_r == 8'd0) ? CW_char : ring_q;	// delayed key

//---------------- raised cosine profile on the delayed key ----------------
reg [1:0] prof_state = 0;
reg [7:0] profile_count = 0;

always @ (posedge clock)
begin 
case (prof_state)
0:	begin
		profile_count <= 0;
		if (key_d) prof_state <= 1;
	end
1:	begin										// leading edge, then hold while the key is down
		if (profile_count != 8'd239)
			profile_count <= profile_count + 8'd1;
		else if (!key_d)
			prof_state <= 2;
	end
2:	begin										// trailing edge, ROM read backwards
		if (profile_count != 8'd0)
			profile_count <= profile_count - 8'd1;
		else
			prof_state <= 0;
	end
default: prof_state <= 0;
endcase
end

//---------------- PTT with hang ----------------
wire       active = CW_char | key_d | (prof_state != 2'd0);
reg [15:0] hang_cnt = 0;						// max 1023 * 48 = 49104
always @(posedge clock) begin
	if (active) hang_cnt <= {h_r, 5'd0} + {1'b0, h_r, 4'd0};	// h_r * 48
	else if (hang_cnt != 16'd0) hang_cnt <= hang_cnt - 16'd1;
end

assign PTT = active | (hang_cnt != 16'd0);

endmodule
