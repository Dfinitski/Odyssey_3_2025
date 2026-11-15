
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

// (C) Phil Harman VK6APH 2006, 2007, 2008, 2009, 2010, 2011, 2012 

// 13 April 2012 - fixed bug that muted receive audio when Line-in selected.
//                 was sending 0x0800 rather than 0x0810.


/* 

Code sends configuration data to the TVL320 via its SPI interface.
Once configured the code loops looking for a change in the boost bit.
If found the new data is sent to the TLV320.

Data to send to TLV320 is 

Common settings
 0x1b    0x1E 0x00 - Reset chip
 0x1b    0x12 0x01 - set digital interface active
 0x1b    0x0C 0x00 - All chip power on
 0x1b    0x0E 0x02 - Slave, 16 bit, I2S
 0x1b    0x10 0x00 - 48k, Normal mode
 0x1b    0x0A 0x00 - turn D/A mute off
 0x1b    0x00 0x00 - set Line in gain to 0

For mic input and boost on/off
 0x1b    0x08 0x14/15 - D/A on, mic input, mic 20dB boost on/off

For line input                           
 0x1b    0x08 0x10 - D/A on, line input

*/

// 2026-11 (Odyssey-3): after the power-on set-up the codec is no longer reset.
// Before, any change of mic boost, line in or line-in gain sent the whole list
// again, starting with 1E00 = RESET of the TLV320: the DAC output and the
// headphone/speaker path dropped and came back -> a click in the speaker. Now a
// change rewrites only the two registers concerned (analog path 08xx, line-in
// gain 00xx). The three settings come from the Ethernet clock domain: they are
// synchronized into CMCLK and a change is taken only when it is stable.
module TLV320_SPI (clk, CMODE, nCS, MOSI, SSCK, boost, line, line_in_gain);

input wire clk;
output wire CMODE;
output reg  nCS = 1'b1;
output reg  MOSI = 1'b0;
output reg  SSCK = 1'b0;
input  wire boost;
input  wire line;   // set when using line rather than mic input
input wire [4:0] line_in_gain;

reg   [3:0] load = 4'd0;
reg   [3:0] TLV = 4'd0;
reg  [15:0] TLV_data;
reg   [3:0] bit_cnt = 4'd15;
reg         init_done = 1'b0;   // full set-up (with reset) sent once after power-on

// settings into CMCLK: 2 FF, then take them only when two samples agree
reg  [6:0] set_s1 = 7'd0, set_s2 = 7'd0, set_r = 7'd0;   // {line, boost, gain}
reg  [6:0] set_sent = 7'd0;                              // values last written to the codec
reg  [6:0] set_l = 7'd0;                                 // values being written now
always @(posedge clk) begin
  set_s1 <= {line, boost, line_in_gain};
  set_s2 <= set_s1;
  if (set_s1 == set_s2) set_r <= set_s2;
end
wire       r_line  = set_l[6];
wire       r_boost = set_l[5];
wire [4:0] r_gain  = set_l[4:0];

// Set up TLV320 data to send 
always @*	
begin
  case (load)
  4'd0: TLV_data = 16'h1E00;  			// RESET (power-on set-up only)
  4'd1: TLV_data = 16'h1201;
  4'd2: TLV_data = r_line ? 16'h0810 : (16'h0814 + r_boost);	// D/A on, analog path
  4'd3: TLV_data = 16'h0C00;
  4'd4: TLV_data = 16'h0E02;
  4'd5: TLV_data = 16'h1000;
  4'd6: TLV_data = 16'h0A00;
  4'd7: TLV_data = {11'b0, r_gain};		// set line in gain
  default: TLV_data = 0;
  endcase
end

// State machine to send data to TLV320 via SPI interface
assign CMODE = 1'b1;							// Set to 1 for SPI mode

reg [23:0] tlv_timeout = 24'd0;

always @ (posedge clk)		
begin
  if (tlv_timeout != (200*12288))        // 200mS @CMCLK= 12.288Mhz
    tlv_timeout <= tlv_timeout + 1'd1;

  case (TLV)
  4'd0:
  begin
    nCS <= 1'b1;        					// set TLV320 CS high
    bit_cnt <= 4'd15;   					// set starting bit count to 15
    if (!init_done && load == 4'd0) set_l <= set_r;   // power-on: take the current settings
    if (tlv_timeout == (200*12288)) 	// wait for 200mS timeout (power-on only, then passes at once)
      TLV <= 4'd1;
    else
      TLV <= 4'd0;
  end
  4'd1:
  begin
    nCS  <= 1'b0;                		// start data transfer with nCS low
    MOSI <= TLV_data[bit_cnt];  			// set data up
    TLV  <= 4'd2;
  end
  4'd2:
  begin
    SSCK <= 1'b1;               			// clock data into TLV320
    TLV  <= 4'd3;
  end
  4'd3:
  begin
    SSCK <= 1'b0;               			// reset clock
    TLV  <= 4'd4;
  end
  4'd4:
  begin
    if (bit_cnt == 0) 						// word transfer is complete, check for any more
      TLV <= 4'd5;
    else
    begin
      bit_cnt <= bit_cnt - 1'b1;
      TLV <= 4'd1;    						// go round again
    end
  end
  4'd5:
  begin
    nCS <= 1'b1;
    if (!init_done) begin					// power-on set-up: all 8 words
      if (load == 4'd7) begin
        init_done <= 1'b1;
        set_sent  <= set_l;
        TLV       <= 4'd6;
      end
      else begin
        load <= load + 4'd1;
        TLV  <= 4'd0;
      end
    end
    else if (load == 4'd2) begin			// update: analog path done, now the line-in gain
      load <= 4'd7;
      TLV  <= 4'd0;
    end
    else begin									// update done
      set_sent <= set_l;
      TLV      <= 4'd6;
    end
  end
  4'd6:											// idle: wait for a change of the settings
  begin
    nCS <= 1'b1;
    if (set_r != set_sent) begin
      set_l <= set_r;
      load <= 4'd2;
      TLV  <= 4'd0;
    end
  end
  default: TLV <= 4'd0;
  endcase
end

endmodule
