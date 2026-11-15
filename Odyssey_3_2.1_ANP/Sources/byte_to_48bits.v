//-----------------------------------------------------------------------------
//                          byte_to_48bits
//-----------------------------------------------------------------------------

//
//  HPSDR - High Performance Software Defined Radio
//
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


//  Copyright 2014  Phil Harman VK6PH

/*
	The maximum payload length in a UDP frame is 1444 bytes (without fragmentation).
	We use 4 bytes to hold the sequence number so 1440 bytes are avaialble for data.
	
	When the code detects that the frame is for the specified port then the MSB
	of the sequence number is received.  We then read the next 3 bytes to complete the 
	sequence number.  Hence at the end of the sequence number the byte_number is 2.
	
	We then accumulate 6 bytes to form a 48 bit value i.e. 24 bit + 24 bit sample.
	At the end of the accumulation the byte_number will be 8 in which case we need to save the sample 
	in the FIFO by setting fifo_wrreq true.  Only write to the fifo if not full.
	
*/

/*

	Need to be sure we get all 1444 bytes so I&Q does not get out of sequence. 
	Force 1440 I&Q bytes into FIFO irrespective of length of actual packet.
	What action to take if full - don't write to FIFO but keep reading data ready for next packet.
	What action to take if sequence number error?  prevent Tx ?
	Can we check packet length before we start processing and ignore if short/long?
	
*/

module byte_to_48bits
			( 	input clock,
				input run,
				input [15:0]to_port,
				input udp_rx_active,
				input [7:0] udp_rx_data,
				input full,
				input frame_done,			// 2026-11: end of the Ethernet frame
				input frame_good,			//          FCS correct
			   output fifo_wrreq,
				output drop,					// 2026-11: one clock per sample dropped because the FIFO was full
				output [15:0] bad_packets,	// 2026-11: packets dropped because of a bad FCS
				output [47:0] data_out
			);

parameter [15:0] port;

// 2026-11: samples of this packet are kept in a staging buffer and written to the
// FIFO only when the FCS of the frame is correct; a damaged packet is dropped.
reg            s_wr = 1'b0;
reg [47:0]  s_data = 48'd0;
stage_commit #(.W(48), .AB(8)) stage_inst (
	.clock(clock), .in_wr(s_wr), .in_data(s_data), .frame_done(frame_done), .frame_good(frame_good),
	.full(full), .out_wr(fifo_wrreq), .out_data(data_out), .drop(drop), .bad_packets(bad_packets));
 

localparam IDLE = 1'd0,
			  PROCESS = 1'd1;
	
			
reg [10:0] byte_number;
reg [10:0] byte_counter;
reg [31:0] temp_Audio_sequence_number;
reg main =  0;

always @(posedge clock) begin
  
case (main)
	IDLE:	begin 
				if (udp_rx_active && run && to_port == port) begin
					temp_Audio_sequence_number[31:24] <= udp_rx_data;
					byte_counter <= 0;
					byte_number <= 0;
					main <= PROCESS;
				end
			end 
			
	PROCESS: begin
	
			case (byte_number)

					  0: begin 
								temp_Audio_sequence_number[23:16] <= udp_rx_data;
								byte_number <= 1;
						  end
					  1: begin 
								temp_Audio_sequence_number[15:8] <= udp_rx_data;
								byte_number <= 2;
						  end
					  2: begin 
								temp_Audio_sequence_number[7:0] <= udp_rx_data;
								byte_number <= 3;
						  end	
					  3: begin
								s_wr <= 0;							// have sequence number so now save the I&Q data
								s_data[47:40] <= udp_rx_data;
								byte_number <= 4;
						  end	
					  4: begin 
								s_data[39:32] <= udp_rx_data;
								byte_number <= 5;
						  end
					  5: begin 
								s_data[31:24] <= udp_rx_data;
								byte_number <= 6;
						  end
					  6: begin 
								s_data[23:16] <= udp_rx_data;
								byte_number <= 7;
						  end	
					  7: begin 
								s_data[15:8] <= udp_rx_data;
								byte_number <= 8;
						  end							
					  8: begin 
								s_data[7:0] <= udp_rx_data;
								if(byte_counter == 240) begin	// MUST get 1440 bytes = 240 x 48 bit I&Q samples.
									byte_counter <= 0;
									byte_number <= 0;
									if (!udp_rx_active)  		// only return to IDLE state when udp_rx_active has dropped
											main <= IDLE;
								end
								else begin
									s_wr <= 1'b1;			// 2026-11: into the staging buffer; the FIFO gets it after the FCS check
									byte_number <= 3;
									byte_counter <= byte_counter + 11'd1;
								end 
						  end
						  
			default:  byte_number <= 0;			
			
			endcase // byte_number	

		end 
	
endcase  // main  
  

  
end 

endmodule			