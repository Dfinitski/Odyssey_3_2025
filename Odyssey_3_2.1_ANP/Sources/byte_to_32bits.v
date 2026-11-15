//-----------------------------------------------------------------------------
//                          byte_to_32bits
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
	
	We then accumulate 4 bytes to form a 32 bit value i.e. 16 bit + 16 bit sample.
	At the end of the accumulation the byte_number will be 6 in which case we need to save the sample 
	in the FIFO by setting fifo_wrreq true.  Only write to the fifo if not full.
	
*/

module byte_to_32bits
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
				output [31:0] data_out,
				output reg sequence_error
			);

parameter [15:0] port;

// 2026-11: samples of this packet are kept in a staging buffer and written to the
// FIFO only when the FCS of the frame is correct; a damaged packet is dropped.
reg            s_wr = 1'b0;
reg [31:0]  s_data = 32'd0;
stage_commit #(.W(32), .AB(6)) stage_inst (
	.clock(clock), .in_wr(s_wr), .in_data(s_data), .frame_done(frame_done), .frame_good(frame_good),
	.full(full), .out_wr(fifo_wrreq), .out_data(data_out), .drop(drop), .bad_packets(bad_packets));
 	

localparam IDLE = 1'd0,
			  PROCESS = 1'd1;
			
reg [31:0] temp_Audio_sequence_number = 0;
reg [10:0] byte_number = 0;
reg [10:0] byte_counter = 0;
reg main = 0;


always @(posedge clock)
begin
case (main)
	IDLE:
	begin 
		if (udp_rx_active && run && to_port == port) begin
			temp_Audio_sequence_number[31:24] <= udp_rx_data;
			byte_counter <= 0;
			byte_number <= 0;
			main <= PROCESS;
		end
	end 
			
	PROCESS: 
	begin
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
				s_data[31:24] <= udp_rx_data;
				byte_number <= 4;
		  end	
	  4: begin 
				s_data[23:16] <= udp_rx_data;
				byte_number <= 5;
		  end
	  5: begin 
				s_data[15:8] <= udp_rx_data;
				byte_number <= 6;
		  end
	  6: begin 
				s_data[7:0] <= udp_rx_data;
				if(byte_counter == 64) begin	// MUST get 64 = 64 x 32 bit I&Q samples.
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
  
 // if (byte_number == 11'd4) Audio_sequence_number <= temp_Audio_sequence_number;
 sequence_error <= 0;
  
end 

endmodule			

//-----------------------------------------------------------------------------
// stage_commit (2026-11, Odyssey-3), also used by byte_to_48bits
// Collects the samples of one received packet in one of two banks; at the end
// of the Ethernet frame (frame_done) the bank is copied to the FIFO if the FCS
// was correct (frame_good), otherwise it is dropped. Two banks, so the next
// packet can be received while the previous one is copied (one word per clock).
//-----------------------------------------------------------------------------
module stage_commit #(parameter W = 32, parameter AB = 6) (
	input              clock,
	input              in_wr,
	input      [W-1:0] in_data,
	input              frame_done,
	input              frame_good,
	input              full,
	output reg         out_wr = 1'b0,
	output reg [W-1:0] out_data = {W{1'b0}},
	output reg         drop = 1'b0,
	output reg [15:0]  bad_packets = 16'd0
);
localparam N = (1 << AB);
reg [W-1:0] ram [0:2*N-1];
reg         wbank   = 1'b0;
reg  [AB:0] wcnt    = {(AB+1){1'b0}};     // samples written into the current bank
reg         copying = 1'b0;
reg         rbank   = 1'b0;
reg  [AB:0] rcnt    = {(AB+1){1'b0}};     // samples to copy
reg  [AB:0] ridx    = {(AB+1){1'b0}};
reg         rd_valid = 1'b0;
reg [W-1:0] rd_q;
wire        commit  = frame_done && (wcnt != 0);

always @(posedge clock) begin
	// receive into the current bank (more than N samples per packet are ignored)
	if (in_wr && wcnt != N) begin
		ram[{wbank, wcnt[AB-1:0]}] <= in_data;
		wcnt <= wcnt + 1'b1;
	end
	// end of frame: commit or drop this bank, switch to the other one
	if (commit) begin
		if (frame_good) begin
			copying <= 1'b1;
			rbank   <= wbank;
			rcnt    <= wcnt;
			ridx    <= 0;
		end
		else bad_packets <= bad_packets + 16'd1;
		wbank <= ~wbank;
		wcnt  <= 0;
	end
	// copy to the FIFO, one word per clock (RAM read latency 1)
	rd_valid <= 1'b0;
	if (copying && !(commit && frame_good)) begin
		if (ridx != rcnt) begin
			rd_q     <= ram[{rbank, ridx[AB-1:0]}];
			rd_valid <= 1'b1;
			ridx     <= ridx + 1'b1;
		end
		else copying <= 1'b0;
	end
	out_wr   <= rd_valid & !full;
	drop     <= rd_valid &  full;
	out_data <= rd_q;
end
endmodule
