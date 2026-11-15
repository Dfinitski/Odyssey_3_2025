/*

Format changed to match Protocol Discussion paper 5 Dec 2014


 This is priority C&C data from the hardware. It is sent whenever data changes and every **mS	

			The format is as follows:
		 RAM Byte Data
				0	Seq #							[31:24]
				1	Seq #							[23:16]
				2	Seq #							[15:8]
				3	Seq #							[7:0]
			0	4	Bits - PTT, Dot, Dash	[0] = PTT, [1] = Dot, [2] = Dash, [3] = new_frequency, [4] = locked_10MHz
			1	5	Bits - ADC Overload		[0] = ADC0…[7] = ADC7
			2	6	Exciter Power 0			[15:8]
			3	7	Exciter Power 0			[7:0]
			4	8	Exciter Power 1			[15:8]
			5	9	Exciter Power 1			[7:0]
			6	10	Exciter Power 2			[15:8]
			7	11	Exciter Power 2			[7:0]
			8	12	Exciter Power 3			[15:8]
			9	13	Exciter Power 3			[7:0]
			10	14	Forward Power - Alex 0 	[15:8]  (Set to zero if Alex not selected)
			11	15	Forward Power - Alex 0 	[7:0]   (Set to zero if Alex not selected)
			12	16	Forward Power - Alex 1	[15:8]
			13	17	Forward Power - Alex 1	[7:0]
			14	18	Forward Power - Alex 2	[15:8]
			15	19	Forward Power - Alex 2	[7:0]
			16	20	Forward Power - Alex 3	[15:8]
			17	21	Forward Power - Alex 3	[7:0]
			18	22	Reverse Power - Alex 0 	[15:8]  (Set to zero if Alex not selected)
			19	23	Reverse Power - Alex 0 	[7:0]   (Set to zero if Alex not selected)
			20	24	Reverse Power - Alex 1	[15:8]
			21	25	Reverse Power - Alex 1	[7:0]
			22	26	Reverse Power - Alex 2	[15:8]
			23	27	Reverse Power - Alex 2	[7:0]
			24	28	Reverse Power - Alex 3	[15:8]
			25	29	Reverse Power - Alex 3	[7:0]
			
			RAM 26 to 44 and Bytes 30 to 48 currently not used.

			45	49	Supply Volts				[15:8]
			46	50	Supply Volts				[7:0]
			47	51	User ADC3					[15:8]
			48	52	User ADC3					[7:0]
			49	53	User ADC2					[15:8]
			50	54	User ADC2					[7:0]
			51	55	User ADC1					[15:8]
			52	56	User ADC1					[7:0]
			53	57	User ADC0					[15:8]
			54	58	User ADC0					[7:0]
			55	59	Bits - User logic in		[0] = IO0….[7] = IO7


2018  Mar 28 - Added FPGA_PTT input, if set then update rate = 1mS so the FW & REV data is 
				   received by Thetis fast enough to calculate SWR. 
							
*/

module CC_encoder (
							input clock,					// tx_clock  125MHz
							input ACK,
							input PTT,
							input Dot,
							input Dash,
							input frequency_change[0:NR-1], 
							input locked_10MHz,
							input ADC0_overload,
							input ADC1_overload,
							input [15:0]Exciter_power,
							input [15:0]FWD_power,
							input [15:0]REV_power,
							input [15:0]Supply_volts,
							input [15:0]User_ADC1,
							input [15:0]User_ADC2,
							input [7:0] User_IO,
							input FPGA_PTT,
							input [15:0] Debug_data,
							// 2026-11: buffer status (see Odyssey.v, "Buffer status")
							input [15:0] TX_level,
							input [15:0] TX_underflows,
							input [15:0] TX_dropped,
							input [15:0] SPK_level,
							input [15:0] SPK_fades,
							input [15:0] SPK_empty_reads,
							input [15:0] SPK_dropped,
							input [7:0]  Buf_flags,
							input [7:0]  PLL_IF_losses,		// 2026-11: packet byte 51
							input [7:0]  Codec_words,		// 2026-11: packet byte 52
							input [15:0] HP_dropped,		// 2026-11: packet bytes 16-17
							input [15:0] SPK_bad_packets,	//          18-19
							input [15:0] IQ_bad_packets,	//          20-21
							input [15:0] FCS_errors,		//          24-25
							input [15:0] RXER_frames,		//          26-27
							input [15:0] Idle_errors,		// 2026-11: 8-9   PHY idle error count (line quality)
							input [15:0] PHY_rxer,			//          10-11 PHY receive error counter
							input [7:0]  EEE_lp,			//          12    link partner EEE advertisement
							input [7:0]  GBT_status,		//          13    1000BASE-T status bits
							input [15:0] PHY_clk_dev,		// 2026-11: 53-54 PHY_CLK125 frequency deviation, Hz/8 signed
							input [15:0] Ref_dev,			// 2026-11: 28-29 10 MHz reference vs C122, Hz signed; 0x8000 = no input
						
							output reg [7:0] CC_data[0:55],
							output reg ready
							
							);
							
parameter update_rate = 200; 					// number of mS between updates if no change in data	
parameter NR;

// move all C&C data to tx_clock domain

reg [7:0] memory[0:56];    // 57 by 8 bit ram
reg [7:0] temp[0:56];
//reg [7:0] previous[0:2];
reg 		 new_frequency;
reg [$clog2(NR)-1:0] x;

// initial clear of all RAM
reg [6:0] t;
initial
for (t = 0; t < 57; t++)
begin 
	memory[t] = 8'd0;
	temp[t]   = 8'd0;
end
	

always @ (posedge clock)
begin 

	begin 
			if (frequency_change[0] || frequency_change[1] ) 		// this is from Rx clock domain!!
				new_frequency <= 1'b1;
			else new_frequency <= 0;	
	end

	{memory[0],    temp[0]}  <=  {temp[0],  3'b0, locked_10MHz, new_frequency, Dash, Dot, PTT};  // sent in real time
	{memory[1],    temp[1]}  <=  {temp[1],  6'b0, ADC1_overload, ADC0_overload};
	{memory[2],    temp[2]}  <=  {temp[2],  Exciter_power[15:8]};
	{memory[3],    temp[3]}	 <=  {temp[3],  Exciter_power[7:0]};		
	// 2026-11: line diagnostics (packet bytes 8..13)
	{memory[4],   temp[4]}   <= {temp[4],   Idle_errors[15:8]};
	{memory[5],   temp[5]}   <= {temp[5],   Idle_errors[7:0]};
	{memory[6],   temp[6]}   <= {temp[6],   PHY_rxer[15:8]};
	{memory[7],   temp[7]}   <= {temp[7],   PHY_rxer[7:0]};
	{memory[8],   temp[8]}   <= {temp[8],   EEE_lp};
	{memory[9],   temp[9]}   <= {temp[9],   GBT_status};
	{memory[10],  temp[10]}  <= {temp[10],  FWD_power[15:8]};
	{memory[11],  temp[11]}  <= {temp[11],  FWD_power[7:0]};
	// 2026-11: receive errors (packet bytes 16-21, 24-27)
	{memory[12],  temp[12]}  <= {temp[12],  HP_dropped[15:8]};
	{memory[13],  temp[13]}  <= {temp[13],  HP_dropped[7:0]};
	{memory[14],  temp[14]}  <= {temp[14],  SPK_bad_packets[15:8]};
	{memory[15],  temp[15]}  <= {temp[15],  SPK_bad_packets[7:0]};
	{memory[16],  temp[16]}  <= {temp[16],  IQ_bad_packets[15:8]};
	{memory[17],  temp[17]}  <= {temp[17],  IQ_bad_packets[7:0]};
	{memory[20],  temp[20]}  <= {temp[20],  FCS_errors[15:8]};
	{memory[21],  temp[21]}  <= {temp[21],  FCS_errors[7:0]};
	{memory[22],  temp[22]}  <= {temp[22],  RXER_frames[15:8]};
	{memory[23],  temp[23]}  <= {temp[23],  RXER_frames[7:0]};
	{memory[18],  temp[18]}  <= {temp[18],  REV_power[15:8]};
	{memory[19],  temp[19]}  <= {temp[19],  REV_power[7:0]};	
	
	// RAM 20 - 44 not presently used - intialised to zero
	{memory[26],  temp[26]}  <= {temp[26],  Debug_data[15:8]};
	{memory[27],  temp[27]}  <= {temp[27],  Debug_data[7:0]};
	// 2026-11: buffer status, packet bytes 32..47 (memory 28..43), big endian
	{memory[28],  temp[28]}  <= {temp[28],  TX_level[15:8]};
	{memory[29],  temp[29]}  <= {temp[29],  TX_level[7:0]};
	{memory[30],  temp[30]}  <= {temp[30],  TX_underflows[15:8]};
	{memory[31],  temp[31]}  <= {temp[31],  TX_underflows[7:0]};
	{memory[32],  temp[32]}  <= {temp[32],  TX_dropped[15:8]};
	{memory[33],  temp[33]}  <= {temp[33],  TX_dropped[7:0]};
	{memory[34],  temp[34]}  <= {temp[34],  SPK_level[15:8]};
	{memory[35],  temp[35]}  <= {temp[35],  SPK_level[7:0]};
	{memory[36],  temp[36]}  <= {temp[36],  SPK_fades[15:8]};
	{memory[37],  temp[37]}  <= {temp[37],  SPK_fades[7:0]};
	{memory[38],  temp[38]}  <= {temp[38],  SPK_empty_reads[15:8]};
	{memory[39],  temp[39]}  <= {temp[39],  SPK_empty_reads[7:0]};
	{memory[40],  temp[40]}  <= {temp[40],  SPK_dropped[15:8]};
	{memory[41],  temp[41]}  <= {temp[41],  SPK_dropped[7:0]};
	{memory[42],  temp[42]}  <= {temp[42],  Buf_flags};
	{memory[43],  temp[43]}  <= {temp[43],  8'h09};			// status layout version 9 (+ 10 MHz reference deviation 28, 29)
	
	{memory[45],  temp[45]}  <= {temp[45],  Supply_volts[15:8]}; 								
	{memory[46],  temp[46]}  <= {temp[46],  Supply_volts[7:0]}; 
	
	// RAM 47 - 48: codec diagnostics (2026-11), RAM 49 - 50 not used
	{memory[47],  temp[47]}  <= {temp[47],  PLL_IF_losses};
	{memory[48],  temp[48]}  <= {temp[48],  Codec_words};
	{memory[24],  temp[24]}  <= {temp[24], Ref_dev[15:8]};			// 2026-11: bytes 28, 29
	{memory[25],  temp[25]}  <= {temp[25], Ref_dev[7:0]};
	{memory[49],  temp[49]}  <= {temp[49], PHY_clk_dev[15:8]};		// 2026-11: bytes 53, 54
	{memory[50],  temp[50]}  <= {temp[50], PHY_clk_dev[7:0]};
	{memory[51],  temp[51]}  <= {temp[51], User_ADC2[15:8]};
	{memory[52],  temp[52]}  <= {temp[52], User_ADC2[7:0]};
	{memory[53],  temp[53]}  <= {temp[53], User_ADC1[15:8]};		// User_ADC1 input 
	{memory[54],  temp[54]}  <= {temp[54], User_ADC1[7:0]};							
	{memory[55],  temp[55]}  <= {temp[55],  User_IO};				// sent in real time
				   memory[56]   <= 8'd0;  									// spare
end	
	
// set ready flag when C&C data changes. Clear flag when ACK received


reg [2:0]  state = 0;
reg [5:0]  count = 0;
reg [25:0] counter = 0;

// 2026-11: update period in clocks of 125 MHz.
//   transmitting: 50 ms (6,250,000 clocks), as before
//   receiving:    500 ms (62,500,000 clocks) = 2 status packets per second
// Before, the receive period was update_rate (50) x 6,250,000 = 312,500,000
// clocks (2.5 s) compared against a 25-bit counter (max 33,554,431): the
// counter could never reach it, so during receive the status packet (and the
// diagnostics in it) was never sent at all.
wire [25:0] period = FPGA_PTT ? 26'd6_250_000 : 26'd62_500_000;

always @ (posedge clock)	
begin
   case(state)	
   0: if (counter >= period) 
	   begin 
		   counter <= 26'd0;
		   state <= 1;	  
	   end
	   else counter <= counter + 26'd1;
	//
	1: begin  	
		   for (count = 0; count < 6'd56; count = count + 6'd1) // update all status (56 bytes)
			   CC_data[count] <= memory[count];
			state <= 2;
		end 
	//	
	2: begin 
			ready <= 1'b1;
			if (ACK) 
			begin 
				ready <= 1'b0;
				state <= 0;
			end
		end 

default: state <= 0;
endcase 

end



endmodule
												
