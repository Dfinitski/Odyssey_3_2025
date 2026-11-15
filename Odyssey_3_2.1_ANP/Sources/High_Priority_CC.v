// ***** need to check sequence error 

/*
	The maximum payload length in a UDP frame is 1444 bytes (without fragmentation).
	We use 4 bytes to hold the sequency number so 1440 bytes are avaialble for data.
	In which case we count the frame from 0 to 1443.
	
	When the code detects that the frame is for the High_Priority_CC port (1027) then the MSB
	of the sequence number is received.  We then read the next 3 bytes to complete the 
	sequence number.  Tt the end of the sequence number the byte_number is 3.
	
	Note that udp_rx_active will drop once the UDP packet has been received. In which case there is 
	no need to detect the end of packet. 
	
	
		 Byte Data
			0	Seq #	[31:24]
			1	Seq #	[23:16]
			2	Seq #	[15:8]
			3	Seq #	[7:0]
			4	Bits  [0] = run, [1] = PTT0…[4] = PTT3
			5	CWX0	[0] = CWX, [1] = Dot, [2] = Dash
			6	CWX1	[0] = CWX, [1] = Dot, [2] = Dash
			7	CWX2	[0] = CWX, [1] = Dot, [2] = Dash
			8	CWX3	[0] = CWX, [1] = Dot, [2] = Dash
			9	RX0 (Hz)/Mercury0 - Rx0	[31:24]
			10									[23:16]
			11									[15:8]
			12									[7:0]
			13	RX1/Mercury0 - Rx1		[31:24]
			14									[23:16]
			15									[15:8]
			16									[7:0]

        345	Tx0 Drive Level			0-255
	
	    1430 Alex 1						[47:40]  //Orion MkII uses a 48-bit Alex data word
		 1431 Alex 1						[39:32]
		 1432	Alex 0						[31:24]
		 1433	Alex 0						[23:16]
		 1434	Alex 0						[15:8]
		 1435	Alex 0						[7:0]
		 
       1442	Step Attenuator 1 		(0 - 31dB)
       1443	Step Attenuator 0 		(0 - 31dB)
	
	

*/


// 2026-11 (Odyssey-3): the packet is parsed into shadow registers and applied
// only when the Ethernet frame check sequence of the frame is correct
// (frame_done / frame_good from network.v). Before, every byte took effect as it
// arrived, so one bit error in a received frame could switch off PTT or run, or
// retune a receiver, until the next high priority packet (~1 ms of silence on
// the air, relay chatter, a crack in the speaker). Fields not present in a
// short packet keep their previous values.
module High_Priority_CC 
			( 	
				input clock,
				input [15:0] to_port,
				input udp_rx_active,
				input [7:0] udp_rx_data,
				input HW_timeout,
				input frame_done,             // 2026-11: end of the Ethernet frame
				input frame_good,             //          FCS correct (valid with frame_done)
			   output reg run = 1'b0,
				output reg PC_PTT = 1'b0,
				output reg CWX = 1'b0,
				output reg Dot = 1'b0,
				output reg Dash = 1'b0,
				output reg [31:0]Rx_frequency[0:NR-1] /* ramstyle = "logic" */,		
				output reg [31:0]Tx0_frequency = 32'd0,
				output reg [47:0]Alex_data = 48'd0,
				output reg  [7:0]drive_level = 8'd0,
				output reg  [4:0]Attenuator0 = 5'd0,
				output reg  [4:0]Attenuator1 = 5'd0,
				output reg  [7:0]Open_Collector = 8'd0,
				output reg  [7:0]User_Outputs = 8'd0,
				output reg  [7:0]Mercury_Attenuator = 8'd0,				
				output reg Alex_data_ready = 1'b0,
				output  HW_reset,
				output reg  [7:0]DLE_outputs = 8'd0,  // XVTR_enable & IO1 output
				output reg [15:0] dropped = 16'd0       // 2026-11: packets dropped (bad FCS)
			);

parameter port = 16'd1027;	
parameter NR;

localparam 
				IDLE = 1'd0,
				PROCESS = 1'd1;

reg [10:0] byte_number = 11'd0;
reg state = IDLE;
reg pend = 1'b0;                      // a packet has been parsed, waiting for frame_done

// shadow registers
reg [31:0] s_Rx_frequency[0:NR-1];
reg        s_run, s_PTT, s_CWX, s_Dot, s_Dash;
reg [31:0] s_Tx0_frequency;
reg [47:0] s_Alex_data;
reg  [7:0] s_drive_level, s_OC, s_User, s_Merc, s_DLE;
reg  [4:0] s_Att0, s_Att1;

wire rx_here = udp_rx_active && to_port == port;
wire start   = rx_here && state == IDLE;        // first byte (sequence MSB) of a packet

genvar i;
generate
for (i=0; i<NR; i=i+1) begin : rxloop
	always @(posedge clock)
	begin
		if (start) s_Rx_frequency[i] <= Rx_frequency[i];
		else if (rx_here && state == PROCESS)
			case (byte_number)
				i*4 + 9:	s_Rx_frequency [i][31:24] <= udp_rx_data; 
				i*4 + 10:	s_Rx_frequency [i][23:16] <= udp_rx_data;
				i*4 + 11:	s_Rx_frequency [i][15:8]  <= udp_rx_data;
				i*4 + 12:	s_Rx_frequency [i][7:0]   <= udp_rx_data; 
			endcase
		if (frame_done && pend && frame_good) Rx_frequency[i] <= s_Rx_frequency[i];
	end
end
endgenerate

always @(posedge clock)
begin
	Alex_data_ready <= 1'b0;

	// parse
	if (rx_here)
		case (state)
		IDLE:
			begin
				byte_number <= 11'd1;
				// unreceived fields keep the present values
				s_run <= run;  s_PTT <= PC_PTT;  s_CWX <= CWX;  s_Dot <= Dot;  s_Dash <= Dash;
				s_Tx0_frequency <= Tx0_frequency;  s_drive_level <= drive_level;
				s_DLE <= DLE_outputs;  s_OC <= Open_Collector;  s_User <= User_Outputs;  s_Merc <= Mercury_Attenuator;
				s_Alex_data <= Alex_data;  s_Att1 <= Attenuator1;  s_Att0 <= Attenuator0;
				state <= PROCESS;
			end 
		PROCESS:
			begin
				case (byte_number)
					4: begin  s_run <= udp_rx_data[0];  s_PTT <= udp_rx_data[1];  end
					5: begin  s_CWX <= udp_rx_data[0];  s_Dot <= udp_rx_data[1];  s_Dash <= udp_rx_data[2];  end
					329:	s_Tx0_frequency[31:24] <= udp_rx_data;
					330:	s_Tx0_frequency[23:16] <= udp_rx_data;					
					331:	s_Tx0_frequency[15:8]  <= udp_rx_data;
					332:	s_Tx0_frequency[7:0]   <= udp_rx_data;	
					345:	s_drive_level <= udp_rx_data;
					1400:	s_DLE  <= udp_rx_data;   // ANAN-8000DLE (XVTR_enable & user IO1 output)
					1401:	s_OC   <= udp_rx_data;
					1402:	s_User <= udp_rx_data;
					1403:	s_Merc <= udp_rx_data;	
					1430:	s_Alex_data[47:40] <= udp_rx_data;  // Rx1 filters high byte
					1431:	s_Alex_data[39:32] <= udp_rx_data;  // Rx1 filters low byte
					1432:	s_Alex_data[31:24] <= udp_rx_data;  // Tx filters high byte
					1433:	s_Alex_data[23:16] <= udp_rx_data;  // Tx filters low byte
					1434:	s_Alex_data[15:8]  <= udp_rx_data;  // Rx0 filters high byte
					1435:	s_Alex_data[7:0]   <= udp_rx_data;  // Rx0 filters low byte	
					1442:	s_Att1 <= udp_rx_data[4:0];
					1443:	s_Att0 <= udp_rx_data[4:0];
					default: if (byte_number > 11'd1443) state <= IDLE;  
				endcase  
				if (byte_number == 11'd4) pend <= 1'b1;          // run/PTT byte reached: worth applying
				byte_number <= byte_number + 11'd1;
			end
		endcase 
	else state <= IDLE;	

	// apply or drop at the end of the frame
	if (frame_done && pend) begin
		pend <= 1'b0;
		if (frame_good) begin
			run <= s_run;  PC_PTT <= s_PTT;  CWX <= s_CWX;  Dot <= s_Dot;  Dash <= s_Dash;
			Tx0_frequency <= s_Tx0_frequency;  drive_level <= s_drive_level;
			DLE_outputs <= s_DLE;  Open_Collector <= s_OC;  User_Outputs <= s_User;  Mercury_Attenuator <= s_Merc;
			Alex_data <= s_Alex_data;  Attenuator1 <= s_Att1;  Attenuator0 <= s_Att0;
			Alex_data_ready <= 1'b1;                       // as before: once per packet, data already valid
		end
		else dropped <= dropped + 16'd1;
	end

	if (HW_timeout) run <= 1'b0; 							// reset run if HW timeout (overrides)
end		

// inhibit HW_reset if Ethernet data stops 
assign HW_reset = (byte_number > 4  && udp_rx_active);	

endmodule
