/*

--------------------------------------------------------------------------------
This library is free software; you can redistribute it and/or
modify it under the terms of the GNU Library General Public
License as published by the Free Software Foundation; either
version 2 of the License, or (at your option) any later version.
This library is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
Library General Public License for more details.
You should have received a copy of the GNU Library General Public
License along with this library; if not, write to the
Free Software Foundation, Inc., 51 Franklin St, Fifth Floor,
Boston, MA  02110-1301, USA.
--------------------------------------------------------------------------------


---------------------------------------------------------------------------------
	Copywrite (C) Phil Harman VK6PH May 2014
---------------------------------------------------------------------------------
	
	The code implements an Iambic CW keyer.  The following features are supported:
		
		* Variable speed control from 1 to 60 WPM
		* Dot and Dash memory
		* Straight, Bug, Iambic Mode A or B Modes
		* Variable character weighting
		* Automatic Letter spacing
		* Paddle swap
		
	Dot and Dash memory works by registering an alternative paddle closure whilst a paddle is pressed.
	The alternate paddle closure can occur at any time during a paddle closure and is not limited to being 
	half way through the current dot or dash. This feature could be added if required.
	
	In Straight mode, closing the DASH paddle will result in the output following the input state.  This enables a 
	straight morse key or external Iambic keyer to be connected.
	
	In Bug mode closing the dot paddle will send repeated dots.
	
	The CWX input simply cases the output to follow the input and is intended for use with PC keyboard to CW programs.
	
	The difference between Iambic Mode A and B lies in what the keyer does when both paddles are released. In Mode A the 
	keyer completes the element being sent when both paddles are released. In Mode B the keyer sends an additional
	element opposite to the one being sent when the paddles are released. 
	
	This only effects letters and characters like C, period or AR. The following diagram shows the difference between 
	sending the character C in each mode.
	
	Mode A
	
					------													         --------------
	Dash Paddle   	  |												           |				
						  -------------------------------------------------
					  
					  
	Dot Paddle ----------                                              --------------
							  |											            |
				            ---------------------------------------------
				         
	Keyer Output 	  ------------      ----      -------------      ----
						 |            |    |    |    |             |    |    |
					-----             ----      ----               ----      ------------
				         
				         
	Mode B
	
					------										      --------------
	Dash Paddle   	  |									        |				
						  -------------------------------------
					  
					  
	Dot Paddle 	---------                                  --------------
							   |								   		 |
				             ---------------------------------
				         
	Keyer Output 	   -------------      ----      -------------      ----
						  |             |    |    |    |             |    |    |
					 ----               ----      ----               ----      ------------			         
	
	
	Automatic Letter Space works as follows: When enabled, if you pause for more than one dot time between a dot or dash
	the keyer will interpret this as a letter-space and will not send the next dot or dash until the letter-space time has been met.
	The normal letter-space is 3 dot periods. The keyer has a paddle event memory so that you can enter dots or dashes during the
	inter-letter space and the keyer will send them as they were entered. 

	Speed calculation -  Using standard PARIS timing, dot_period(mS) = 1200/WPM
	
	Changes:
	
	2014 May 8 	- First release
	     N0v 14 - Added individual inputs for iambic and keyer_mode
	2026 Oct    - Odyssey-3 (N7DDC) fixes:
	             * KEY_DOT/KEY_DASH are asynchronous to this clock and came in with no
	               synchronizer and no debounce. Contact bounce at release was read in
	               DOTHELD/DASHHELD as a new press (extra dot or dash), and a pin changing
	               near the clock edge could send key_state to a wrong state.
	               Now: 2-FF synchronizer + debounce (key must be stable for DEBOUNCE_MS).
	             * All C&C inputs (speed, weight, mode, swap, ...) are synchronized too.
	             * "delay == limit" became "delay >= limit". When the speed was raised
	               during an element the limit dropped below delay and the counter ran to
	               wrap-around: the key (and the carrier) stayed on for seconds.
	             * cw_speed 0 is treated as 1 WPM (no divide by zero), weight 0 as 50.
*/

module iambic (
				input clock,					
				input [5:0] cw_speed,			// 1 to 60 WPM
				input iambic,						// 0 = straight/bug,  1 = Iambic 
				input keyer_mode,					// 0 = Mode A, 1 = Mode B
				input [7:0] weight, 				// 33 to 66, nominal is 50
				input letter_space,				// 0 = off, 1 = on
				input dot_key,						// dot paddle  input, active high
				input dash_key,					// dash paddle input, active high
				input CWX,						   // CW data from PC active high
				input paddle_swap,				// swap if set
				output reg keyer_out = 1'b0	// keyer output, active high
				);

parameter   clock_speed = 30;					// clock speed in kHz. Don't use < 10kHz
parameter   DEBOUNCE_MS = 3;					// paddle must be stable this long (ms)

localparam 	LOOP 		= 0,
			PREDOT      = 1,
			PREDASH     = 2,
			SENDDOT 		= 3,
			SENDDASH		= 4,
			DOTDELAY 	= 5,
			DASHDELAY 	= 6,
			DOTHELD 		= 7,
			DASHHELD 	= 8,
			LETTERSPACE = 9;	

localparam  DELAYDOT 	= clogb2(1200 * clock_speed);          // bits for dot delay at 1 WPM
localparam  DELAYDASH 	= clogb2(1200 * clock_speed * 6);      // bits for dash delay, weight up to 100
localparam  DB_COUNT    = DEBOUNCE_MS * clock_speed;           // debounce length in clocks
localparam  DB_BITS     = clogb2(DB_COUNT);

//--------------------------------------------------------------------------
// Synchronize everything that comes from other clock domains / pins
//--------------------------------------------------------------------------
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
reg [2:0] key_s1 = 0;
reg [2:0] key_s2 = 0;
always @(posedge clock) begin
	key_s1 <= {CWX, dash_key, dot_key};
	key_s2 <= key_s1;
end

reg [5:0] speed_s1 = 6'd1, speed_s2 = 6'd1, speed_r = 6'd1;
reg [7:0] weight_s1 = 8'd50, weight_s2 = 8'd50, weight_r = 8'd50;
reg [3:0] ctl_s1 = 0, ctl_s2 = 0;
always @(posedge clock) begin
	speed_s1  <= cw_speed;   speed_s2  <= speed_s1;
	weight_s1 <= weight;     weight_s2 <= weight_s1;
	if (speed_s1 == speed_s2)   speed_r  <= (speed_s2 == 6'd0) ? 6'd1 : speed_s2;   // take only a stable value
	if (weight_s1 == weight_s2) weight_r <= (weight_s2 == 8'd0) ? 8'd50 :
	                                        (weight_s2 > 8'd100) ? 8'd100 : weight_s2;
	ctl_s1 <= {paddle_swap, letter_space, keyer_mode, iambic};
	ctl_s2 <= ctl_s1;
end

wire swap_r     = ctl_s2[3];
wire lspace_r   = ctl_s2[2];
wire mode_r     = ctl_s2[1];
wire iambic_r   = ctl_s2[0];
wire cwx_r      = key_s2[2];

// debounce: output follows the input only after it has been stable for DB_COUNT clocks
reg dot_db = 0, dash_db = 0;
reg [DB_BITS-1:0] dot_cnt = 0, dash_cnt = 0;
always @(posedge clock) begin
	if (key_s2[0] == dot_db)          dot_cnt <= 0;
	else if (dot_cnt >= DB_COUNT-1)   begin dot_db <= key_s2[0]; dot_cnt <= 0; end
	else                              dot_cnt <= dot_cnt + 1'b1;

	if (key_s2[1] == dash_db)         dash_cnt <= 0;
	else if (dash_cnt >= DB_COUNT-1)  begin dash_db <= key_s2[1]; dash_cnt <= 0; end
	else                              dash_cnt <= dash_cnt + 1'b1;
end

reg dot_memory = 0;
reg dash_memory = 0;	
reg [4:0] key_state = 0;	
reg  [DELAYDASH-1:0] delay = 0;
reg  [DELAYDOT-1:0]  dot_delay = 0;
reg  [DELAYDASH-1:0] dash_delay = 0;

// registered: the divider has a whole clock period (20 us at 48 kHz)
wire [31:0] dot_calc  = (1200 * clock_speed) / speed_r;
wire [31:0] dash_calc = (dot_delay * 3 * weight_r) / 50;	// will be 3 * dot length at standard weight
always @(posedge clock) begin
	dot_delay  <= dot_calc[DELAYDOT-1:0];
	dash_delay <= dash_calc[DELAYDASH-1:0];
end

// swap paddles if set
wire dot, dash;
assign dot 	= swap_r ? dash_db : dot_db;
assign dash = swap_r ? dot_db  : dash_db;

always @ (posedge clock)
begin
case (key_state)
// wait for key press
LOOP:
	begin
		 delay <= 0;
		 if(!iambic_r) begin						// Straight/External key or bug
			if (dash)									// send manual dashes
				keyer_out <= 1'b1;
			else if (dot)								// and automatic dots
				key_state <= PREDOT;
			else keyer_out <= cwx_r;				// neither so use CWX
		end
		else begin
			if (dot) 
				key_state <= PREDOT;
			else if (dash)
				key_state <= PREDASH;
			else keyer_out <= cwx_r;				// neither so use CWX ext CW digital input
		end 	
	end 

PREDOT:						// need to clear any pending dots or dashes 
	begin 
		clear_memory;
		delay <= 0;
		key_state <= SENDDOT;
	end 

PREDASH:
	begin
		clear_memory;
		delay <= 0;
		key_state <= SENDDASH;
	end 

// dot paddle  pressed so set keyer_out high for time dependant on speed
// also check if dash paddle is pressed during this time
SENDDOT:
   	begin 
	keyer_out <= 1'b1;
		if (delay >= dot_delay)begin
			delay <= 0;
			keyer_out <= 1'b0;
			key_state <= DOTDELAY;				// add inter-character spacing of one dot length
		end
		else delay <= delay  + 1'b1;
	// if Mode A and both paddels are relesed then clear dash memory
	if (mode_r == 0) begin	
		if (!dot & !dash)
				dash_memory <= 0;
	end	
	else if (dash)							// set dash memory
		dash_memory <= 1'b1;
   end

// dash paddle pressed so set keyer_out high for time dependant on 3 x dot delay and weight
// also check if dot paddle is pressed during this time 
SENDDASH:
	begin
	keyer_out <= 1'b1;
		if (delay >= dash_delay) begin
			delay <= 0;
			keyer_out <= 1'b0;
			key_state <= DASHDELAY;				// add inter-character spacing of one dot length
		end
		else delay <= delay  + 1'b1;
	// if Mode A and both padles are relesed then clear dot memory
	if (mode_r == 0 ) begin	
		if (!dot & !dash)
				dot_memory <= 0;
	end
	else if (dot)								// set dot memory  
		dot_memory <= 1'b1;
	end

// add dot delay at end of the dot and check for dash memory, then check if paddle still held
DOTDELAY:
	begin
		keyer_out <= 1'b0;
		if (delay >= dot_delay) begin
			delay <= 0;
			if(!iambic_r) 								// just return if in bug mode
				key_state <= LOOP;
			else if (dash_memory) 					// dash has been set during the dot so service
				key_state <= PREDASH;
			else key_state <= DOTHELD;				// dot is still active so service
		end
		else delay <= delay  + 1'b1;
	if (dash)												// set dash memory
		dash_memory <= 1'b1;
	end

// add dot delay at end of the dash and check for dot memory, then check if paddle still held
DASHDELAY:
	begin
		keyer_out <= 1'b0;
		if (delay >= dot_delay) begin
			delay <= 0;
			if (dot_memory)							// dot has been set during the dash so service
				key_state <= PREDOT;
			else key_state <= DASHHELD;			// dash is still active so service
		end
		else delay <= delay  + 1'b1;
		if (dot)											// set dot memory 
			dot_memory <= 1'b1;
	end

// check if dot paddle is still held, if so repeat the dot. Else check if Letter space is required	
DOTHELD:
	begin
		delay <= 0;
		if (dot) 										// dot has been set during the dash so service
			key_state <= PREDOT;
		else if (dash)  								// has dash paddle been pressed
			key_state <= PREDASH;
		else if (lspace_r) begin					// Letter space enabled so clear any pending dots or dashes 
			clear_memory;
			key_state <= LETTERSPACE;
		end 
		else key_state <= LOOP;
	end

// check if dash paddle is still held, if so repeat the dash. Else check if Letter space is required		
DASHHELD:
	begin
		delay <= 0;
		if (dash) 										// dash has been set during the dot so service
			key_state <= PREDASH;
		else if (dot) 									// has dot paddle been pressed
			key_state <= PREDOT;
		else if (lspace_r) begin					// Letter space enabled so clear any pending dots or dashes
			clear_memory;
			key_state <= LETTERSPACE;
		end
		else key_state <= LOOP;
	end 

// Add letter space (3 x dot delay) to end of character and check if a paddle is pressed during this time. 
// Actually add 2 x dot_delay since we already have a dot delay at the end of the character.
LETTERSPACE:
	begin
		keyer_out <= 1'b0;
		if (delay >= {dot_delay, 1'b0}) begin	
			delay <= 0;
			if (dot_memory) 							// check if a dot or dash paddle was pressed during the delay.
				key_state <= PREDOT;
			else
			if (dash_memory) 
				key_state <= PREDASH;
			else key_state <= LOOP;					// no memories set so restart
		end
		else delay <= delay + 1'b1;
		// save any key presses during the letter space delay
		if (dot)   dot_memory <= 1'b1;
		if (dash) dash_memory <= 1'b1;
	end  

default: begin key_state <= LOOP; keyer_out <= 1'b0; delay <= 0; end
endcase
end

task clear_memory;
begin 
	dot_memory  <= 0;
	dash_memory <= 0;
end
endtask	

function integer clogb2;
input [31:0] depth;
begin
  for(clogb2 = 0; depth > 0; clogb2 = clogb2 + 1)
  depth = depth >> 1;
end
endfunction

endmodule
