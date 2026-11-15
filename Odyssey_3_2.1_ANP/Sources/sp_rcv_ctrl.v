//-----------------------------------------------------------------------------
//                          sp_rcv_ctrl.v
//-----------------------------------------------------------------------------
//  Wideband capture control (Odyssey-3).
//
//  2026-11: the block length is now exactly nwords = packets per frame x 512,
//  the number of samples sdr_send reads for one wideband frame. Before, the
//  FIFO was written until full (4096 words) whatever the program asked for:
//  with more than 8 packets per frame the readout ran past the end of the
//  block, read stale words from the empty FIFO and then fresh samples that
//  had been written meanwhile, i.e. one frame was made of pieces from
//  different moments -> broadband splatter, the floor jumped up at random
//  (depending on how the DDC packets were interleaved with the wideband ones).
//  With fewer than 8 packets the FIFO was not emptied and the next frame
//  re-used the rest of an old capture.
//
//  Writes nwords consecutive ADC samples once the FIFO is empty, then waits
//  until sdr_send has read them all (FIFO empty again).
//-----------------------------------------------------------------------------

module sp_rcv_ctrl (clk, reset, sp_fifo_wrempty, sp_fifo_wrfull, nwords, write, have_sp_data);
input  wire        clk;
input  wire        reset;
input  wire        sp_fifo_wrempty;
input  wire        sp_fifo_wrfull;
input  wire [14:0] nwords;            // 512 .. 16384
output wire        write;
output wire        have_sp_data;

reg        state    = 1'b0;
reg        wrenable = 1'b0;
reg [14:0] count    = 15'd0;

always @(posedge clk)
begin
	if (reset) begin
		wrenable <= 1'b0;
		state    <= 1'b0;
		count    <= 15'd0;
	end
	else case (state)
	1'b0: begin
		count <= 15'd0;
		if (sp_fifo_wrempty) begin            // previous block read out completely
			wrenable <= 1'b1;
			state    <= 1'b1;
		end
	end
	1'b1: begin
		count <= count + 15'd1;               // one word written per clock while wrenable
		if (count == nwords - 15'd1 || sp_fifo_wrfull) begin
			wrenable <= 1'b0;                  // this was the last word of the block
			state    <= 1'b0;
		end
	end
	endcase
end

assign write        = wrenable;
assign have_sp_data = !wrenable;              // block complete, ready to be sent

endmodule
