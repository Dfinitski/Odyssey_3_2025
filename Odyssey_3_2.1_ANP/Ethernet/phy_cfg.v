// phy_cfg.v - KSZ9031RNX set-up over MDIO (Odyssey-3)
//
// One-shot after the PHY leaves reset: find the PHY address, write the RGMII pad
// skews, switch EEE advertisement off, advertise 1000BASE-T full duplex and
// restart auto-negotiation. After that, once a second, read the line diagnostics
// (1000BASE-T idle errors, receive error counter, link partner EEE) for the
// status packet. Nothing else is written to the PHY while running.
//
// 2026-11: RX_CLK pad skew 25 (+600 ps) instead of 15. Measured on the board with
// the (since removed) run-time skew control: the data eye spans S = -13 .. > +23
// (S = RX_CLK - 15 - (RXD - 7), 60 ps steps); 15 sat 0.78 ns from the edge, 25
// sits in the middle. EEE off: avoids low-power-idle wake-ups on the receive side.
module phy_cfg #(
  parameter [4:0]  DEF_ADDR  = 5'd3,
  parameter [15:0] DELAY     = 16'd8000,     // 100 ms at 80 kHz (after RESET_N high)
  parameter [15:0] SKEW_CTL  = 16'h0077,     // MMD2 reg4: RX_CTL[7:4] TX_CTL[3:0], 7 = 0 ps
  parameter [15:0] SKEW_RXD  = 16'h7777,     // MMD2 reg5: RXD3..RXD0
  parameter [15:0] SKEW_TXD  = 16'h7777,     // MMD2 reg6: TXD3..TXD0
  parameter [15:0] SKEW_CLK  = 16'h01F9      // MMD2 reg8: GTX_CLK[9:5] = 15 (0 ps), RX_CLK[4:0] = 25 (+600 ps)
)(
  input        clock,       // 80 kHz
  input        run,         // PHY out of reset (level)
  inout        mdio_pin,
  output       mdc_pin,
  output reg   done = 1'b0,
  output reg   found = 1'b0,
  output reg [4:0] phy_addr = DEF_ADDR,
  // line diagnostics, read from the PHY once a second
  output reg [15:0] idle_errors = 16'd0,   // IEEE reg 10 [7:0] (1000BASE-T idle error count, cleared by the read), accumulated
  output reg [15:0] phy_rxer = 16'd0,      // KSZ9031 reg 0x15, receive (symbol) error counter, accumulated
  output reg [7:0]  gbt_status = 8'd0,     // IEEE reg 10 [15:8]: 15 MS fault, 14 MS resolved (1 = master), 13 local rx OK, 12 remote rx OK
  output reg [7:0]  eee_lp = 8'd0          // MMD7 reg 61 [7:0]: link partner EEE advertisement (bit 2 = 1000BASE-T, bit 1 = 100BASE-TX)
);

localparam N_WR = 5'd30;

// {reg, value}
function [20:0] cfg;
  input [4:0] i;
  case (i)
  // FLP burst timing 16 ms (MMD 0 reg 4 = 0x0006, reg 3 = 0x1A80)
  5'd0 : cfg = {5'h0D, 16'h0000};  5'd1 : cfg = {5'h0E, 16'h0004};
  5'd2 : cfg = {5'h0D, 16'h4000};  5'd3 : cfg = {5'h0E, 16'h0006};
  5'd4 : cfg = {5'h0D, 16'h0000};  5'd5 : cfg = {5'h0E, 16'h0003};
  5'd6 : cfg = {5'h0D, 16'h4000};  5'd7 : cfg = {5'h0E, 16'h1A80};
  // RGMII pad skews, MMD 2
  5'd8 : cfg = {5'h0D, 16'h0002};  5'd9 : cfg = {5'h0E, 16'h0004};
  5'd10: cfg = {5'h0D, 16'h4002};  5'd11: cfg = {5'h0E, SKEW_CTL};
  5'd12: cfg = {5'h0D, 16'h0002};  5'd13: cfg = {5'h0E, 16'h0005};
  5'd14: cfg = {5'h0D, 16'h4002};  5'd15: cfg = {5'h0E, SKEW_RXD};
  5'd16: cfg = {5'h0D, 16'h0002};  5'd17: cfg = {5'h0E, 16'h0006};
  5'd18: cfg = {5'h0D, 16'h4002};  5'd19: cfg = {5'h0E, SKEW_TXD};
  5'd20: cfg = {5'h0D, 16'h0002};  5'd21: cfg = {5'h0E, 16'h0008};
  5'd22: cfg = {5'h0D, 16'h4002};  5'd23: cfg = {5'h0E, SKEW_CLK};
  // EEE advertisement off (MMD 7 reg 60 = 0)
  5'd24: cfg = {5'h0D, 16'h0007};  5'd25: cfg = {5'h0E, 16'h003C};
  5'd26: cfg = {5'h0D, 16'h4007};  5'd27: cfg = {5'h0E, 16'h0000};
  // 1000BASE-T control: advertise full duplex only
  5'd28: cfg = {5'h09, 16'h0200};
  // basic control: AN enable + restart AN, FD, speed bits = 1000
  5'd29: cfg = {5'h00, 16'h1340};
  default: cfg = {5'h1F, 16'h0000};
  endcase
endfunction

reg  [4:0]  reg_a = 5'd0;
reg  [15:0] wdat  = 16'd0;
reg         rd_req = 1'b0, wr_req = 1'b0;
wire        ready;
wire [15:0] rdat;

mdio mdio_inst (
  .clock(clock), .phy_addr(phy_addr), .addr(reg_a),
  .rd_request(rd_req), .wr_request(wr_req), .ready(ready),
  .wr_data(wdat), .rd_data(rdat),
  .mdio_pin(mdio_pin), .mdc_pin(mdc_pin)
);

localparam C_WAITRUN = 4'd0, C_DELAY = 4'd1, C_SCAN = 4'd2, C_SCAN_W = 4'd3,
           C_SCAN_D = 4'd4, C_WR = 4'd5, C_WR_W = 4'd6, C_WR_D = 4'd7,
           C_IDLE = 4'd8, C_MON = 4'd9, C_MON_W = 4'd10, C_MON_D = 4'd11;
reg [3:0]  st = C_WAITRUN;
reg [15:0] dly = 16'd0;
reg [4:0]  idx = 5'd0;
reg [2:0]  scan = 3'd0;

// once a second: read reg 10, reg 0x15, MMD7 reg 61
reg  [16:0] mon_t = 17'd0;                  // 80000 clocks = 1 s
reg  [2:0]  mon_i = 3'd0;
function [21:0] monop;                      // {is_read, reg, data}
  input [2:0] j;
  case (j)
  3'd0: monop = {1'b1, 5'h0A, 16'h0000};    // 1000BASE-T status + idle error count
  3'd1: monop = {1'b1, 5'h15, 16'h0000};    // RXER counter
  3'd2: monop = {1'b0, 5'h0D, 16'h0007};
  3'd3: monop = {1'b0, 5'h0E, 16'h003D};    // MMD7 reg 61: EEE link partner ability
  3'd4: monop = {1'b0, 5'h0D, 16'h4007};
  default: monop = {1'b1, 5'h0E, 16'h0000};
  endcase
endfunction
wire [21:0] mon_now = monop(mon_i);

always @(posedge clock) begin
  if (!run) begin
    st <= C_WAITRUN; done <= 1'b0; dly <= 16'd0; rd_req <= 1'b0; wr_req <= 1'b0;
  end
  else case (st)
  C_WAITRUN: st <= C_DELAY;
  C_DELAY:   if (dly == DELAY) begin st <= C_SCAN; scan <= 3'd0; end
             else dly <= dly + 1'd1;
  // --- PHY address scan: read reg 2 ---
  C_SCAN:    if (ready) begin phy_addr <= {2'b00, scan}; reg_a <= 5'd2; rd_req <= 1'b1; st <= C_SCAN_W; end
  C_SCAN_W:  if (!ready) begin rd_req <= 1'b0; st <= C_SCAN_D; end
  C_SCAN_D:  if (ready) begin
               if (rdat == 16'h0022) begin found <= 1'b1; idx <= 5'd0; st <= C_WR; end
               else if (scan == 3'd7) begin phy_addr <= DEF_ADDR; idx <= 5'd0; st <= C_WR; end
               else begin scan <= scan + 1'd1; st <= C_SCAN; end
             end
  // --- register writes (once) ---
  C_WR:      if (ready) begin {reg_a, wdat} <= cfg(idx); wr_req <= 1'b1; st <= C_WR_W; end
  C_WR_W:    if (!ready) begin wr_req <= 1'b0; st <= C_WR_D; end
  C_WR_D:    if (ready) begin
               if (idx == N_WR - 1'd1) begin done <= 1'b1; st <= C_IDLE; end
               else begin idx <= idx + 1'd1; st <= C_WR; end
             end
  // --- running: diagnostics once a second ---
  C_IDLE:    if (mon_t == 17'd80000) begin mon_t <= 17'd0; mon_i <= 3'd0; st <= C_MON; end
             else mon_t <= mon_t + 1'd1;
  C_MON:     if (ready) begin
               reg_a <= mon_now[20:16]; wdat <= mon_now[15:0];
               if (mon_now[21]) rd_req <= 1'b1; else wr_req <= 1'b1;
               st <= C_MON_W;
             end
  C_MON_W:   if (!ready) begin rd_req <= 1'b0; wr_req <= 1'b0; st <= C_MON_D; end
  C_MON_D:   if (ready) begin
               case (mon_i)
               3'd0: begin idle_errors <= idle_errors + rdat[7:0]; gbt_status <= rdat[15:8]; end
               3'd1: phy_rxer <= phy_rxer + rdat;
               3'd5: eee_lp <= rdat[7:0];
               default: ;
               endcase
               if (mon_i == 3'd5) st <= C_IDLE;
               else begin mon_i <= mon_i + 3'd1; st <= C_MON; end
             end
  default:   st <= C_WAITRUN;
  endcase
end

endmodule
