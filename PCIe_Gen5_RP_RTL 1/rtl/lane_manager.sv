// =============================================================================
// File        : lane_manager.sv
// Description : PCIe Lane width negotiation and lane reversal / polarity
//               inversion management.  Selects active lane set after LTSSM
//               Configuration state.
// =============================================================================
module lane_manager #(
  parameter LANES = 16
)(
  input  logic             clk,
  input  logic             rst_n,

  // From LTSSM
  input  logic             link_up,
  input  logic [4:0]       negotiated_width,   // 1/2/4/8/16

  // From PHY
  input  logic [LANES-1:0] pipe_rxelecidle,

  // Lane enable / polarity / reversal
  output logic [LANES-1:0] lane_active,
  output logic [LANES-1:0] lane_polarity,      // polarity inversion per lane
  output logic             lane_reversed,      // link reversed
  output logic [4:0]       active_width,       // resolved active width

  // PIPE powerdown per lane (2-bit per lane)
  output logic [LANES*2-1:0] pipe_powerdown,

  // Receiver detect
  output logic [LANES-1:0] rcvr_detected
);

  logic [LANES-1:0] rx_active;
  logic             reversed;
  logic [4:0]       w;

  // Determine which lanes are active based on electrical idle status
  assign rx_active = ~pipe_rxelecidle;

  // Detect reversal: if lane[LANES-1] is active but lane[0] is not
  assign reversed = rx_active[LANES-1] && !rx_active[0];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      lane_active   <= '0;
      lane_polarity <= '0;
      lane_reversed <= 1'b0;
      w             <= 5'd0;
    end else if (link_up) begin
      lane_reversed <= reversed;
      w             <= negotiated_width;
      lane_active   <= (negotiated_width == 5'd16) ? {LANES{1'b1}} :
                       (negotiated_width == 5'd8)  ? {{(LANES-8){1'b0}}, {8{1'b1}}} :
                       (negotiated_width == 5'd4)  ? {{(LANES-4){1'b0}}, {4{1'b1}}} :
                       (negotiated_width == 5'd2)  ? {{(LANES-2){1'b0}}, {2{1'b1}}} :
                                                     {{(LANES-1){1'b0}}, 1'b1};
      lane_polarity <= '0;   // polarity learned from TS1 exchange
    end else begin
      lane_active   <= '0;
    end
  end

  assign active_width = w;
  assign rcvr_detected = rx_active;

  // Power down inactive lanes
  genvar gi;
  generate
    for (gi = 0; gi < LANES; gi++) begin : gen_pd
      assign pipe_powerdown[gi*2 +: 2] = lane_active[gi] ? 2'b00 : 2'b10;
    end
  endgenerate

endmodule : lane_manager
