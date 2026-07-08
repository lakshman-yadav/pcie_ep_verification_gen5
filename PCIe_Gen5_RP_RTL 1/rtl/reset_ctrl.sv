// =============================================================================
// File        : reset_ctrl.sv
// Description : Reset synchronizer — synchronises por_rst_n and perst_n to
//               core_clk; generates internal active-low rst_n.
// =============================================================================
module reset_ctrl #(
  parameter SYNC_STAGES = 3
)(
  input  logic clk,
  input  logic por_rst_n,      // Power-on reset (asynchronous, active-low)
  input  logic perst_n,        // PCIe PERST# (asynchronous, active-low)
  input  logic hot_reset_req,  // Hot-reset request from LTSSM
  output logic rst_n,          // Synchronised core reset (active-low)
  output logic link_rst_n      // Link reset (deasserts after hot-reset clears)
);

  logic [SYNC_STAGES-1:0] sync_por;
  logic [SYNC_STAGES-1:0] sync_per;
  logic                   hot_rst_lat;
  logic [7:0]             hot_rst_cnt;

  // Synchronise por_rst_n
  always_ff @(posedge clk or negedge por_rst_n) begin
    if (!por_rst_n) sync_por <= '0;
    else            sync_por <= {sync_por[SYNC_STAGES-2:0], 1'b1};
  end

  // Synchronise perst_n
  always_ff @(posedge clk or negedge perst_n) begin
    if (!perst_n) sync_per <= '0;
    else          sync_per <= {sync_per[SYNC_STAGES-2:0], 1'b1};
  end

  assign rst_n = sync_por[SYNC_STAGES-1] & sync_per[SYNC_STAGES-1];

  // Hot-reset: hold link_rst_n low for 256 cycles when requested
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      hot_rst_lat <= 1'b0;
      hot_rst_cnt <= '0;
    end else if (hot_reset_req && !hot_rst_lat) begin
      hot_rst_lat <= 1'b1;
      hot_rst_cnt <= 8'd255;
    end else if (hot_rst_lat) begin
      if (hot_rst_cnt == 0)
        hot_rst_lat <= 1'b0;
      else
        hot_rst_cnt <= hot_rst_cnt - 1;
    end
  end

  assign link_rst_n = rst_n & ~hot_rst_lat;

endmodule : reset_ctrl
