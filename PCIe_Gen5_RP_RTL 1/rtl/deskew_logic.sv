// =============================================================================
// File        : deskew_logic.sv
// Description : Multi-lane deskew — aligns lanes by detecting SDS/SKP
//               ordered sets and buffering each lane independently.
// =============================================================================
module deskew_logic #(
  parameter LANES    = 16,
  parameter MAX_SKEW = 32    // max lane-to-lane skew in UI
)(
  input  logic                     clk,
  input  logic                     rst_n,

  input  logic [LANES*32-1:0]      rx_data_in,
  input  logic [LANES*4-1:0]       rx_datak_in,
  input  logic [LANES-1:0]         rx_valid_in,

  output logic [LANES*32-1:0]      rx_data_out,
  output logic [LANES*4-1:0]       rx_datak_out,
  output logic [LANES-1:0]         rx_valid_out,

  output logic                     lanes_aligned,  // all lanes deskewed
  output logic                     deskew_error    // deskew timeout
);

  // Per-lane delay buffers
  logic [31:0] dly_buf  [LANES][MAX_SKEW];
  logic [3:0]  dly_bufk [LANES][MAX_SKEW];
  logic [$clog2(MAX_SKEW):0] wr_ptr [LANES];
  logic [$clog2(MAX_SKEW):0] rd_ptr [LANES];
  logic [LANES-1:0] lane_locked;
  logic [15:0] timeout_cnt;

  // SDS pattern
  localparam [31:0] SDS_PAT = 32'hF5F5F5F5;

  genvar gi;
  generate
    for (gi = 0; gi < LANES; gi++) begin : deskew_lane
      always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          wr_ptr[gi]    <= '0;
          rd_ptr[gi]    <= '0;
          lane_locked[gi] <= 1'b0;
        end else begin
          if (rx_valid_in[gi]) begin
            dly_buf [gi][wr_ptr[gi][$clog2(MAX_SKEW)-1:0]] <= rx_data_in [gi*32 +: 32];
            dly_bufk[gi][wr_ptr[gi][$clog2(MAX_SKEW)-1:0]] <= rx_datak_in[gi*4  +: 4];
            wr_ptr[gi] <= wr_ptr[gi] + 1;
            // Lock when SDS seen
            if (rx_data_in[gi*32 +: 32] == SDS_PAT)
              lane_locked[gi] <= 1'b1;
          end
        end
      end

      // Read pointer advances when all lanes locked
      always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
          rd_ptr[gi] <= '0;
        else if (&lane_locked && (wr_ptr[gi] > rd_ptr[gi]))
          rd_ptr[gi] <= rd_ptr[gi] + 1;
      end

      assign rx_data_out [gi*32 +: 32] = dly_buf [gi][rd_ptr[gi][$clog2(MAX_SKEW)-1:0]];
      assign rx_datak_out[gi*4  +: 4]  = dly_bufk[gi][rd_ptr[gi][$clog2(MAX_SKEW)-1:0]];
      assign rx_valid_out[gi]           = &lane_locked && (wr_ptr[gi] > rd_ptr[gi]);
    end
  endgenerate

  assign lanes_aligned = &lane_locked;

  // Deskew timeout
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)               timeout_cnt <= '0;
    else if (&lane_locked)    timeout_cnt <= '0;
    else                      timeout_cnt <= timeout_cnt + 1;
  end
  assign deskew_error = (timeout_cnt == 16'hFFFF);

endmodule : deskew_logic
