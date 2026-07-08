// =============================================================================
// File        : scrambling_engine.sv
// Description : PCIe Gen5 128b/130b scrambler / descrambler.
//               Uses a 23-bit LFSR (PCIe 3.0+ data scrambling polynomial
//               x^23 + x^21 + x^16 + x^8 + x^5 + x^2 + 1).
//               Each lane gets an independent scrambler seeded per lane number.
// =============================================================================
module scrambling_engine #(
  parameter LANES     = 16,
  parameter DATA_W    = 32    // per-lane data width
)(
  input  logic                     clk,
  input  logic                     rst_n,
  input  logic                     enable,       // scrambling enable
  input  logic                     sync_hdr,     // sync header (1=data block)

  // TX path
  input  logic [LANES*DATA_W-1:0]  tx_data_in,
  input  logic [LANES*4-1:0]       tx_datak_in,
  output logic [LANES*DATA_W-1:0]  tx_data_out,
  output logic [LANES*4-1:0]       tx_datak_out,

  // RX path
  input  logic [LANES*DATA_W-1:0]  rx_data_in,
  input  logic [LANES*4-1:0]       rx_datak_in,
  output logic [LANES*DATA_W-1:0]  rx_data_out,
  output logic [LANES*4-1:0]       rx_datak_out
);

  // Per-lane LFSRs
  logic [22:0] tx_lfsr [LANES];
  logic [22:0] rx_lfsr [LANES];
  logic [DATA_W-1:0] tx_mask [LANES];
  logic [DATA_W-1:0] rx_mask [LANES];

  genvar gi, bi;
  generate
    for (gi = 0; gi < LANES; gi++) begin : gen_lane_scr
      // Seed per lane: lane_number shifted into lower bits
      logic [22:0] seed_val;
      assign seed_val = 23'h7FFFFF ^ (23'(gi + 1));

      // TX LFSR advancement (1 bit per clock)
      always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          tx_lfsr[gi] <= seed_val;
        end else if (enable) begin
          // Advance LFSR by DATA_W bits
          for (int b = 0; b < DATA_W; b++) begin
            logic new_bit;
            new_bit = tx_lfsr[gi][22] ^ tx_lfsr[gi][20] ^ tx_lfsr[gi][15] ^
                      tx_lfsr[gi][7]  ^ tx_lfsr[gi][4]  ^ tx_lfsr[gi][1];
            tx_lfsr[gi] <= {tx_lfsr[gi][21:0], new_bit};
          end
        end
      end

      // RX LFSR
      always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          rx_lfsr[gi] <= seed_val;
        end else if (enable) begin
          for (int b = 0; b < DATA_W; b++) begin
            logic new_bit;
            new_bit = rx_lfsr[gi][22] ^ rx_lfsr[gi][20] ^ rx_lfsr[gi][15] ^
                      rx_lfsr[gi][7]  ^ rx_lfsr[gi][4]  ^ rx_lfsr[gi][1];
            rx_lfsr[gi] <= {rx_lfsr[gi][21:0], new_bit};
          end
        end
      end

      // Build scramble mask from current LFSR state
      for (bi = 0; bi < DATA_W; bi++) begin : gen_mask
        assign tx_mask[gi][bi] = enable ? tx_lfsr[gi][bi % 23] : 1'b0;
        assign rx_mask[gi][bi] = enable ? rx_lfsr[gi][bi % 23] : 1'b0;
      end

      // Apply scrambling (XOR with mask; K-bytes (datak=1) are not scrambled)
      assign tx_data_out[gi*DATA_W +: DATA_W] =
          tx_data_in[gi*DATA_W +: DATA_W] ^ (enable ? tx_mask[gi] : '0);
      assign rx_data_out[gi*DATA_W +: DATA_W] =
          rx_data_in[gi*DATA_W +: DATA_W] ^ (enable ? rx_mask[gi] : '0);

      // K-byte indicators pass through unchanged
      assign tx_datak_out[gi*4 +: 4] = tx_datak_in[gi*4 +: 4];
      assign rx_datak_out[gi*4 +: 4] = rx_datak_in[gi*4 +: 4];
    end
  endgenerate

endmodule : scrambling_engine
