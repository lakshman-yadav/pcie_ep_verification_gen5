/ =============================================================================
// File        : elastic_buffer.sv
// Description : Per-lane elastic buffer for clock compensation between
//               the core clock domain and the PIPE clock domain.
//               Inserts / removes SKP ordered sets as needed.
// =============================================================================
module elastic_buffer #(
  parameter DEPTH = 16,
  parameter WIDTH = 32
)(
  input  logic             wr_clk,
  input  logic             rd_clk,
  input  logic             rst_n,

  // Write (PIPE RX) side
  input  logic [WIDTH-1:0] wr_data,
  input  logic [3:0]       wr_datak,
  input  logic             wr_en,
  output logic             wr_full,

  // Read (core) side
  output logic [WIDTH-1:0] rd_data,
  output logic [3:0]       rd_datak,
  input  logic             rd_en,
  output logic             rd_empty,

  // SKP management
  output logic             skp_added,
  output logic             skp_removed
);

  // Simple FIFO implementation (single-clock simulation model)
  logic [WIDTH-1:0] mem      [DEPTH];
  logic [3:0]       memd     [DEPTH];
  logic [$clog2(DEPTH):0] wr_ptr, rd_ptr;
  logic [$clog2(DEPTH):0] count;

  assign wr_full  = (count == DEPTH);
  assign rd_empty = (count == 0);

  always_ff @(posedge wr_clk or negedge rst_n) begin
    if (!rst_n) begin
      wr_ptr <= '0;
    end else if (wr_en && !wr_full) begin
      mem [wr_ptr[$clog2(DEPTH)-1:0]] <= wr_data;
      memd[wr_ptr[$clog2(DEPTH)-1:0]] <= wr_datak;
      wr_ptr <= wr_ptr + 1;
    end
  end

  always_ff @(posedge rd_clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_ptr <= '0;
    end else if (rd_en && !rd_empty) begin
      rd_ptr <= rd_ptr + 1;
    end
  end

  assign count    = wr_ptr - rd_ptr;
  assign rd_data  = mem [rd_ptr[$clog2(DEPTH)-1:0]];
  assign rd_datak = memd[rd_ptr[$clog2(DEPTH)-1:0]];

  // SKP insertion when buffer is < 1/4 full, removal when > 3/4 full
  assign skp_added   = (count < DEPTH/4);
  assign skp_removed = (count > (DEPTH*3)/4);

endmodule : elastic_buffer
