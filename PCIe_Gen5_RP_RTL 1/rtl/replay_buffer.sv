// =============================================================================
// File        : replay_buffer.sv
// Description : PCIe DLL replay buffer.
//               Stores transmitted TLPs (with sequence numbers) and retransmits
//               them upon receiving NAK or replay-timeout.
// =============================================================================
import pcie_pkg::*;

module replay_buffer #(
  parameter DEPTH    = 64,    // number of TLP slots
  parameter TLP_W    = 512,   // max TLP width in bits (simplified)
  parameter SEQ_W    = 12
)(
  input  logic             clk,
  input  logic             rst_n,
  input  logic             dl_active,

  // TLP write (from TL TX path)
  input  logic [TLP_W-1:0] tlp_wr_data,
  input  logic [SEQ_W-1:0] tlp_wr_seq,
  input  logic             tlp_wr_valid,
  output logic             tlp_wr_ready,

  // ACK / NAK from peer
  input  logic [SEQ_W-1:0] ack_seq,
  input  logic             ack_valid,
  input  logic [SEQ_W-1:0] nak_seq,
  input  logic             nak_valid,

  // Replay output (to PHY TX)
  output logic [TLP_W-1:0] replay_data,
  output logic [SEQ_W-1:0] replay_seq,
  output logic             replay_valid,
  input  logic             replay_ready,

  // Replay status
  output logic             replay_active,
  output logic             replay_timeout,
  output logic [SEQ_W-1:0] next_tx_seq,     // next sequence number to assign
  output logic             buf_full
);

  // Replay buffer memory
  logic [TLP_W-1:0] buf_data [DEPTH];
  logic [SEQ_W-1:0] buf_seq  [DEPTH];
  logic             buf_valid [DEPTH];

  logic [$clog2(DEPTH)-1:0] wr_ptr, rd_ptr, ack_ptr;
  logic [SEQ_W-1:0]         tx_seq;
  logic [15:0]              replay_timer;
  logic                     do_replay;

  // Full/empty
  assign buf_full  = ((wr_ptr + 1) % DEPTH == ack_ptr);
  assign tlp_wr_ready = ~buf_full && dl_active;

  // Write new TLP + ACK purge — merged to avoid multi-driver on buf_valid
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wr_ptr <= '0;
      tx_seq <= '0;
      ack_ptr <= '0;
    end else begin
      // ACK: purge acknowledged TLPs (priority over write so seq ordering is safe)
      if (ack_valid) begin
        for (int i = 0; i < DEPTH; i++) begin
          if (buf_valid[i] && buf_seq[i] <= ack_seq)
            buf_valid[i] <= 1'b0;
        end
        ack_ptr <= wr_ptr;
      end
      // Write new TLP
      if (tlp_wr_valid && tlp_wr_ready) begin
        buf_data [wr_ptr] <= tlp_wr_data;
        buf_seq  [wr_ptr] <= tx_seq;
        buf_valid[wr_ptr] <= 1'b1;
        wr_ptr            <= (wr_ptr == DEPTH-1) ? '0 : wr_ptr + 1;
        tx_seq            <= tx_seq + 1;
      end
    end
  end

  assign next_tx_seq = tx_seq;

  // NAK / timeout → trigger replay
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      do_replay     <= 1'b0;
      replay_timer  <= '0;
      replay_timeout <= 1'b0;
    end else if (dl_active) begin
      if (nak_valid) begin
        do_replay   <= 1'b1;
        replay_timer <= '0;
      end else if (replay_timer == 16'd50000) begin
        do_replay      <= 1'b1;
        replay_timer   <= '0;
        replay_timeout <= 1'b1;
      end else begin
        replay_timer   <= replay_timer + 1;
        replay_timeout <= 1'b0;
      end
      if (do_replay && !replay_valid) do_replay <= 1'b0;
    end
  end

  // Replay read pointer
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_ptr <= '0;
    end else if (do_replay) begin
      rd_ptr <= ack_ptr; // restart from last acked
    end else if (replay_valid && replay_ready) begin
      rd_ptr <= (rd_ptr == DEPTH-1) ? '0 : rd_ptr + 1;
    end
  end

  assign replay_active = do_replay;
  assign replay_valid  = do_replay && buf_valid[rd_ptr];
  assign replay_data   = buf_data[rd_ptr];
  assign replay_seq    = buf_seq[rd_ptr];

endmodule : replay_buffer
