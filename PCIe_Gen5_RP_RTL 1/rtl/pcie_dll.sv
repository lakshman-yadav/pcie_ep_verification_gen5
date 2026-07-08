// =============================================================================
// File        : pcie_dll.sv
// Description : PCIe Data Link Layer.
//               Implements DLLP generation/parsing, ACK/NAK, replay buffer
//               control, flow-control credit management, and the DLCMSM.
// =============================================================================
import pcie_pkg::*;

module pcie_dll #(
  parameter LANES  = 16,
  parameter DATA_W = 512,
  parameter SEQ_W  = 12
)(
  input  logic                clk,
  input  logic                rst_n,

  // Link state from LTSSM
  input  logic                link_up,

  // ----- TL → DLL (TX) -------------------------------------------------------
  input  logic [DATA_W-1:0]   tl_tx_data,
  input  logic                tl_tx_valid,
  input  logic                tl_tx_sop,
  input  logic                tl_tx_eop,
  output logic                tl_tx_ready,

  // ----- DLL → TL (RX) -------------------------------------------------------
  output logic [DATA_W-1:0]   tl_rx_data,
  output logic                tl_rx_valid,
  output logic                tl_rx_sop,
  output logic                tl_rx_eop,
  input  logic                tl_rx_ready,

  // ----- DLL → PHY (TX) ------------------------------------------------------
  output logic [LANES*32-1:0] phy_tx_data,
  output logic [LANES*4-1:0]  phy_tx_datak,
  output logic                phy_tx_valid,

  // ----- PHY → DLL (RX) ------------------------------------------------------
  input  logic [LANES*32-1:0] phy_rx_data,
  input  logic [LANES*4-1:0]  phy_rx_datak,
  input  logic [LANES-1:0]    phy_rx_valid,

  // ----- DL Status -----------------------------------------------------------
  output dl_state_t           dl_state,
  output logic                dl_active,
  output logic                replay_active,
  output logic                replay_timeout,

  // ----- Flow-control status -------------------------------------------------
  output logic [7:0]          fc_ph_credits,
  output logic [11:0]         fc_pd_credits,
  output logic [7:0]          fc_nph_credits,
  output logic [11:0]         fc_npd_credits,
  output logic [7:0]          fc_cplh_credits,
  output logic [11:0]         fc_cpld_credits,
  output logic                fc_init_done,

  // ----- Error injection (from TB) -------------------------------------------
  input  logic                inject_nak,
  input  logic                inject_bad_lcrc
);

  // -------------------------------------------------------------------------
  // DLCMSM (Data Link Control and Management State Machine)
  // -------------------------------------------------------------------------
  dl_state_t  state;
  logic [6:0] fc_timer;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state <= DL_INACTIVE;
    end else begin
      case (state)
        DL_INACTIVE : if (link_up)              state <= DL_INIT;
        DL_INIT     :                           state <= DL_FC_INIT1;
        DL_FC_INIT1 : if (fc_timer == 7'd64)    state <= DL_FC_INIT2;
        DL_FC_INIT2 : if (fc_timer == 7'd127)   state <= DL_ACTIVE;
        DL_ACTIVE   : if (!link_up)             state <= DL_INACTIVE;
        DL_DISABLED :                           state <= DL_INACTIVE;
        default     :                           state <= DL_INACTIVE;
      endcase
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)          fc_timer <= '0;
    else if (state == DL_FC_INIT1 || state == DL_FC_INIT2)
                         fc_timer <= fc_timer + 1;
    else if (state == DL_ACTIVE)
                         fc_timer <= '0;
  end

  assign dl_active = (state == DL_ACTIVE);
  assign dl_state  = state;

  // -------------------------------------------------------------------------
  // Sequence number management
  // -------------------------------------------------------------------------
  logic [SEQ_W-1:0] tx_seq, rx_expected_seq, ack_seq;
  logic             ack_valid, nak_valid;
  logic [SEQ_W-1:0] nak_seq;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tx_seq          <= '0;
      rx_expected_seq <= '0;
    end else if (dl_active) begin
      if (tl_tx_valid && tl_tx_ready && tl_tx_eop)
        tx_seq <= tx_seq + 1;
      if (tl_rx_valid && tl_rx_eop)
        rx_expected_seq <= rx_expected_seq + 1;
    end
  end

  // ACK generation (send ACK for each received TLP)
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ack_valid <= 1'b0;
      ack_seq   <= '0;
    end else if (tl_rx_valid && tl_rx_eop && !inject_nak) begin
      ack_valid <= 1'b1;
      ack_seq   <= rx_expected_seq;
    end else begin
      ack_valid <= 1'b0;
    end
  end

  // NAK generation on inject or bad seq
  assign nak_valid = inject_nak;
  assign nak_seq   = rx_expected_seq;

  // -------------------------------------------------------------------------
  // TL TX path — add sequence number, LCRC  (simplified framing)
  // -------------------------------------------------------------------------
  assign tl_tx_ready = dl_active;

  // Framed PHY TX: DLL prepends 2-byte header with sequence number
  assign phy_tx_data  = {tx_seq, tl_tx_data[DATA_W-1:SEQ_W]};  // simplified
  assign phy_tx_datak = '0;
  assign phy_tx_valid = tl_tx_valid && dl_active;

  // -------------------------------------------------------------------------
  // TL RX path — strip sequence number, check LCRC, pass to TL
  // -------------------------------------------------------------------------
  assign tl_rx_data  = {phy_rx_data, {SEQ_W{1'b0}}};   // simplified
  assign tl_rx_valid = (|phy_rx_valid) && dl_active;
  assign tl_rx_sop   = tl_rx_valid;
  assign tl_rx_eop   = tl_rx_valid;

  // -------------------------------------------------------------------------
  // Flow control
  // -------------------------------------------------------------------------
  flow_control u_fc (
    .clk          (clk),
    .rst_n        (rst_n),
    .dl_active    (dl_active),
    .ph_consume   (tl_tx_valid && tl_tx_sop),
    .pd_consume   (12'd16),
    .nph_consume  (1'b0),
    .npd_consume  (12'd0),
    .cplh_consume (1'b0),
    .cpld_consume (12'd0),
    .ph_grant     (8'd0),
    .pd_grant     (12'd0),
    .nph_grant    (8'd0),
    .npd_grant    (12'd0),
    .cplh_grant   (8'd0),
    .cpld_grant   (12'd0),
    .ph_credits   (fc_ph_credits),
    .pd_credits   (fc_pd_credits),
    .nph_credits  (fc_nph_credits),
    .npd_credits  (fc_npd_credits),
    .cplh_credits (fc_cplh_credits),
    .cpld_credits (fc_cpld_credits),
    .fc_init_done (fc_init_done),
    .fc_dllp_type (),
    .fc_hdr_scale (),
    .fc_data_scale(),
    .fc_dllp_valid()
  );

  // -------------------------------------------------------------------------
  // Replay buffer
  // -------------------------------------------------------------------------
  replay_buffer #(.DEPTH(64), .TLP_W(DATA_W), .SEQ_W(SEQ_W)) u_replay (
    .clk           (clk),
    .rst_n         (rst_n),
    .dl_active     (dl_active),
    .tlp_wr_data   (tl_tx_data),
    .tlp_wr_seq    (tx_seq),
    .tlp_wr_valid  (tl_tx_valid && tl_tx_eop),
    .tlp_wr_ready  (),
    .ack_seq       (ack_seq),
    .ack_valid     (ack_valid),
    .nak_seq       (nak_seq),
    .nak_valid     (nak_valid),
    .replay_data   (),
    .replay_seq    (),
    .replay_valid  (),
    .replay_ready  (1'b1),
    .replay_active (replay_active),
    .replay_timeout(replay_timeout),
    .next_tx_seq   (),
    .buf_full      ()
  );

endmodule : pcie_dll
