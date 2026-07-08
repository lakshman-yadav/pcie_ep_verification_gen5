// =============================================================================
// File        : ltssm.sv
// Description : PCIe Gen5 Link Training and Status State Machine.
//               Implements all major LTSSM states per PCIe Base Spec 5.0.
//               Uses simplified PHY signalling via the PIPE interface.
// =============================================================================
import pcie_pkg::*;

module ltssm #(
  parameter LANES = 16,
  parameter GEN   = 5
)(
  input  logic                clk,
  input  logic                rst_n,

  // PIPE signals (from/to PHY)
  input  logic [LANES-1:0]    pipe_rxelecidle,   // 1 = lane in electrical idle
  input  logic [LANES-1:0]    pipe_phystatus,    // PHY status update pulse
  input  logic [LANES-1:0]    pipe_rxvalid,      // RX data valid
  input  logic [LANES*32-1:0] pipe_rxdata,       // RX data (per lane 32-bit)
  output logic [2:0]          pipe_rate,         // Link rate to PHY
  output logic [LANES-1:0]    pipe_txelecidle,   // TX electrical idle
  output logic [LANES-1:0]    pipe_txdetectrx,   // TX detect receiver
  output logic [LANES*2-1:0]  pipe_powerdown,    // Lane power-down state
  output logic [LANES*32-1:0] pipe_txdata,       // TX ordered sets / data
  output logic [LANES*4-1:0]  pipe_txdatak,      // TX data/K byte indicator

  // Control inputs
  input  logic                speed_change_req,  // Request faster speed
  input  logic                disable_link,      // Force DISABLED state
  input  logic                loopback_req,      // Enter loopback
  input  logic                hot_reset_in,      // Hot reset from far end

  // Status outputs
  output ltssm_state_t        ltssm_state,       // Current LTSSM state
  output logic [2:0]          link_speed,        // Negotiated speed (GEN1-5)
  output logic [4:0]          link_width,        // Negotiated width (log2)
  output logic                link_up,           // Link is in L0
  output logic                training_done,     // Link training complete
  output logic [1:0]          eq_phase,          // Current EQ phase
  output logic                hot_reset_req      // Notify reset controller
);

  // -------------------------------------------------------------------------
  // Internal signals
  // -------------------------------------------------------------------------
  ltssm_state_t   state, next_state;
  logic [15:0]    timer;
  logic           timer_en;
  logic [15:0]    timer_limit;
  logic           timer_done;

  // Ordered-set counters
  logic [9:0]     ts1_cnt, ts2_cnt;
  logic           rcv_ts1, rcv_ts2;
  logic [2:0]     negotiated_speed;
  logic [4:0]     negotiated_width;
  logic [1:0]     eq_ph;

  // TS1/TS2 detection: look at lane 0 K-character and identifier byte
  // In 128b/130b (Gen3+): first byte of a block is OS identifier
  // Simplified: detect non-zero rxdata with rxvalid
  logic lane0_rxvalid;
  logic [31:0] lane0_rxdata;

  assign lane0_rxvalid = pipe_rxvalid[0];
  assign lane0_rxdata  = pipe_rxdata[31:0];

  // Detect TS1 (simplified: OS identifier 0xF0)
  assign rcv_ts1 = lane0_rxvalid && (lane0_rxdata[7:0] == 8'hF0);
  // Detect TS2 (simplified: OS identifier 0xF2)
  assign rcv_ts2 = lane0_rxvalid && (lane0_rxdata[7:0] == 8'hF2);

  // -------------------------------------------------------------------------
  // Timer
  // Reset timer on every state transition so each state gets its full
  // timer_limit window from the moment it is entered. The reset itself only
  // takes effect on the clock edge after state_changed_w is observed, so
  // timer_done is additionally gated by state_changed_w to prevent a stale
  // (carried-over) timer value from the previous state being misread as
  // "done" during the entry cycle of the new state.
  // -------------------------------------------------------------------------
  logic [5:0] prev_state_bits;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) prev_state_bits <= '0;
    else        prev_state_bits <= 6'(state);
  end
  wire state_changed_w = (6'(state) != prev_state_bits);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)               timer <= '0;
    else if (state_changed_w) timer <= '0;
    else if (!timer_en)       timer <= '0;
    else if (!timer_done)     timer <= timer + 1;
  end

  assign timer_done = !state_changed_w && (timer >= timer_limit);

  // -------------------------------------------------------------------------
  // State register
  // -------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) state <= DETECT_QUIET;
    else        state <= next_state;
  end

  // -------------------------------------------------------------------------
  // TS1/TS2 counters
  // -------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ts1_cnt <= '0;
      ts2_cnt <= '0;
    end else begin
      if (state == POLLING_ACTIVE || state == CFG_LINKWD_START)
        ts1_cnt <= rcv_ts1 ? ts1_cnt + 1 : ts1_cnt;
      else
        ts1_cnt <= '0;

      if (state == POLLING_CONFIG || state == CFG_IDLE)
        ts2_cnt <= rcv_ts2 ? ts2_cnt + 1 : ts2_cnt;
      else
        ts2_cnt <= '0;
    end
  end

  // -------------------------------------------------------------------------
  // Speed / width negotiation latches
  // -------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      negotiated_speed <= SPEED_GEN1[2:0];
      negotiated_width <= 5'd16;
      eq_ph            <= 2'd0;
    end else if (state == POLLING_CONFIG && timer_done) begin
      negotiated_speed <= (speed_change_req) ? SPEED_GEN5[2:0] : SPEED_GEN1[2:0];
      negotiated_width <= 5'd16;
    end else if (state == RECOVERY_EQ_PH0) begin
      negotiated_speed <= SPEED_GEN5[2:0];
    end else if (state == RECOVERY_RCVCONFIG && timer_done) begin
      // L0 -> RECOVERY_RCVLOCK -> RECOVERY_RCVCONFIG -> RECOVERY_IDLE -> L0 is
      // the speed-change retrain path (no equalization phases); commit the
      // negotiated speed here, mirroring the RECOVERY_EQ_PH0 update above.
      negotiated_speed <= SPEED_GEN5[2:0];
    end else if (state == RECOVERY_EQ_PH1 && timer_done) eq_ph <= 2'd1;
    else if (state == RECOVERY_EQ_PH2 && timer_done) eq_ph <= 2'd2;
    else if (state == RECOVERY_EQ_PH3 && timer_done) eq_ph <= 2'd3;
  end

  // -------------------------------------------------------------------------
  // Next-state logic
  // -------------------------------------------------------------------------
  always_comb begin : fsm_next
    next_state  = state;
    timer_en    = 1'b0;
    timer_limit = 16'd100;  // default

    case (state)
      // ---------------------------------------------------------------
      DETECT_QUIET : begin
        timer_en    = 1'b1;
        timer_limit = 16'd12;   // 12 ms equivalent / simplified to 12 cycles
        if (pipe_rxelecidle == '0)         next_state = DETECT_ACTIVE;
        else if (timer_done)               next_state = DETECT_QUIET;
      end

      // ---------------------------------------------------------------
      DETECT_ACTIVE : begin
        timer_en    = 1'b1;
        timer_limit = 16'd4;
        if (|pipe_phystatus)               next_state = POLLING_ACTIVE;
        else if (timer_done)               next_state = DETECT_QUIET;
      end

      // ---------------------------------------------------------------
      POLLING_ACTIVE : begin
        timer_en    = 1'b1;
        timer_limit = 16'd48;   // simplified polling window
        if (ts1_cnt >= 10'd8)              next_state = POLLING_CONFIG;
        else if (timer_done)               next_state = DETECT_QUIET;
      end

      // ---------------------------------------------------------------
      POLLING_COMPLIANCE : begin
        timer_en    = 1'b1;
        timer_limit = 16'd200;
        if (timer_done)                    next_state = DETECT_QUIET;
      end

      // ---------------------------------------------------------------
      POLLING_CONFIG : begin
        timer_en    = 1'b1;
        timer_limit = 16'd48;
        if (ts2_cnt >= 10'd8)              next_state = CFG_LINKWD_START;
        else if (timer_done)               next_state = DETECT_QUIET;
      end

      // ---------------------------------------------------------------
      CFG_LINKWD_START : begin
        timer_en    = 1'b1;
        timer_limit = 16'd24;
        if (timer_done)                    next_state = CFG_LINKWD_ACCEPT;
      end

      // ---------------------------------------------------------------
      CFG_LINKWD_ACCEPT : begin
        timer_en    = 1'b1;
        timer_limit = 16'd24;
        if (timer_done)                    next_state = CFG_LANENUM_WAIT;
      end

      // ---------------------------------------------------------------
      CFG_LANENUM_WAIT : begin
        timer_en    = 1'b1;
        timer_limit = 16'd24;
        if (timer_done)                    next_state = CFG_LANENUM_ACCEPT;
      end

      // ---------------------------------------------------------------
      CFG_LANENUM_ACCEPT : begin
        timer_en    = 1'b1;
        timer_limit = 16'd24;
        if (timer_done)                    next_state = CFG_COMPLETE;
      end

      // ---------------------------------------------------------------
      CFG_COMPLETE : begin
        timer_en    = 1'b1;
        timer_limit = 16'd24;
        if (timer_done)                    next_state = CFG_IDLE;
      end

      // ---------------------------------------------------------------
      CFG_IDLE : begin
        timer_en    = 1'b1;
        timer_limit = 16'd24;
        if (ts2_cnt >= 10'd8)              next_state = (negotiated_speed > SPEED_GEN1[2:0]) ?
                                                         RECOVERY_EQ_PH0 : L0;
        else if (timer_done)               next_state = DETECT_QUIET;
      end

      // ---------------------------------------------------------------
      // Recovery / Equalization path (Gen3+)
      // ---------------------------------------------------------------
      RECOVERY_EQ_PH0 : begin
        timer_en    = 1'b1;
        timer_limit = 16'd32;
        if (timer_done)                    next_state = RECOVERY_EQ_PH1;
      end

      RECOVERY_EQ_PH1 : begin
        timer_en    = 1'b1;
        timer_limit = 16'd32;
        if (timer_done)                    next_state = RECOVERY_EQ_PH2;
      end

      RECOVERY_EQ_PH2 : begin
        timer_en    = 1'b1;
        timer_limit = 16'd32;
        if (timer_done)                    next_state = RECOVERY_EQ_PH3;
      end

      RECOVERY_EQ_PH3 : begin
        timer_en    = 1'b1;
        timer_limit = 16'd32;
        if (timer_done)                    next_state = L0;
      end

      // ---------------------------------------------------------------
      RECOVERY_RCVLOCK : begin
        timer_en    = 1'b1;
        timer_limit = 16'd64;
        if (|pipe_rxvalid)                 next_state = RECOVERY_RCVCONFIG;
        else if (timer_done)               next_state = DETECT_QUIET;
      end

      RECOVERY_RCVCONFIG : begin
        timer_en    = 1'b1;
        timer_limit = 16'd64;
        if (timer_done)                    next_state = RECOVERY_IDLE;
      end

      RECOVERY_IDLE : begin
        timer_en    = 1'b1;
        timer_limit = 16'd16;
        if (timer_done)                    next_state = L0;
      end

      // ---------------------------------------------------------------
      L0 : begin
        if (disable_link)                  next_state = DISABLED_ST;
        else if (hot_reset_in)             next_state = HOT_RESET;
        else if (loopback_req)             next_state = LOOPBACK_ENTRY;
        else if (speed_change_req && negotiated_speed < SPEED_GEN5[2:0])
                                           next_state = RECOVERY_RCVLOCK;
      end

      // ---------------------------------------------------------------
      L0S_TX : begin
        timer_en    = 1'b1;
        timer_limit = 16'd64;
        if (!pipe_rxelecidle[0])           next_state = L0;
        else if (timer_done)               next_state = L1_ENTRY;
      end

      L0S_RX : begin
        timer_en    = 1'b1;
        timer_limit = 16'd64;
        if (timer_done)                    next_state = L0;
      end

      L1_ENTRY : begin
        timer_en    = 1'b1;
        timer_limit = 16'd32;
        if (timer_done)                    next_state = L1_IDLE;
      end

      L1_IDLE : begin
        if (!pipe_rxelecidle[0])           next_state = RECOVERY_RCVLOCK;
      end

      L2_IDLE : begin
        timer_en    = 1'b1;
        timer_limit = 16'd8;
        if (!pipe_rxelecidle[0])           next_state = L2_TX_WAKE;
      end

      L2_TX_WAKE : begin
        timer_en    = 1'b1;
        timer_limit = 16'd16;
        if (timer_done)                    next_state = DETECT_QUIET;
      end

      // ---------------------------------------------------------------
      HOT_RESET : begin
        timer_en    = 1'b1;
        timer_limit = 16'd32;
        if (timer_done)                    next_state = DETECT_QUIET;
      end

      // ---------------------------------------------------------------
      DISABLED_ST : begin
        if (!disable_link)                 next_state = DETECT_QUIET;
      end

      // ---------------------------------------------------------------
      LOOPBACK_ENTRY : begin
        timer_en    = 1'b1;
        timer_limit = 16'd16;
        if (timer_done)                    next_state = LOOPBACK_ACTIVE;
      end

      LOOPBACK_ACTIVE : begin
        if (!loopback_req)                 next_state = LOOPBACK_EXIT;
      end

      LOOPBACK_EXIT : begin
        timer_en    = 1'b1;
        timer_limit = 16'd16;
        if (timer_done)                    next_state = DETECT_QUIET;
      end

      default : next_state = DETECT_QUIET;
    endcase
  end

  // -------------------------------------------------------------------------
  // Output assignments
  // -------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      link_speed    <= SPEED_GEN1[2:0];
      link_width    <= 5'd16;
      eq_phase      <= 2'd0;
    end else begin
      link_speed    <= negotiated_speed;
      link_width    <= negotiated_width;
      eq_phase      <= eq_ph;
    end
  end

  assign ltssm_state   = state;
  assign link_up       = (state == L0);
  assign training_done = (state == L0) || (state == LOOPBACK_ACTIVE);
  assign hot_reset_req = (state == HOT_RESET);

  // PIPE outputs
  assign pipe_rate        = negotiated_speed;
  assign pipe_txelecidle  = (state == DETECT_QUIET || state == L2_IDLE) ?
                             {LANES{1'b1}} : {LANES{1'b0}};
  assign pipe_txdetectrx  = (state == DETECT_QUIET || state == DETECT_ACTIVE) ?
                             {LANES{1'b1}} : {LANES{1'b0}};
  assign pipe_powerdown   = (state == L1_IDLE) ? {LANES{2'b01}} :
                            (state == L2_IDLE) ? {LANES{2'b10}} : {LANES{2'b00}};

  // TX ordered-set generation: TS1 in POLLING_ACTIVE, TS2 in POLLING_CONFIG/CFG_IDLE
  genvar gi;
  generate
    for (gi = 0; gi < LANES; gi++) begin : lane_tx
      assign pipe_txdata[gi*32 +: 32]  = (state == POLLING_ACTIVE)  ? 32'hF0F0F0F0 :
                                          (state == POLLING_CONFIG ||
                                           state == CFG_IDLE)        ? 32'hF2F2F2F2 :
                                          (state == L0)              ? 32'h00000000 :
                                                                        32'hBCBCBCBC;
      assign pipe_txdatak[gi*4 +: 4]   = (state == L0)              ? 4'b0000 : 4'b1111;
    end
  endgenerate

endmodule : ltssm
