// =============================================================================
// File        : equalization_engine.sv
// Description : PCIe Gen3/4/5 Transmitter Equalization Engine.
//               Manages equalization phases 0-3, preset/coefficient updates,
//               and communicates readiness back to the LTSSM.
// =============================================================================
import pcie_pkg::*;

module equalization_engine #(
  parameter LANES = 16
)(
  input  logic             clk,
  input  logic             rst_n,

  // Control from LTSSM
  input  eq_phase_t        eq_phase_req,    // Target phase
  output eq_phase_t        eq_phase_done,   // Phase completion
  output logic             eq_complete,     // All phases done

  // Coefficient interface (to PHY via PIPE)
  output logic [17:0]      tx_preset    [LANES],  // 6-bit preset per lane
  output logic [17:0]      tx_coeff     [LANES],  // pre/cursor/post per lane
  input  logic [17:0]      rx_hint      [LANES],  // RX preset hint

  // PIPE equalization signals
  input  logic [LANES-1:0] pipe_phystatus,
  output logic [LANES-1:0] pipe_txdeemph,
  output logic [5:0]       pipe_txmargin,
  output logic             pipe_txswing
);

  eq_phase_t cur_phase;
  logic [9:0] phase_timer;
  logic [LANES-1:0] lane_eq_done;

  // Phase advancement FSM
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cur_phase   <= EQ_PH0;
      phase_timer <= '0;
    end else begin
      if (phase_timer < 10'd200)
        phase_timer <= phase_timer + 1;
      else begin
        phase_timer <= '0;
        case (cur_phase)
          EQ_PH0 : if (eq_phase_req >= EQ_PH1) cur_phase <= EQ_PH1;
          EQ_PH1 : if (eq_phase_req >= EQ_PH2) cur_phase <= EQ_PH2;
          EQ_PH2 : if (eq_phase_req >= EQ_PH3) cur_phase <= EQ_PH3;
          EQ_PH3 : ; // stay
          default: cur_phase <= EQ_PH0;
        endcase
      end
    end
  end

  assign eq_phase_done = cur_phase;
  assign eq_complete   = (cur_phase == EQ_PH3);

  // Default preset values per lane
  genvar gi;
  generate
    for (gi = 0; gi < LANES; gi++) begin : gen_eq
      assign tx_preset[gi] = 18'h20820;  // balanced preset
      assign tx_coeff [gi] = 18'h08418;  // default -3.5 dB
    end
  endgenerate

  // PIPE outputs
  assign pipe_txdeemph = {LANES{1'b1}};   // -3.5 dB deemphasis
  assign pipe_txmargin = 6'h00;
  assign pipe_txswing  = 1'b0;

  // Lane equalization done when phystatus toggles
  assign lane_eq_done = pipe_phystatus;

endmodule : equalization_engine
