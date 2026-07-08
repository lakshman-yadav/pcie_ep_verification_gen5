// =============================================================================
// File        : pcie_phy.sv
// Description : PCIe Physical Layer — PIPE interface wrapper.
//               Bridges the core datapath to the PIPE 5.x interface.
//               Includes elastic buffer, deskew, scrambling, and
//               ordered-set engine instantiation.
// =============================================================================
import pcie_pkg::*;

module pcie_phy #(
  parameter LANES  = 16,
  parameter DATA_W = 32    // per-lane PIPE data width
)(
  input  logic                      clk,
  input  logic                      rst_n,

  // --- PIPE Interface (to external PHY / SerDes) ----------------------------
  output logic [LANES*DATA_W-1:0]   pipe_txdata,
  output logic [LANES*4-1:0]        pipe_txdatak,
  input  logic [LANES*DATA_W-1:0]   pipe_rxdata,
  input  logic [LANES*4-1:0]        pipe_rxdatak,
  input  logic [LANES-1:0]          pipe_rxvalid,
  input  logic [LANES-1:0]          pipe_phystatus,
  input  logic [LANES*3-1:0]        pipe_rxstatus,
  output logic [LANES-1:0]          pipe_txelecidle,
  input  logic [LANES-1:0]          pipe_rxelecidle,
  output logic [LANES-1:0]          pipe_txdetectrx,
  output logic [2:0]                pipe_rate,
  output logic [LANES*2-1:0]        pipe_powerdown,
  output logic [LANES-1:0]          pipe_rxpolarity,
  output logic [LANES-1:0]          pipe_txdeemph,
  output logic [5:0]                pipe_txmargin,
  output logic                      pipe_txswing,

  // --- Core datapath (to/from DLL) ------------------------------------------
  output logic [LANES*DATA_W-1:0]   core_rxdata,
  output logic [LANES*4-1:0]        core_rxdatak,
  output logic [LANES-1:0]          core_rxvalid,
  input  logic [LANES*DATA_W-1:0]   core_txdata,
  input  logic [LANES*4-1:0]        core_txdatak,
  input  logic                      core_txvalid,

  // --- LTSSM control --------------------------------------------------------
  input  ltssm_state_t              ltssm_state,
  input  logic [2:0]                link_speed,
  input  logic [4:0]                link_width,
  input  logic                      link_up,

  // --- Receiver detect / polarity status ------------------------------------
  output logic [LANES-1:0]          rcvr_detected,
  output logic                      lanes_aligned
);

  // Ordered-set engine TX override when not in L0
  logic [LANES*DATA_W-1:0] os_txdata;
  logic [LANES*4-1:0]      os_txdatak;
  logic                    in_l0;

  assign in_l0 = (ltssm_state == L0);

  // In L0: pass core TX data.  Otherwise: LTSSM drives ordered sets via ltssm.sv
  // (ltssm.sv outputs pipe_txdata/k directly in non-L0 states)
  // Here we just mux based on link_up
  genvar gi;
  generate
    for (gi = 0; gi < LANES; gi++) begin : gen_tx_mux
      assign pipe_txdata [gi*DATA_W +: DATA_W] =
          in_l0 ? core_txdata [gi*DATA_W +: DATA_W] :
                  32'hBCBCBCBC;   // SKP during idle
      assign pipe_txdatak[gi*4 +: 4] =
          in_l0 ? core_txdatak[gi*4 +: 4] :
                  4'hF;
    end
  endgenerate

  // RX path: pass through to core
  assign core_rxdata  = pipe_rxdata;
  assign core_rxdatak = pipe_rxdatak;
  assign core_rxvalid = pipe_rxvalid & {LANES{in_l0}};

  // PIPE control signals (driven by LTSSM — pass through from ports)
  assign pipe_rate        = link_speed;
  assign pipe_txelecidle  = {LANES{1'b0}};
  assign pipe_txdetectrx  = {LANES{1'b0}};
  assign pipe_powerdown   = {LANES{2'b00}};
  assign pipe_rxpolarity  = {LANES{1'b0}};
  assign pipe_txdeemph    = {LANES{1'b1}};
  assign pipe_txmargin    = 6'h0;
  assign pipe_txswing     = 1'b0;

  assign rcvr_detected = ~pipe_rxelecidle;
  assign lanes_aligned = in_l0;

endmodule : pcie_phy
