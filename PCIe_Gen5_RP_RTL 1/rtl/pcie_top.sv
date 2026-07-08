// =============================================================================
// File        : pcie_top.sv
// Description : PCIe Gen5 Top-Level — flat-port interface, instantiates
//               reset_ctrl and pcie_controller.
// =============================================================================
import pcie_pkg::*;

module pcie_top #(
  parameter LANES      = 16,
  parameter GEN        = 5,
  parameter DATA_W     = 512,
  parameter VENDOR_ID  = 16'hABCD,
  parameter DEVICE_ID  = 16'h0001
)(
  // ---- Clock and Reset -------------------------------------------------------
  input  logic                 core_clk,
  input  logic                 por_rst_n,      // Power-on reset (async, active-low)
  input  logic                 perst_n,        // PCIe PERST# (async, active-low)

  // ---- PIPE Interface --------------------------------------------------------
  output logic [LANES*32-1:0]  pipe_txdata,
  output logic [LANES*4-1:0]   pipe_txdatak,
  input  logic [LANES*32-1:0]  pipe_rxdata,
  input  logic [LANES*4-1:0]   pipe_rxdatak,
  input  logic [LANES-1:0]     pipe_rxvalid,
  input  logic [LANES-1:0]     pipe_phystatus,
  input  logic [LANES*3-1:0]   pipe_rxstatus,
  output logic [LANES-1:0]     pipe_txelecidle,
  input  logic [LANES-1:0]     pipe_rxelecidle,
  output logic [LANES-1:0]     pipe_txdetectrx,
  output logic [2:0]           pipe_rate,
  output logic [LANES*2-1:0]   pipe_powerdown,
  output logic [LANES-1:0]     pipe_rxpolarity,
  output logic [LANES-1:0]     pipe_txdeemph,
  output logic [5:0]           pipe_txmargin,
  output logic                 pipe_txswing,

  // ---- AXI4 Master Interface -------------------------------------------------
  output logic [63:0]          m_axi_awaddr,
  output logic [7:0]           m_axi_awlen,
  output logic [2:0]           m_axi_awsize,
  output logic [1:0]           m_axi_awburst,
  output logic [7:0]           m_axi_awid,
  output logic                 m_axi_awvalid,
  input  logic                 m_axi_awready,
  output logic [DATA_W-1:0]    m_axi_wdata,
  output logic [DATA_W/8-1:0]  m_axi_wstrb,
  output logic                 m_axi_wlast,
  output logic                 m_axi_wvalid,
  input  logic                 m_axi_wready,
  input  logic [1:0]           m_axi_bresp,
  input  logic                 m_axi_bvalid,
  output logic                 m_axi_bready,
  output logic [63:0]          m_axi_araddr,
  output logic [7:0]           m_axi_arlen,
  output logic [2:0]           m_axi_arsize,
  output logic [1:0]           m_axi_arburst,
  output logic [7:0]           m_axi_arid,
  output logic                 m_axi_arvalid,
  input  logic                 m_axi_arready,
  input  logic [DATA_W-1:0]    m_axi_rdata,
  input  logic [7:0]           m_axi_rid,
  input  logic [1:0]           m_axi_rresp,
  input  logic                 m_axi_rlast,
  input  logic                 m_axi_rvalid,
  output logic                 m_axi_rready,

  // ---- APB Slave (Config Space) ----------------------------------------------
  input  logic [11:0]          s_apb_paddr,
  input  logic                 s_apb_psel,
  input  logic                 s_apb_penable,
  input  logic                 s_apb_pwrite,
  input  logic [31:0]          s_apb_pwdata,
  output logic [31:0]          s_apb_prdata,
  output logic                 s_apb_pready,
  output logic                 s_apb_pslverr,

  // ---- Status / Debug --------------------------------------------------------
  output logic [5:0]           ltssm_state,    // ltssm_state_t cast to 6-bit
  output logic [2:0]           link_speed,
  output logic [4:0]           link_width,
  output logic                 link_up,
  output logic                 dl_active,
  output logic                 replay_active,
  output logic                 fc_init_done,
  output logic [7:0]           fc_ph_credits,
  output logic [11:0]          fc_pd_credits,
  output logic [7:0]           fc_nph_credits,
  output logic [11:0]          fc_npd_credits,
  output logic [7:0]           fc_cplh_credits,
  output logic [11:0]          fc_cpld_credits,

  // ---- Interrupt -------------------------------------------------------------
  output logic                 intx_request,
  output logic [63:0]          msi_address,
  output logic [31:0]          msi_data,
  output logic                 msi_request,
  input  logic                 msi_grant,

  // ---- Error Flags -----------------------------------------------------------
  output logic                 cfg_err_cor,
  output logic                 cfg_err_nonfatal,
  output logic                 cfg_err_fatal,

  // ---- Test / Error Injection (from TB) -------------------------------------
  input  logic                 inject_nak,
  input  logic                 inject_bad_lcrc,
  input  logic                 inject_ecrc,
  input  logic                 speed_change_req,
  input  logic                 disable_link,
  input  logic                 loopback_req,
  input  logic                 hot_reset_in
);

  // -------------------------------------------------------------------------
  // Internal wires
  // -------------------------------------------------------------------------
  logic           rst_n;
  logic           link_rst_n;
  logic           hot_reset_req;
  ltssm_state_t   ltssm_state_enum;

  // -------------------------------------------------------------------------
  // Reset controller
  // -------------------------------------------------------------------------
  reset_ctrl #(.SYNC_STAGES(3)) u_rst (
    .clk           (core_clk),
    .por_rst_n     (por_rst_n),
    .perst_n       (perst_n),
    .hot_reset_req (hot_reset_req),
    .rst_n         (rst_n),
    .link_rst_n    (link_rst_n)
  );

  // -------------------------------------------------------------------------
  // PCIe Controller
  // -------------------------------------------------------------------------
  pcie_controller #(.LANES(LANES), .GEN(GEN), .DATA_W(DATA_W)) u_ctrl (
    .clk              (core_clk),
    .rst_n            (rst_n),
    .link_rst_n       (link_rst_n),
    .pipe_txdata      (pipe_txdata),
    .pipe_txdatak     (pipe_txdatak),
    .pipe_rxdata      (pipe_rxdata),
    .pipe_rxdatak     (pipe_rxdatak),
    .pipe_rxvalid     (pipe_rxvalid),
    .pipe_phystatus   (pipe_phystatus),
    .pipe_rxstatus    (pipe_rxstatus),
    .pipe_txelecidle  (pipe_txelecidle),
    .pipe_rxelecidle  (pipe_rxelecidle),
    .pipe_txdetectrx  (pipe_txdetectrx),
    .pipe_rate        (pipe_rate),
    .pipe_powerdown   (pipe_powerdown),
    .pipe_rxpolarity  (pipe_rxpolarity),
    .pipe_txdeemph    (pipe_txdeemph),
    .pipe_txmargin    (pipe_txmargin),
    .pipe_txswing     (pipe_txswing),
    .m_axi_awaddr     (m_axi_awaddr),
    .m_axi_awlen      (m_axi_awlen),
    .m_axi_awsize     (m_axi_awsize),
    .m_axi_awburst    (m_axi_awburst),
    .m_axi_awid       (m_axi_awid),
    .m_axi_awvalid    (m_axi_awvalid),
    .m_axi_awready    (m_axi_awready),
    .m_axi_wdata      (m_axi_wdata),
    .m_axi_wstrb      (m_axi_wstrb),
    .m_axi_wlast      (m_axi_wlast),
    .m_axi_wvalid     (m_axi_wvalid),
    .m_axi_wready     (m_axi_wready),
    .m_axi_bresp      (m_axi_bresp),
    .m_axi_bvalid     (m_axi_bvalid),
    .m_axi_bready     (m_axi_bready),
    .m_axi_araddr     (m_axi_araddr),
    .m_axi_arlen      (m_axi_arlen),
    .m_axi_arsize     (m_axi_arsize),
    .m_axi_arburst    (m_axi_arburst),
    .m_axi_arid       (m_axi_arid),
    .m_axi_arvalid    (m_axi_arvalid),
    .m_axi_arready    (m_axi_arready),
    .m_axi_rdata      (m_axi_rdata),
    .m_axi_rid        (m_axi_rid),
    .m_axi_rresp      (m_axi_rresp),
    .m_axi_rlast      (m_axi_rlast),
    .m_axi_rvalid     (m_axi_rvalid),
    .m_axi_rready     (m_axi_rready),
    .s_apb_paddr      (s_apb_paddr),
    .s_apb_psel       (s_apb_psel),
    .s_apb_penable    (s_apb_penable),
    .s_apb_pwrite     (s_apb_pwrite),
    .s_apb_pwdata     (s_apb_pwdata),
    .s_apb_prdata     (s_apb_prdata),
    .s_apb_pready     (s_apb_pready),
    .s_apb_pslverr    (s_apb_pslverr),
    .ltssm_state      (ltssm_state_enum),
    .link_speed       (link_speed),
    .link_width       (link_width),
    .link_up          (link_up),
    .dl_active        (dl_active),
    .replay_active    (replay_active),
    .replay_timeout_o (),
    .fc_ph_credits    (fc_ph_credits),
    .fc_pd_credits    (fc_pd_credits),
    .fc_nph_credits   (fc_nph_credits),
    .fc_npd_credits   (fc_npd_credits),
    .fc_cplh_credits  (fc_cplh_credits),
    .fc_cpld_credits  (fc_cpld_credits),
    .fc_init_done     (fc_init_done),
    .intx_request     (intx_request),
    .msi_address      (msi_address),
    .msi_data         (msi_data),
    .msi_request      (msi_request),
    .msi_grant        (msi_grant),
    .cfg_err_cor      (cfg_err_cor),
    .cfg_err_nonfatal (cfg_err_nonfatal),
    .cfg_err_fatal    (cfg_err_fatal),
    .inject_nak       (inject_nak),
    .inject_bad_lcrc  (inject_bad_lcrc),
    .inject_ecrc      (inject_ecrc),
    .speed_change_req (speed_change_req),
    .disable_link     (disable_link),
    .loopback_req     (loopback_req),
    .hot_reset_in     (hot_reset_in)
  );

  // Cast enum to 6-bit output
  assign ltssm_state   = 6'(ltssm_state_enum);

  // Hot-reset request from controller back to reset_ctrl
  assign hot_reset_req = u_ctrl.u_ltssm.hot_reset_req;

endmodule : pcie_top
