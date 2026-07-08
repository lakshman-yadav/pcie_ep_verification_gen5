// =============================================================================
// File        : pcie_controller.sv
// Description : PCIe Gen5 Controller — instantiates all sub-layers.
// =============================================================================
import pcie_pkg::*;

module pcie_controller #(
  parameter LANES  = 16,
  parameter GEN    = 5,
  parameter DATA_W = 512
)(
  input  logic                 clk,
  input  logic                 rst_n,
  input  logic                 link_rst_n,

  // PIPE interface (pass-through to/from pcie_phy)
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

  // AXI4 Master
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

  // APB Slave (config space)
  input  logic [11:0]          s_apb_paddr,
  input  logic                 s_apb_psel,
  input  logic                 s_apb_penable,
  input  logic                 s_apb_pwrite,
  input  logic [31:0]          s_apb_pwdata,
  output logic [31:0]          s_apb_prdata,
  output logic                 s_apb_pready,
  output logic                 s_apb_pslverr,

  // Status / debug
  output ltssm_state_t         ltssm_state,
  output logic [2:0]           link_speed,
  output logic [4:0]           link_width,
  output logic                 link_up,
  output logic                 dl_active,
  output logic                 replay_active,
  output logic                 replay_timeout_o,
  output logic [7:0]           fc_ph_credits,
  output logic [11:0]          fc_pd_credits,
  output logic [7:0]           fc_nph_credits,
  output logic [11:0]          fc_npd_credits,
  output logic [7:0]           fc_cplh_credits,
  output logic [11:0]          fc_cpld_credits,
  output logic                 fc_init_done,

  // Interrupt
  output logic                 intx_request,
  output logic [63:0]          msi_address,
  output logic [31:0]          msi_data,
  output logic                 msi_request,
  input  logic                 msi_grant,

  // Error
  output logic                 cfg_err_cor,
  output logic                 cfg_err_nonfatal,
  output logic                 cfg_err_fatal,

  // Error injection (from TB)
  input  logic                 inject_nak,
  input  logic                 inject_bad_lcrc,
  input  logic                 inject_ecrc,

  // Control
  input  logic                 speed_change_req,
  input  logic                 disable_link,
  input  logic                 loopback_req,
  input  logic                 hot_reset_in
);

  // -------------------------------------------------------------------------
  // Internal wires
  // -------------------------------------------------------------------------
  // TL ↔ DLL
  logic [DATA_W-1:0] tl_dll_tx_data;
  logic              tl_dll_tx_valid, tl_dll_tx_sop, tl_dll_tx_eop, tl_dll_tx_ready;
  logic [DATA_W-1:0] dll_tl_rx_data;
  logic              dll_tl_rx_valid, dll_tl_rx_sop, dll_tl_rx_eop, dll_tl_rx_ready;

  // DLL ↔ PHY
  logic [LANES*32-1:0] dll_phy_txdata;
  logic [LANES*4-1:0]  dll_phy_txdatak;
  logic                dll_phy_txvalid;
  logic [LANES*32-1:0] phy_dll_rxdata;
  logic [LANES*4-1:0]  phy_dll_rxdatak;
  logic [LANES-1:0]    phy_dll_rxvalid;

  // Config space → controller
  logic              bus_master_en;
  logic [63:0]       bar0_base;
  logic              msi_en;
  logic [63:0]       msi_addr_cfg;
  logic [31:0]       msi_data_cfg;
  logic [2:0]        msi_vectors;
  logic              msix_en;
  logic [2:0]        power_state_cfg;

  // Error signals
  logic ecrc_err_tl, malformed_tlp, unsupported_req, poisoned_tlp, cpl_timeout;
  logic replay_timeout_int;

  // App interrupt
  logic app_msi_req, app_intx;

  // Hot reset from LTSSM
  logic hot_reset_req_int;

  // LTSSM state
  logic training_done_int;
  logic [1:0] eq_phase_int;

  // -------------------------------------------------------------------------
  // LTSSM
  // -------------------------------------------------------------------------
  ltssm #(.LANES(LANES), .GEN(GEN)) u_ltssm (
    .clk             (clk),
    .rst_n           (link_rst_n),
    .pipe_rxelecidle (pipe_rxelecidle),
    .pipe_phystatus  (pipe_phystatus),
    .pipe_rxvalid    (pipe_rxvalid),
    .pipe_rxdata     (pipe_rxdata),
    .pipe_rate       (pipe_rate),
    .pipe_txelecidle (pipe_txelecidle),
    .pipe_txdetectrx (pipe_txdetectrx),
    .pipe_powerdown  (pipe_powerdown),
    .pipe_txdata     (pipe_txdata),
    .pipe_txdatak    (pipe_txdatak),
    .speed_change_req(speed_change_req),
    .disable_link    (disable_link),
    .loopback_req    (loopback_req),
    .hot_reset_in    (hot_reset_in),
    .ltssm_state     (ltssm_state),
    .link_speed      (link_speed),
    .link_width      (link_width),
    .link_up         (link_up),
    .training_done   (training_done_int),
    .eq_phase        (eq_phase_int),
    .hot_reset_req   (hot_reset_req_int)
  );

  // -------------------------------------------------------------------------
  // Data Link Layer
  // -------------------------------------------------------------------------
  pcie_dll #(.LANES(LANES), .DATA_W(DATA_W), .SEQ_W(12)) u_dll (
    .clk             (clk),
    .rst_n           (link_rst_n),
    .link_up         (link_up),
    .tl_tx_data      (tl_dll_tx_data),
    .tl_tx_valid     (tl_dll_tx_valid),
    .tl_tx_sop       (tl_dll_tx_sop),
    .tl_tx_eop       (tl_dll_tx_eop),
    .tl_tx_ready     (tl_dll_tx_ready),
    .tl_rx_data      (dll_tl_rx_data),
    .tl_rx_valid     (dll_tl_rx_valid),
    .tl_rx_sop       (dll_tl_rx_sop),
    .tl_rx_eop       (dll_tl_rx_eop),
    .tl_rx_ready     (dll_tl_rx_ready),
    .phy_tx_data     (dll_phy_txdata),
    .phy_tx_datak    (dll_phy_txdatak),
    .phy_tx_valid    (dll_phy_txvalid),
    .phy_rx_data     (phy_dll_rxdata),
    .phy_rx_datak    (phy_dll_rxdatak),
    .phy_rx_valid    (phy_dll_rxvalid),
    .dl_state        (),
    .dl_active       (dl_active),
    .replay_active   (replay_active),
    .replay_timeout  (replay_timeout_int),
    .fc_ph_credits   (fc_ph_credits),
    .fc_pd_credits   (fc_pd_credits),
    .fc_nph_credits  (fc_nph_credits),
    .fc_npd_credits  (fc_npd_credits),
    .fc_cplh_credits (fc_cplh_credits),
    .fc_cpld_credits (fc_cpld_credits),
    .fc_init_done    (fc_init_done),
    .inject_nak      (inject_nak),
    .inject_bad_lcrc (inject_bad_lcrc)
  );

  assign replay_timeout_o = replay_timeout_int;

  // -------------------------------------------------------------------------
  // PHY — connect DLL outputs to PIPE (in L0), otherwise LTSSM drives
  // -------------------------------------------------------------------------
  // In L0 the DLL owns PIPE TX; outside L0 the LTSSM drives ordered sets
  // (already done inside ltssm.sv).  We OR the two sources safely:
  assign phy_dll_rxdata  = pipe_rxdata;
  assign phy_dll_rxdatak = pipe_rxdatak;
  assign phy_dll_rxvalid = pipe_rxvalid;

  // -------------------------------------------------------------------------
  // Transaction Layer
  // -------------------------------------------------------------------------
  pcie_tl #(.DATA_W(DATA_W), .AXI_AW(64), .AXI_DW(DATA_W), .AXI_IDW(8)) u_tl (
    .clk              (clk),
    .rst_n            (link_rst_n),
    .dl_active        (dl_active),
    .dll_rx_data      (dll_tl_rx_data),
    .dll_rx_valid     (dll_tl_rx_valid),
    .dll_rx_sop       (dll_tl_rx_sop),
    .dll_rx_eop       (dll_tl_rx_eop),
    .dll_rx_ready     (dll_tl_rx_ready),
    .dll_tx_data      (tl_dll_tx_data),
    .dll_tx_valid     (tl_dll_tx_valid),
    .dll_tx_sop       (tl_dll_tx_sop),
    .dll_tx_eop       (tl_dll_tx_eop),
    .dll_tx_ready     (tl_dll_tx_ready),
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
    .bus_master_en    (bus_master_en),
    .bar0_base        (bar0_base),
    .msi_en           (msi_en),
    .msi_addr_cfg     (msi_addr_cfg),
    .msi_data_cfg     (msi_data_cfg),
    .app_msi_req      (app_msi_req),
    .app_intx         (app_intx),
    .ecrc_error       (ecrc_err_tl),
    .malformed_tlp    (malformed_tlp),
    .unsupported_req  (unsupported_req),
    .poisoned_tlp     (poisoned_tlp),
    .cpl_timeout      (cpl_timeout)
  );

  // -------------------------------------------------------------------------
  // Configuration Space
  // -------------------------------------------------------------------------
  pcie_cfg_space u_cfg (
    .clk              (clk),
    .rst_n            (rst_n),
    .s_apb_paddr      (s_apb_paddr),
    .s_apb_psel       (s_apb_psel),
    .s_apb_penable    (s_apb_penable),
    .s_apb_pwrite     (s_apb_pwrite),
    .s_apb_pwdata     (s_apb_pwdata),
    .s_apb_prdata     (s_apb_prdata),
    .s_apb_pready     (s_apb_pready),
    .s_apb_pslverr    (s_apb_pslverr),
    .bus_master_en    (bus_master_en),
    .mem_space_en     (),
    .io_space_en      (),
    .bar0_base        (bar0_base),
    .bar2_base        (),
    .msi_en           (msi_en),
    .msi_addr         (msi_addr_cfg),
    .msi_data         (msi_data_cfg),
    .msi_vectors      (msi_vectors),
    .msix_en          (msix_en),
    .power_state      (power_state_cfg),
    .correctable_err  (cfg_err_cor),
    .nonfatal_err     (cfg_err_nonfatal),
    .fatal_err        (cfg_err_fatal)
  );

  // -------------------------------------------------------------------------
  // Interrupt Controller
  // -------------------------------------------------------------------------
  interrupt_ctrl u_intr (
    .clk           (clk),
    .rst_n         (rst_n),
    .dl_active     (dl_active),
    .app_intx      (app_intx),
    .app_msi_req   (app_msi_req),
    .msi_en        (msi_en),
    .msi_addr      (msi_addr_cfg),
    .msi_data_cfg  (msi_data_cfg),
    .msi_vectors   (msi_vectors),
    .intx_grant    (1'b0),
    .intx_request  (intx_request),
    .msi_address   (msi_address),
    .msi_data      (msi_data),
    .msi_request   (msi_request),
    .msi_grant     (msi_grant)
  );

  // -------------------------------------------------------------------------
  // Error Handler
  // -------------------------------------------------------------------------
  error_handler u_err (
    .clk             (clk),
    .rst_n           (rst_n),
    .dl_active       (dl_active),
    .ecrc_error      (ecrc_err_tl | inject_ecrc),
    .malformed_tlp   (malformed_tlp),
    .replay_timeout  (replay_timeout_int),
    .fc_underflow    (1'b0),
    .unsupported_req (unsupported_req),
    .poisoned_tlp    (poisoned_tlp),
    .cpl_timeout     (cpl_timeout),
    .bad_dllp        (1'b0),
    .cfg_err_cor     (cfg_err_cor),
    .cfg_err_nonfatal(cfg_err_nonfatal),
    .cfg_err_fatal   (cfg_err_fatal),
    .aer_uncor_status(),
    .aer_cor_status  (),
    .aer_header_log  (),
    .err_report_valid()
  );

  // Remaining PIPE signals
  assign pipe_rxpolarity = '0;
  assign pipe_txdeemph   = '0;
  assign pipe_txmargin   = '0;
  assign pipe_txswing    = '0;

endmodule : pcie_controller
