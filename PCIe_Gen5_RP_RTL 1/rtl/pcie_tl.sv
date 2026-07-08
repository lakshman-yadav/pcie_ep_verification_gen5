// =============================================================================
// File        : pcie_tl.sv
// Description : PCIe Transaction Layer.
//               Handles TLP packetization/depacketization, tag management,
//               completion timeout, BAR decode, and AXI4 master interface.
// =============================================================================
import pcie_pkg::*;

module pcie_tl #(
  parameter DATA_W    = 512,
  parameter AXI_AW    = 64,
  parameter AXI_DW    = 512,
  parameter AXI_IDW   = 8,
  parameter TAG_COUNT = 256
)(
  input  logic                 clk,
  input  logic                 rst_n,
  input  logic                 dl_active,   // DL layer ready

  // ----- DLL RX → TL --------------------------------------------------------
  input  logic [DATA_W-1:0]    dll_rx_data,
  input  logic                 dll_rx_valid,
  input  logic                 dll_rx_sop,
  input  logic                 dll_rx_eop,
  output logic                 dll_rx_ready,

  // ----- TL → DLL TX --------------------------------------------------------
  output logic [DATA_W-1:0]    dll_tx_data,
  output logic                 dll_tx_valid,
  output logic                 dll_tx_sop,
  output logic                 dll_tx_eop,
  input  logic                 dll_tx_ready,

  // ----- AXI4 Master (DMA to system memory) ---------------------------------
  output logic [AXI_AW-1:0]   m_axi_awaddr,
  output logic [7:0]           m_axi_awlen,
  output logic [2:0]           m_axi_awsize,
  output logic [1:0]           m_axi_awburst,
  output logic [AXI_IDW-1:0]  m_axi_awid,
  output logic                 m_axi_awvalid,
  input  logic                 m_axi_awready,
  output logic [AXI_DW-1:0]   m_axi_wdata,
  output logic [AXI_DW/8-1:0] m_axi_wstrb,
  output logic                 m_axi_wlast,
  output logic                 m_axi_wvalid,
  input  logic                 m_axi_wready,
  input  logic [1:0]           m_axi_bresp,
  input  logic                 m_axi_bvalid,
  output logic                 m_axi_bready,
  output logic [AXI_AW-1:0]   m_axi_araddr,
  output logic [7:0]           m_axi_arlen,
  output logic [2:0]           m_axi_arsize,
  output logic [1:0]           m_axi_arburst,
  output logic [AXI_IDW-1:0]  m_axi_arid,
  output logic                 m_axi_arvalid,
  input  logic                 m_axi_arready,
  input  logic [AXI_DW-1:0]   m_axi_rdata,
  input  logic [AXI_IDW-1:0]  m_axi_rid,
  input  logic [1:0]           m_axi_rresp,
  input  logic                 m_axi_rlast,
  input  logic                 m_axi_rvalid,
  output logic                 m_axi_rready,

  // ----- Configuration (from cfg_space) -------------------------------------
  input  logic                 bus_master_en,
  input  logic [63:0]          bar0_base,
  input  logic                 msi_en,
  input  logic [63:0]          msi_addr_cfg,
  input  logic [31:0]          msi_data_cfg,

  // ----- MSI / interrupt request to interrupt_ctrl -------------------------
  output logic                 app_msi_req,
  output logic                 app_intx,

  // ----- Error reporting ----------------------------------------------------
  output logic                 ecrc_error,
  output logic                 malformed_tlp,
  output logic                 unsupported_req,
  output logic                 poisoned_tlp,
  output logic                 cpl_timeout
);

  // -------------------------------------------------------------------------
  // TLP header extraction (simplified 3DW / 4DW decode)
  // -------------------------------------------------------------------------
  logic [7:0]  rx_fmt_type;
  logic [9:0]  rx_length;
  logic [15:0] rx_requester_id;
  logic [9:0]  rx_tag;
  logic [63:0] rx_address;
  logic [31:0] rx_data_dw0;
  logic        is_4dw;
  logic        is_write, is_read, is_cpl, is_cfg, is_msg;
  logic        rx_tlp_valid;

  assign rx_fmt_type     = dll_rx_data[7:0];
  assign rx_length       = dll_rx_data[25:16];
  assign rx_requester_id = dll_rx_data[47:32];
  assign rx_tag          = dll_rx_data[57:48];
  assign is_4dw          = rx_fmt_type[5];
  assign rx_address      = is_4dw ? dll_rx_data[191:128] : {32'h0, dll_rx_data[159:128]};
  assign rx_data_dw0     = is_4dw ? dll_rx_data[223:192] : dll_rx_data[191:160];

  // TLP type decode
  assign is_write  = (rx_fmt_type[6:5] == 2'b10) && !rx_fmt_type[3];
  assign is_read   = (rx_fmt_type[6:5] == 2'b00) && !rx_fmt_type[3];
  assign is_cpl    = (rx_fmt_type[4:0] == 5'b01010);
  assign is_cfg    = (rx_fmt_type[2:0] == 3'b100);
  assign is_msg    = rx_fmt_type[4:3] == 2'b10;
  assign rx_tlp_valid = dll_rx_valid && dll_rx_sop;

  // -------------------------------------------------------------------------
  // Tag tracking (outstanding read requests)
  // -------------------------------------------------------------------------
  logic [TAG_COUNT-1:0] tag_active;
  logic [9:0]           tag_alloc;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tag_active <= '0;
      tag_alloc  <= '0;
    end else if (dl_active) begin
      if (rx_tlp_valid && is_read) begin
        tag_active[rx_tag] <= 1'b1;
        tag_alloc          <= rx_tag + 1;
      end
      if (rx_tlp_valid && is_cpl && tag_active[rx_tag]) begin
        tag_active[rx_tag] <= 1'b0;
      end
    end
  end

  // -------------------------------------------------------------------------
  // AXI4 Master — Memory Write path
  // -------------------------------------------------------------------------
  logic aw_pending, w_pending;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      aw_pending     <= 1'b0;
      w_pending      <= 1'b0;
      m_axi_awvalid  <= 1'b0;
      m_axi_wvalid   <= 1'b0;
    end else if (rx_tlp_valid && is_write && bus_master_en) begin
      // Issue AXI write
      m_axi_awaddr   <= rx_address;
      m_axi_awlen    <= 8'(rx_length - 1);
      m_axi_awsize   <= 3'h6;    // 64-byte beat
      m_axi_awburst  <= 2'b01;   // INCR
      m_axi_awid     <= 8'(rx_tag);
      m_axi_awvalid  <= 1'b1;
      m_axi_wdata    <= dll_rx_data;
      m_axi_wstrb    <= {(AXI_DW/8){1'b1}};
      m_axi_wlast    <= 1'b1;
      m_axi_wvalid   <= 1'b1;
      aw_pending     <= 1'b1;
      w_pending      <= 1'b1;
    end else begin
      if (m_axi_awready) m_axi_awvalid <= 1'b0;
      if (m_axi_wready)  m_axi_wvalid  <= 1'b0;
    end
  end

  assign m_axi_bready = 1'b1;

  // -------------------------------------------------------------------------
  // AXI4 Master — Memory Read path
  // -------------------------------------------------------------------------
  logic [9:0] pending_tag;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      m_axi_arvalid <= 1'b0;
      pending_tag   <= '0;
    end else if (rx_tlp_valid && is_read && bus_master_en) begin
      m_axi_araddr  <= rx_address;
      m_axi_arlen   <= 8'(rx_length - 1);
      m_axi_arsize  <= 3'h6;
      m_axi_arburst <= 2'b01;
      m_axi_arid    <= 8'(rx_tag);
      m_axi_arvalid <= 1'b1;
      pending_tag   <= rx_tag;
    end else if (m_axi_arready) begin
      m_axi_arvalid <= 1'b0;
    end
  end

  assign m_axi_rready = 1'b1;

  // -------------------------------------------------------------------------
  // Completion generation — send CplD for read completions
  // -------------------------------------------------------------------------
  logic cpl_pending;
  logic [DATA_W-1:0] cpl_tlp;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      cpl_pending <= 1'b0;
    end else if (m_axi_rvalid && m_axi_rlast && !cpl_pending) begin
      // Build CplD TLP
      cpl_tlp[7:0]   <= 8'h4A;           // TLP_CplD
      cpl_tlp[25:16] <= rx_length;
      cpl_tlp[47:32] <= 16'h0001;        // completer ID
      cpl_tlp[63:48] <= {13'h0, 3'h0};   // byte count
      cpl_tlp[79:64] <= rx_requester_id;
      cpl_tlp[89:80] <= pending_tag;
      cpl_tlp[DATA_W-1:90] <= '0;
      cpl_pending    <= 1'b1;
    end else if (dll_tx_ready && cpl_pending) begin
      cpl_pending    <= 1'b0;
    end
  end

  assign dll_tx_data  = cpl_tlp;
  assign dll_tx_valid = cpl_pending;
  assign dll_tx_sop   = cpl_pending;
  assign dll_tx_eop   = cpl_pending;
  assign dll_rx_ready = 1'b1;

  // -------------------------------------------------------------------------
  // Error detection (simplified)
  // -------------------------------------------------------------------------
  assign ecrc_error     = 1'b0;  // ECRC is optional; hook for injection
  assign malformed_tlp  = rx_tlp_valid && (rx_length == 0);
  assign unsupported_req = rx_tlp_valid && is_msg && !is_cpl;
  assign poisoned_tlp   = dll_rx_data[14] && rx_tlp_valid;  // EP bit
  assign cpl_timeout    = 1'b0;

  // MSI: message TLP triggers MSI request
  assign app_msi_req = rx_tlp_valid && is_msg;
  assign app_intx    = 1'b0;

endmodule : pcie_tl
