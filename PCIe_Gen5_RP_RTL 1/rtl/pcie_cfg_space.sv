// =============================================================================
// File        : pcie_cfg_space.sv
// Description : PCIe Type-0 Configuration Space register file.
//               Accessed via APB slave interface.
//               Implements: Vendor/Device ID, Command/Status, BAR0-5,
//               PCIe Capability, MSI Capability, PM Capability.
// =============================================================================
module pcie_cfg_space #(
  parameter VENDOR_ID   = 16'hABCD,
  parameter DEVICE_ID   = 16'h0001,
  parameter CLASS_CODE  = 24'h060400   // PCI-to-PCI bridge
)(
  input  logic        clk,
  input  logic        rst_n,

  // APB slave interface
  input  logic [11:0] s_apb_paddr,
  input  logic        s_apb_psel,
  input  logic        s_apb_penable,
  input  logic        s_apb_pwrite,
  input  logic [31:0] s_apb_pwdata,
  output logic [31:0] s_apb_prdata,
  output logic        s_apb_pready,
  output logic        s_apb_pslverr,

  // Configuration outputs to controller
  output logic        bus_master_en,
  output logic        mem_space_en,
  output logic        io_space_en,
  output logic [63:0] bar0_base,
  output logic [63:0] bar2_base,
  output logic        msi_en,
  output logic [63:0] msi_addr,
  output logic [31:0] msi_data,
  output logic [2:0]  msi_vectors,
  output logic        msix_en,
  output logic [2:0]  power_state,

  // Error status inputs
  input  logic        correctable_err,
  input  logic        nonfatal_err,
  input  logic        fatal_err
);

  // -------------------------------------------------------------------------
  // Register file (DW-indexed, 4KB config space = 1024 DWs)
  // -------------------------------------------------------------------------
  logic [31:0] cfg_regs [256];

  // Type-0 header fields
  localparam ADDR_VID_DID      = 12'h000;
  localparam ADDR_CMD_STS      = 12'h004;
  localparam ADDR_CLASS_REV    = 12'h008;
  localparam ADDR_HDR_TYPE     = 12'h00C;
  localparam ADDR_BAR0         = 12'h010;
  localparam ADDR_BAR1         = 12'h014;
  localparam ADDR_BAR2         = 12'h018;
  localparam ADDR_BAR3         = 12'h01C;
  localparam ADDR_BAR4         = 12'h020;
  localparam ADDR_BAR5         = 12'h024;
  localparam ADDR_SUBSYS       = 12'h02C;
  localparam ADDR_CAP_PTR      = 12'h034;
  localparam ADDR_INTLINE      = 12'h03C;
  // PCIe Capability at offset 0x40
  localparam ADDR_PCIE_CAP     = 12'h040;
  localparam ADDR_PCIE_DEVCAP  = 12'h044;
  localparam ADDR_PCIE_DEVCTL  = 12'h048;
  localparam ADDR_PCIE_LNKCAP  = 12'h04C;
  localparam ADDR_PCIE_LNKCTL  = 12'h050;
  localparam ADDR_PCIE_LNKSTS  = 12'h052;
  // MSI Capability at offset 0x60
  localparam ADDR_MSI_CAP      = 12'h060;
  localparam ADDR_MSI_ADDR_LO  = 12'h064;
  localparam ADDR_MSI_ADDR_HI  = 12'h068;
  localparam ADDR_MSI_DATA     = 12'h06C;
  // PM Capability at offset 0x80
  localparam ADDR_PM_CAP       = 12'h080;
  localparam ADDR_PM_CSR       = 12'h084;

  // -------------------------------------------------------------------------
  // Register reset values
  // -------------------------------------------------------------------------
  integer idx;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (idx = 0; idx < 256; idx++)
        cfg_regs[idx] <= 32'h0;
      // Type-0 header
      cfg_regs[ADDR_VID_DID>>2]    <= {DEVICE_ID, VENDOR_ID};
      cfg_regs[ADDR_CMD_STS>>2]    <= 32'h00100000;  // Capabilities list
      cfg_regs[ADDR_CLASS_REV>>2]  <= {CLASS_CODE, 8'h01};
      cfg_regs[ADDR_HDR_TYPE>>2]   <= 32'h00000000;  // Type 0
      cfg_regs[ADDR_BAR0>>2]       <= 32'hFFFFFFF0;  // 64-bit BAR0
      cfg_regs[ADDR_BAR1>>2]       <= 32'h00000000;
      cfg_regs[ADDR_BAR2>>2]       <= 32'hFFFFF000;  // 4KB BAR2
      cfg_regs[ADDR_SUBSYS>>2]     <= {DEVICE_ID, VENDOR_ID};
      cfg_regs[ADDR_CAP_PTR>>2]    <= 32'h00000040;  // PCIe cap at 0x40
      cfg_regs[ADDR_INTLINE>>2]    <= 32'h000001FF;  // INTA#
      // PCIe Capability
      cfg_regs[ADDR_PCIE_CAP>>2]   <= 32'h00020010;  // PCIe Endpoint, v2
      cfg_regs[ADDR_PCIE_DEVCAP>>2]<= 32'h00008F02;  // MaxPayload 512B
      cfg_regs[ADDR_PCIE_LNKCAP>>2]<= 32'h00041F85;  // Gen5 x16
      // MSI Capability
      cfg_regs[ADDR_MSI_CAP>>2]    <= 32'h00700005;  // 8 vectors capable
      // PM Capability
      cfg_regs[ADDR_PM_CAP>>2]     <= 32'h00020001;  // PM v1.2
    end else begin
      // Write path
      if (s_apb_psel && s_apb_penable && s_apb_pwrite) begin
        automatic logic [7:0] widx = s_apb_paddr[9:2];
        case (s_apb_paddr)
          ADDR_CMD_STS   : cfg_regs[widx] <= s_apb_pwdata | (correctable_err << 16);
          ADDR_BAR0      : cfg_regs[widx] <= s_apb_pwdata;
          ADDR_BAR1      : cfg_regs[widx] <= s_apb_pwdata;
          ADDR_BAR2      : cfg_regs[widx] <= s_apb_pwdata;
          ADDR_MSI_CAP   : cfg_regs[widx] <= s_apb_pwdata;
          ADDR_MSI_ADDR_LO: cfg_regs[widx] <= s_apb_pwdata;
          ADDR_MSI_ADDR_HI: cfg_regs[widx] <= s_apb_pwdata;
          ADDR_MSI_DATA  : cfg_regs[widx] <= s_apb_pwdata;
          ADDR_PM_CSR    : cfg_regs[widx] <= s_apb_pwdata;
          default        : ; // read-only
        endcase
      end
      // Status updates
      if (correctable_err || nonfatal_err || fatal_err)
        cfg_regs[ADDR_CMD_STS>>2][19] <= 1'b1;
    end
  end

  // APB read
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s_apb_prdata  <= '0;
      s_apb_pready  <= 1'b0;
      s_apb_pslverr <= 1'b0;
    end else begin
      s_apb_pready  <= s_apb_psel && s_apb_penable;
      s_apb_prdata  <= cfg_regs[s_apb_paddr[9:2]];
      s_apb_pslverr <= 1'b0;
    end
  end

  // -------------------------------------------------------------------------
  // Configuration outputs
  // -------------------------------------------------------------------------
  assign bus_master_en = cfg_regs[ADDR_CMD_STS>>2][2];
  assign mem_space_en  = cfg_regs[ADDR_CMD_STS>>2][1];
  assign io_space_en   = cfg_regs[ADDR_CMD_STS>>2][0];
  assign bar0_base     = {cfg_regs[ADDR_BAR1>>2], cfg_regs[ADDR_BAR0>>2] & ~32'hF};
  assign bar2_base     = {32'h0, cfg_regs[ADDR_BAR2>>2] & ~32'hFFF};
  assign msi_en        = cfg_regs[ADDR_MSI_CAP>>2][16];
  assign msi_addr      = {cfg_regs[ADDR_MSI_ADDR_HI>>2], cfg_regs[ADDR_MSI_ADDR_LO>>2]};
  assign msi_data      = cfg_regs[ADDR_MSI_DATA>>2];
  assign msi_vectors   = cfg_regs[ADDR_MSI_CAP>>2][19:17];
  assign msix_en       = 1'b0;
  assign power_state   = cfg_regs[ADDR_PM_CSR>>2][1:0];

endmodule : pcie_cfg_space
