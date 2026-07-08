// =============================================================================
// File        : interrupt_ctrl.sv
// Description : PCIe Interrupt Controller — supports INTx (legacy) and MSI.
// =============================================================================
module interrupt_ctrl (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        dl_active,

  // From application / TL
  input  logic        app_intx,       // Assert INTx
  input  logic        app_msi_req,    // MSI request from application

  // MSI configuration (from config space)
  input  logic        msi_en,
  input  logic [63:0] msi_addr,
  input  logic [31:0] msi_data_cfg,
  input  logic [2:0]  msi_vectors,

  // Interrupt grant (from upstream / host)
  input  logic        intx_grant,

  // Outputs
  output logic        intx_request,
  output logic [63:0] msi_address,
  output logic [31:0] msi_data,
  output logic        msi_request,
  input  logic        msi_grant
);

  logic intx_pending;
  logic msi_pending;
  logic [7:0] msi_cnt;

  // INTx handling
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      intx_pending <= 1'b0;
    end else if (app_intx && dl_active) begin
      intx_pending <= 1'b1;
    end else if (intx_grant) begin
      intx_pending <= 1'b0;
    end
  end
  assign intx_request = intx_pending;

  // MSI handling
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      msi_pending <= 1'b0;
      msi_cnt     <= 8'd0;
    end else if (app_msi_req && msi_en && dl_active) begin
      msi_pending <= 1'b1;
    end else if (msi_grant && msi_pending) begin
      msi_pending <= 1'b0;
      msi_cnt     <= msi_cnt + 1;
    end
  end

  assign msi_request = msi_pending;
  assign msi_address = msi_addr;
  assign msi_data    = msi_data_cfg + 32'(msi_cnt & ((1 << msi_vectors) - 1));

endmodule : interrupt_ctrl
