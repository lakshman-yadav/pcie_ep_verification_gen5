// =============================================================================
// File        : error_handler.sv
// Description : PCIe Error Detection and Reporting — ECRC, Malformed TLP,
//               Replay-Timeout, FC Error, Unsupported Request, AER basics.
// =============================================================================
module error_handler (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        dl_active,

  // Error condition inputs
  input  logic        ecrc_error,         // ECRC check failed
  input  logic        malformed_tlp,      // Malformed TLP detected
  input  logic        replay_timeout,     // DLL replay timeout
  input  logic        fc_underflow,       // FC credit underflow
  input  logic        unsupported_req,    // Unsupported TLP type
  input  logic        poisoned_tlp,       // Poisoned TLP received
  input  logic        cpl_timeout,        // Completion timeout
  input  logic        bad_dllp,           // Bad DLLP CRC

  // Error status outputs
  output logic        cfg_err_cor,        // Correctable error
  output logic        cfg_err_nonfatal,   // Non-fatal uncorrectable
  output logic        cfg_err_fatal,      // Fatal error

  // AER error log
  output logic [31:0] aer_uncor_status,
  output logic [31:0] aer_cor_status,
  output logic [31:0] aer_header_log [4],  // First 4 DWs of offending TLP

  // Error reporting to system
  output logic        err_report_valid
);

  logic [31:0] uncor_status, cor_status;

  // Correctable errors
  assign cor_status = {
    26'h0,
    bad_dllp,       // [5] Bad DLLP
    replay_timeout, // [4] Replay timer timeout
    1'b0,           // [3] Replay num rollover
    1'b0,           // [2] Advisory non-fatal
    ecrc_error,     // [1] ECRC error (if ECRC checking enabled)
    1'b0            // [0]
  };

  // Non-fatal / Fatal uncorrectable errors
  assign uncor_status = {
    26'h0,
    fc_underflow,   // [5] FC protocol error
    cpl_timeout,    // [4] Completion timeout
    malformed_tlp,  // [3] Malformed TLP
    poisoned_tlp,   // [2] Poisoned TLP
    unsupported_req,// [1] Unsupported Request
    1'b0            // [0]
  };

  assign cfg_err_cor      = |cor_status;
  assign cfg_err_nonfatal = |uncor_status;
  assign cfg_err_fatal    = malformed_tlp;  // Fatal by default

  assign aer_cor_status   = cor_status;
  assign aer_uncor_status = uncor_status;

  // Latch error header (simplified)
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      aer_header_log[0] <= '0;
      aer_header_log[1] <= '0;
      aer_header_log[2] <= '0;
      aer_header_log[3] <= '0;
    end else if (malformed_tlp || unsupported_req) begin
      aer_header_log[0] <= 32'hDEAD0001;
      aer_header_log[1] <= 32'h00000000;
      aer_header_log[2] <= 32'h00000000;
      aer_header_log[3] <= 32'h00000000;
    end
  end

  assign err_report_valid = cfg_err_cor || cfg_err_nonfatal || cfg_err_fatal;

endmodule : error_handler
