// =============================================================================
// File        : pcie_pkg.sv
// Project     : PCIe Gen5 Controller
// Description : Global parameters, type definitions, and enumerations.
//               NO timeunit/timeprecision (required for Vivado xsim + UVM).
// =============================================================================
package pcie_pkg;

  // ---------------------------------------------------------------------------
  // Physical / Link Parameters
  // ---------------------------------------------------------------------------
  parameter LANES           = 16;
  parameter MAX_GEN         = 5;
  parameter PIPE_DATA_W     = 32;   // per-lane PIPE data width (Gen3+)
  parameter SEQ_NUM_W       = 12;   // DLL sequence-number width
  parameter TAG_W           = 10;   // TLP tag width (PCIe 5.0: 10-bit)
  parameter CREDIT_HDR_W    = 8;    // FC header-credit field width
  parameter CREDIT_DATA_W   = 12;   // FC data-credit field width
  parameter REPLAY_DEPTH    = 4096; // Replay-buffer depth (TLPs)
  parameter VC_COUNT        = 8;    // Virtual channels
  parameter TC_COUNT        = 8;    // Traffic classes

  // ---------------------------------------------------------------------------
  // AXI4 Bus Parameters
  // ---------------------------------------------------------------------------
  parameter AXI_ADDR_W = 64;
  parameter AXI_DATA_W = 512;   // 16 lanes × 32-bit PIPE data
  parameter AXI_ID_W   = 8;
  parameter AXI_LEN_W  = 8;

  // ---------------------------------------------------------------------------
  // Link-Speed Identifiers  (matches PCIe Supported Link Speeds Vector)
  // ---------------------------------------------------------------------------
  parameter SPEED_GEN1 = 3'h1;   //  2.5 GT/s
  parameter SPEED_GEN2 = 3'h2;   //  5.0 GT/s
  parameter SPEED_GEN3 = 3'h3;   //  8.0 GT/s
  parameter SPEED_GEN4 = 3'h4;   // 16.0 GT/s
  parameter SPEED_GEN5 = 3'h5;   // 32.0 GT/s

  // ---------------------------------------------------------------------------
  // LTSSM State Encoding  (6-bit, 30 states)
  // ---------------------------------------------------------------------------
  typedef enum logic [5:0] {
    DETECT_QUIET         = 6'h00,
    DETECT_ACTIVE        = 6'h01,
    POLLING_ACTIVE       = 6'h02,
    POLLING_COMPLIANCE   = 6'h03,
    POLLING_CONFIG       = 6'h04,
    CFG_LINKWD_START     = 6'h05,
    CFG_LINKWD_ACCEPT    = 6'h06,
    CFG_LANENUM_WAIT     = 6'h07,
    CFG_LANENUM_ACCEPT   = 6'h08,
    CFG_COMPLETE         = 6'h09,
    CFG_IDLE             = 6'h0A,
    RECOVERY_RCVLOCK     = 6'h0B,
    RECOVERY_RCVCONFIG   = 6'h0C,
    RECOVERY_IDLE        = 6'h0D,
    RECOVERY_EQ_PH0      = 6'h0E,
    RECOVERY_EQ_PH1      = 6'h0F,
    RECOVERY_EQ_PH2      = 6'h10,
    RECOVERY_EQ_PH3      = 6'h11,
    L0                   = 6'h12,
    L0S_TX               = 6'h13,
    L0S_RX               = 6'h14,
    L1_ENTRY             = 6'h15,
    L1_IDLE              = 6'h16,
    L2_IDLE              = 6'h17,
    L2_TX_WAKE           = 6'h18,
    DISABLED_ST          = 6'h19,
    LOOPBACK_ENTRY       = 6'h1A,
    LOOPBACK_ACTIVE      = 6'h1B,
    LOOPBACK_EXIT        = 6'h1C,
    HOT_RESET            = 6'h1D
  } ltssm_state_t;

  // ---------------------------------------------------------------------------
  // Data-Link Layer State Machine  (3-bit, 6 states)
  // ---------------------------------------------------------------------------
  typedef enum logic [2:0] {
    DL_INACTIVE  = 3'h0,
    DL_INIT      = 3'h1,
    DL_FC_INIT1  = 3'h2,
    DL_FC_INIT2  = 3'h3,
    DL_ACTIVE    = 3'h4,
    DL_DISABLED  = 3'h5
  } dl_state_t;

  // ---------------------------------------------------------------------------
  // TLP Type Encoding  (8-bit: Fmt[2:0] | Type[4:0])
  // ---------------------------------------------------------------------------
  typedef enum logic [7:0] {
    TLP_MRd_3DW   = 8'h00,
    TLP_MRd_4DW   = 8'h20,
    TLP_MWr_3DW   = 8'h40,
    TLP_MWr_4DW   = 8'h60,
    TLP_IORd      = 8'h02,
    TLP_IOWr      = 8'h42,
    TLP_CfgRd0    = 8'h04,
    TLP_CfgWr0    = 8'h44,
    TLP_CfgRd1    = 8'h05,
    TLP_CfgWr1    = 8'h45,
    TLP_Cpl       = 8'h0A,
    TLP_CplD      = 8'h4A,
    TLP_Msg       = 8'h30,
    TLP_MsgD      = 8'h70
  } tlp_type_t;

  // ---------------------------------------------------------------------------
  // DLLP Type Encoding  (8-bit)
  // ---------------------------------------------------------------------------
  typedef enum logic [7:0] {
    DLLP_ACK     = 8'h00,
    DLLP_NAK     = 8'h10,
    DLLP_FC1_P   = 8'h40,
    DLLP_FC1_NP  = 8'h50,
    DLLP_FC1_CPL = 8'h60,
    DLLP_FC2_P   = 8'h44,
    DLLP_FC2_NP  = 8'h54,
    DLLP_FC2_CPL = 8'h64,
    DLLP_FCA_P   = 8'hC0,
    DLLP_FCA_NP  = 8'hD0,
    DLLP_FCA_CPL = 8'hE0
  } dllp_type_t;

  // ---------------------------------------------------------------------------
  // Equalization Phase  (2-bit)
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    EQ_PH0 = 2'h0,
    EQ_PH1 = 2'h1,
    EQ_PH2 = 2'h2,
    EQ_PH3 = 2'h3
  } eq_phase_t;

  // ---------------------------------------------------------------------------
  // Power State  (2-bit)
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    PWR_D0 = 2'h0,
    PWR_D1 = 2'h1,
    PWR_D2 = 2'h2,
    PWR_D3 = 2'h3
  } pwr_state_t;

  // ---------------------------------------------------------------------------
  // Ordered-Set Type Identifiers
  // ---------------------------------------------------------------------------
  parameter OS_TS1   = 4'h1;
  parameter OS_TS2   = 4'h2;
  parameter OS_SKP   = 4'h3;
  parameter OS_FTS   = 4'h4;
  parameter OS_EIOS  = 4'h5;
  parameter OS_EIEOS = 4'h6;
  parameter OS_SDS   = 4'h7;

  // ---------------------------------------------------------------------------
  // Completion Status Codes
  // ---------------------------------------------------------------------------
  parameter CPL_SC  = 3'h0;   // Successful Completion
  parameter CPL_UR  = 3'h1;   // Unsupported Request
  parameter CPL_CA  = 3'h4;   // Completer Abort

endpackage : pcie_pkg
