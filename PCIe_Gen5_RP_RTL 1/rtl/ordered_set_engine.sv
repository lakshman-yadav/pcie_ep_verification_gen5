// =============================================================================
// File        : ordered_set_engine.sv
// Description : PCIe ordered-set generation and detection.
//               Produces TS1, TS2, SKP, FTS, EIOS/EIEOS on the TX path and
//               detects them on the RX path.
// =============================================================================
import pcie_pkg::*;

module ordered_set_engine #(
  parameter LANES = 16
)(
  input  logic                clk,
  input  logic                rst_n,

  // Control
  input  logic [3:0]          tx_os_type,      // ordered-set type to send
  input  logic                tx_os_valid,     // send request
  output logic                tx_os_ready,     // engine ready
  input  logic [2:0]          link_speed,

  // PIPE TX
  output logic [LANES*32-1:0] pipe_txdata,
  output logic [LANES*4-1:0]  pipe_txdatak,

  // PIPE RX
  input  logic [LANES*32-1:0] pipe_rxdata,
  input  logic [LANES*4-1:0]  pipe_rxdatak,
  input  logic [LANES-1:0]    pipe_rxvalid,

  // Detected ordered-set outputs
  output logic [3:0]          rx_os_type,
  output logic                rx_os_valid
);

  logic [3:0] send_cnt;
  logic       busy;

  // TS1 and TS2 pattern constants (simplified, per-lane 32-bit symbol)
  localparam [31:0] TS1_PAT  = 32'hF0F0F0F0;
  localparam [31:0] TS2_PAT  = 32'hF2F2F2F2;
  localparam [31:0] SKP_PAT  = 32'hBCBCBCBC;
  localparam [31:0] FTS_PAT  = 32'h3CFFE0F0;
  localparam [31:0] EIOS_PAT = 32'hFCFCFCFC;
  localparam [31:0] EIEOS_PAT= 32'h00FF00FF;
  localparam [31:0] SDS_PAT  = 32'hF5F5F5F5;

  logic [31:0] cur_pattern;

  always_comb begin
    case (tx_os_type)
      OS_TS1:   cur_pattern = TS1_PAT;
      OS_TS2:   cur_pattern = TS2_PAT;
      OS_SKP:   cur_pattern = SKP_PAT;
      OS_FTS:   cur_pattern = FTS_PAT;
      OS_EIOS:  cur_pattern = EIOS_PAT;
      OS_EIEOS: cur_pattern = EIEOS_PAT;
      OS_SDS:   cur_pattern = SDS_PAT;
      default:  cur_pattern = 32'h0;
    endcase
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      busy     <= 1'b0;
      send_cnt <= 4'd0;
    end else if (!busy && tx_os_valid) begin
      busy     <= 1'b1;
      send_cnt <= 4'd15;  // 16-cycle burst
    end else if (busy) begin
      if (send_cnt == 0) busy <= 1'b0;
      else               send_cnt <= send_cnt - 1;
    end
  end

  assign tx_os_ready = ~busy;

  genvar gi;
  generate
    for (gi = 0; gi < LANES; gi++) begin : gen_tx
      assign pipe_txdata [gi*32 +: 32] = busy ? cur_pattern : 32'h0;
      assign pipe_txdatak[gi*4  +: 4]  = busy ? 4'hF        : 4'h0;
    end
  endgenerate

  // RX ordered-set detection (lane 0 only for simplicity)
  always_comb begin
    rx_os_valid = 1'b0;
    rx_os_type  = 4'h0;
    if (pipe_rxvalid[0] && pipe_rxdatak[3:0] == 4'hF) begin
      case (pipe_rxdata[31:0])
        TS1_PAT:   begin rx_os_valid = 1'b1; rx_os_type = OS_TS1;   end
        TS2_PAT:   begin rx_os_valid = 1'b1; rx_os_type = OS_TS2;   end
        SKP_PAT:   begin rx_os_valid = 1'b1; rx_os_type = OS_SKP;   end
        FTS_PAT:   begin rx_os_valid = 1'b1; rx_os_type = OS_FTS;   end
        EIOS_PAT:  begin rx_os_valid = 1'b1; rx_os_type = OS_EIOS;  end
        EIEOS_PAT: begin rx_os_valid = 1'b1; rx_os_type = OS_EIEOS; end
        SDS_PAT:   begin rx_os_valid = 1'b1; rx_os_type = OS_SDS;   end
        default:   begin rx_os_valid = 1'b0; rx_os_type = 4'h0;     end
      endcase
    end
  end

endmodule : ordered_set_engine
