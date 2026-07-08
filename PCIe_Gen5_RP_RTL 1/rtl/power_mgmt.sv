// =============================================================================
// File        : power_mgmt.sv
// Description : PCIe Active-State Power Management (ASPM) — L0s, L1, L2.
// =============================================================================
import pcie_pkg::*;

module power_mgmt (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        link_up,
  input  logic        dl_active,

  // ASPM enable (from config space)
  input  logic [1:0]  aspm_ctrl,  // [0]=L0s en, [1]=L1 en
  input  logic [1:0]  power_state_cfg, // D0/D1/D2/D3

  // Idle detection
  input  logic        tx_idle,    // No TX activity
  input  logic        rx_idle,    // No RX activity

  // Power state request to LTSSM
  output logic        req_l0s,
  output logic        req_l1,
  output logic        req_l2,
  output logic        wake_req,

  // Current power state
  output pwr_state_t  pwr_state,
  output logic        clk_req_n   // Clock request (active-low)
);

  pwr_state_t state;
  logic [15:0] idle_timer;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state      <= PWR_D0;
      idle_timer <= '0;
    end else begin
      case (state)
        PWR_D0 : begin
          if (tx_idle && rx_idle && aspm_ctrl[0]) begin
            idle_timer <= idle_timer + 1;
            if (idle_timer > 16'd1000) begin
              idle_timer <= '0;
              state <= PWR_D1;
            end
          end else begin
            idle_timer <= '0;
          end
          if (power_state_cfg == 2'h3) state <= PWR_D3;
        end
        PWR_D1 : begin
          if (!tx_idle || !rx_idle) state <= PWR_D0;
          else if (aspm_ctrl[1] && idle_timer > 16'd2000) state <= PWR_D2;
          else idle_timer <= idle_timer + 1;
        end
        PWR_D2 : begin
          if (power_state_cfg == 2'h0) state <= PWR_D0;
        end
        PWR_D3 : begin
          if (power_state_cfg == 2'h0) begin
            state <= PWR_D0;
          end
        end
        default: state <= PWR_D0;
      endcase
    end
  end

  assign pwr_state = state;
  assign req_l0s   = (state == PWR_D1) && aspm_ctrl[0];
  assign req_l1    = (state == PWR_D2) && aspm_ctrl[1];
  assign req_l2    = (state == PWR_D3);
  assign wake_req  = (state == PWR_D3) && !rx_idle;
  assign clk_req_n = ~(state == PWR_D0 || state == PWR_D1);

endmodule : power_mgmt
