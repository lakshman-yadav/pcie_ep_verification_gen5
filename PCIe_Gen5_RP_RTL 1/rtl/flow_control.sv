// =============================================================================
// File        : flow_control.sv
// Description : PCIe Flow-Control credit tracking and update generation.
//               Manages Posted (P), Non-Posted (NP) and Completion (CPL)
//               credits for both header and data.
// =============================================================================
import pcie_pkg::*;

module flow_control (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        dl_active,      // DL layer is active

  // Credit consumption (from TL TX)
  input  logic        ph_consume,     // consume 1 PH credit
  input  logic [11:0] pd_consume,     // consume N PD credits
  input  logic        nph_consume,    // consume 1 NPH credit
  input  logic [11:0] npd_consume,    // consume N NPD credits
  input  logic        cplh_consume,   // consume 1 CPLH credit
  input  logic [11:0] cpld_consume,   // consume N CPLD credits

  // Credit return (from RX — peer grants us credits)
  input  logic [7:0]  ph_grant,
  input  logic [11:0] pd_grant,
  input  logic [7:0]  nph_grant,
  input  logic [11:0] npd_grant,
  input  logic [7:0]  cplh_grant,
  input  logic [11:0] cpld_grant,

  // Current credit availability
  output logic [7:0]  ph_credits,
  output logic [11:0] pd_credits,
  output logic [7:0]  nph_credits,
  output logic [11:0] npd_credits,
  output logic [7:0]  cplh_credits,
  output logic [11:0] cpld_credits,

  // FC init done
  output logic        fc_init_done,

  // FC update DLLP generation
  output dllp_type_t  fc_dllp_type,
  output logic [7:0]  fc_hdr_scale,
  output logic [11:0] fc_data_scale,
  output logic        fc_dllp_valid
);

  logic [7:0]  ph_avail, nph_avail, cplh_avail;
  logic [11:0] pd_avail, npd_avail, cpld_avail;
  logic [7:0]  init_cnt;

  // -------------------------------------------------------------------------
  // FC initialisation: advertise infinite credits after DL_ACTIVE
  // -------------------------------------------------------------------------
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ph_avail   <= 8'hFF;   // Infinite (0xFF)
      pd_avail   <= 12'hFFF; // Infinite
      nph_avail  <= 8'hFF;
      npd_avail  <= 12'hFFF;
      cplh_avail <= 8'hFF;
      cpld_avail <= 12'hFFF;
      init_cnt   <= 8'd0;
      fc_init_done <= 1'b0;
    end else if (dl_active) begin
      if (init_cnt < 8'd64) begin
        init_cnt <= init_cnt + 1;
      end else begin
        fc_init_done <= 1'b1;
        // Consume credits
        if (ph_consume   && ph_avail   > 0) ph_avail   <= ph_avail   - 1 + ph_grant;
        else                                 ph_avail   <= ph_avail   + ph_grant;

        if (pd_consume   && pd_avail   >= pd_consume)   pd_avail <= pd_avail - pd_consume + pd_grant;
        else                                              pd_avail <= pd_avail + pd_grant;

        if (nph_consume  && nph_avail  > 0) nph_avail  <= nph_avail  - 1 + nph_grant;
        else                                 nph_avail  <= nph_avail  + nph_grant;

        if (cplh_consume && cplh_avail > 0) cplh_avail <= cplh_avail - 1 + cplh_grant;
        else                                 cplh_avail <= cplh_avail + cplh_grant;
      end
    end
  end

  assign ph_credits   = ph_avail;
  assign pd_credits   = pd_avail;
  assign nph_credits  = nph_avail;
  assign npd_credits  = npd_avail;
  assign cplh_credits = cplh_avail;
  assign cpld_credits = cpld_avail;

  // -------------------------------------------------------------------------
  // FC Update DLLP generation (periodic)
  // -------------------------------------------------------------------------
  logic [9:0] fc_timer;
  logic [1:0] fc_type_sel;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      fc_timer    <= '0;
      fc_type_sel <= 2'd0;
      fc_dllp_valid <= 1'b0;
    end else if (fc_init_done) begin
      if (fc_timer == 10'd200) begin
        fc_timer      <= '0;
        fc_dllp_valid <= 1'b1;
        fc_type_sel   <= fc_type_sel + 1;
      end else begin
        fc_timer      <= fc_timer + 1;
        fc_dllp_valid <= 1'b0;
      end
    end
  end

  always_comb begin
    case (fc_type_sel)
      2'd0: begin fc_dllp_type = DLLP_FCA_P;   fc_hdr_scale = ph_avail;   fc_data_scale = pd_avail;   end
      2'd1: begin fc_dllp_type = DLLP_FCA_NP;  fc_hdr_scale = nph_avail;  fc_data_scale = npd_avail;  end
      2'd2: begin fc_dllp_type = DLLP_FCA_CPL; fc_hdr_scale = cplh_avail; fc_data_scale = cpld_avail; end
      default: begin fc_dllp_type = DLLP_FCA_P; fc_hdr_scale = 8'hFF; fc_data_scale = 12'hFFF; end
    endcase
  end

endmodule : flow_control
