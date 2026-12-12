/**
 * @brief PPG numerically controlled oscillator (shared phase accumulator).
 *
 * One 32-bit phase accumulator extended by 3 integer cycle-count bits, so that
 * post-dividers up to 8 can be derived downstream while keeping a fixed phase
 * relation to the fundamental (REQ-P3). A second 48-bit accumulator integrates
 * the signed phase-ramp word (REQ-P5); its top 32 bits are folded into the
 * extended phase here (one shared pipeline stage) so that every channel of
 * this NCO rotates together without per-channel ramp adders. The 48-bit width
 * gives a minimum rotation rate of 360 * f_clk / 2^48 = 1.6e-4 deg/s, covering
 * the required <= 0.001 deg/s ... >= 360 deg/ms range.
 *
 * While en_i is low all accumulators are held at zero - the same semantics as
 * the sync/on gating of red_pitaya_iq_fgen_block, which allows a simultaneous
 * zero-phase restart of this NCO and an IQ demodulator from one register write
 * (REQ-P7).
 *
 * wrap_o pulses for one clock cycle at each wrap of the raw (un-ramped)
 * fundamental phase and is used by the burst gate engine to align gating to
 * whole fundamental cycles. raw_phase_o feeds the snapshot registers.
 */

module red_pitaya_ppg_nco (
   // system signals
   input                 clk_i        ,  // clock
   input                 rstn_i       ,  // reset - active low
   // control
   input                 en_i         ,  // accumulators held at zero while low
   input      [ 32-1: 0] ftw_i        ,  // frequency tuning word: f = ftw * f_clk / 2^32
   input      [ 48-1: 0] ramp_i       ,  // signed phase ramp word, integrated every cycle
   // outputs
   output     [ 35-1: 0] phase_o      ,  // ramped extended phase: [31:0] fundamental, [34:32] cycle count
   output     [ 32-1: 0] raw_phase_o  ,  // un-ramped fundamental phase (snapshot)
   output reg            wrap_o          // one-cycle strobe at each fundamental phase wrap
);

// accumulators mapped into DSP48 slices to save fabric LUTs: the xc7z010 is
// near LUT capacity with the stock pyrpl design, while >40 % of its DSP
// slices are free. The final ramp add (phase_r) stays in fabric so the
// channels' comparator inputs do not pay the DSP-column routing detour.
(* use_dsp = "yes" *) reg  [35-1:0] phase   ;  // raw extended phase accumulator
(* use_dsp = "yes" *) reg  [48-1:0] ramp_acc;  // ramp phase accumulator
(* use_dsp = "no"  *) reg  [35-1:0] phase_r ;  // ramped phase pipeline stage

wire [33-1:0] sum_low = {1'b0, phase[31:0]} + {1'b0, ftw_i};

assign raw_phase_o = phase[31:0];
assign phase_o     = phase_r;

always @(posedge clk_i)
if ((rstn_i == 1'b0) || (en_i == 1'b0)) begin
   phase    <= 35'd0;
   ramp_acc <= 48'd0;
   phase_r  <= 35'd0;
   wrap_o   <=  1'b0;
end else begin
   phase[31:0]  <= sum_low[31:0];
   phase[34:32] <= phase[34:32] + {2'b00, sum_low[32]};
   ramp_acc     <= ramp_acc + ramp_i;
   phase_r      <= phase + {3'b000, ramp_acc[47:16]};
   wrap_o       <= sum_low[32];
end

endmodule
