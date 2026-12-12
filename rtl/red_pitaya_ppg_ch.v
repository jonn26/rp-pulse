/**
 * @brief PPG output channel: phase offset, post-divider, duty comparator.
 *
 * The channel adds its static phase offset to the shared (already ramped) NCO
 * phase at the fundamental scale, then applies the integer post-divider by
 * selecting the divided-phase comparison window. Because the offset is added
 * BEFORE the divider, outputs at f0 and 2f0 derived from one NCO keep a fixed,
 * documented phase relation, and a given offset always corresponds to a fixed
 * time shift (REQ-P3). Only the 12 bits compared against the duty code are
 * extracted after the divider, keeping the divider a narrow multiplexer.
 *
 * The burst gate from the source NCO's gate engine is resampled only while the
 * duty comparator is low (between output pulses), so gated bursts contain only
 * whole output pulses - no truncated or runt pulses - even on channels with
 * nonzero phase offset or divider (REQ-P6). For inverted channels the same
 * rule preserves every low-going pulse. A channel at 100 % duty (code 0xFFF)
 * has no comparator-low window, so the gate is passed through directly there.
 *
 * kill_i (watchdog) and enable gating force the registered output low
 * immediately, satisfying the safe-state requirement (REQ-P10).
 */

module red_pitaya_ppg_ch (
   // system signals
   input                 clk_i          ,  // clock
   input                 rstn_i         ,  // reset - active low
   // NCO signals (selected upstream)
   input      [ 35-1: 0] phase_i        ,  // ramped extended phase from source NCO
   input                 gate_i         ,  // burst gate from source NCO's gate engine
   // configuration (active registers, committed atomically)
   input      [ 16-1: 0] phase_offset_i ,  // 1 LSB = 360 deg / 2^16 at fundamental
   input      [ 12-1: 0] duty_i         ,  // high fraction, 1 LSB = 1/4096 of divided period
   input      [  2-1: 0] div_log2_i     ,  // output frequency = f_nco / 2^div_log2
   input                 invert_i       ,  // output polarity
   input                 enable_i       ,  // channel enable (includes master enable)
   input                 kill_i         ,  // watchdog kill - force output low
   // output
   output reg            out_o          ,
   output                out_hbg_o         // copy of out_o for the HBG source mux
);

// offset at fundamental scale; bits below 16 are unaffected by the offset add.
// Registered: the shared NCO phase fans out to six channels across a nearly
// full device, so the adder stage absorbs the distribution routing (constant
// one-cycle latency, identical for all channels).
reg [35-1:0] phase_c;
always @(posedge clk_i)
   phase_c <= phase_i + {3'b000, phase_offset_i, 16'h0000};

// post-divider: only the duty comparison window of the divided phase is needed
reg  [12-1:0] window;
always @(*) begin
   case (div_log2_i)
      2'd0: window = phase_c[31:20];
      2'd1: window = phase_c[32:21];
      2'd2: window = phase_c[33:22];
      2'd3: window = phase_c[34:23];
   endcase
end

// duty code 0xFFF is treated as exactly 100 % (constant high before polarity)
wire duty_full = (duty_i == 12'hFFF);
wire cmp       = duty_full ? 1'b1 : (window < duty_i);

// gate resampled between pulses only: whole-pulse gating (REQ-P6)
reg gate_q;

always @(posedge clk_i)
if (rstn_i == 1'b0)
   gate_q <= 1'b0;
else if (~cmp | duty_full)
   gate_q <= gate_i;

// the output register, and a second register with the same next state and
// reset for the HBG's source mux: out_o feeds the pin mux next to the E1
// pins, the copy can sit next to the HBG (routed build patch_fix_e: 2.67 ns of
// route from out_o to the source mux on the worst HBG path). Same value on
// every clock (proven in sim/formal/ppg_ch_copy.sby); DONT_TOUCH keeps
// synthesis from merging the two.
wire out_d = ((cmp ^ invert_i) & enable_i & gate_q) & ~kill_i;

initial out_o = 1'b0;
always @(posedge clk_i)
if (rstn_i == 1'b0)
   out_o <= 1'b0;
else
   out_o <= out_d;

(* DONT_TOUCH = "true" *) reg out_hbg_q = 1'b0;
always @(posedge clk_i)
if (rstn_i == 1'b0)
   out_hbg_q <= 1'b0;
else
   out_hbg_q <= out_d;

assign out_hbg_o = out_hbg_q;

endmodule
