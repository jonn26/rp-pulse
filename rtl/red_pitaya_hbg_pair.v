/**
 * @brief HBG complementary pair with structural non-overlap guarantee (REQ-H3).
 *
 * Non-overlap by construction: ho_int and lo_int are registered decodes of ONE
 * state register (one-hot FSM with disjoint HO/LO states). No combination of
 * register values - including out-of-range, mid-update or adversarial settings
 * of deadtime, min-pulse or source - can assert both, because both outputs
 * derive from the same state vector. The outputs are switch on-states (1 = on).
 * Pin polarity is not applied here: the receiver polarity of each gate wire is
 * fixed by the build-time gate profile and applied in the E1 pin stage
 * (red_pitaya_e1_pins), which also enforces non-overlap at the pins on its
 * own (REQ-H3/H6 at the pins do not depend on this module).
 *
 * Deadtime (REQ-H2): independent rising/falling 8-bit counters in 8 ns steps.
 * The generated gap is (code + 1) clock cycles between the de-assertion of one
 * output register and the assertion of the other; Python converts requested
 * nanoseconds accordingly (code = ns/8 - 1, i.e. range 8..2048 ns;
 * code 11 = default 96 ns).
 *
 * Minimum pulse suppression (REQ-H4): the FSM runs on src delayed by
 * min_pulse_i cycles (src_d) while the undelayed src_i acts as lookahead
 * (src_f). HO (LO) is entered only if the lookahead confirms the source will
 * hold its level for at least min_pulse_i more cycles - output pulses shorter
 * than the minimum are suppressed entirely, never emitted as runts.
 *
 * Kill (REQ-H5/P10): kill_i clears both output registers on the next clock
 * edge (1 cycle) and forces the FSM to S_OFF; recovery re-enters through a full
 * deadtime.
 *
 * Soft start (REQ-H7): while enabled, the HO on-time is capped by a limit that
 * grows by softstart_rate_i cycles at every source rising edge, ramping the
 * effective duty from zero to the setpoint. The cap saturates at 2^17-1 cycles
 * (~1.05 ms, i.e. unlimited for all specified operating frequencies).
 */

module red_pitaya_hbg_pair (
   // system signals
   input                 clk_i            ,  // clock
   input                 rstn_i           ,  // reset - active low
   // source
   input                 src_i            ,  // selected PPG channel waveform
   // control
   input                 enable_i         ,  // pair enable
   input                 kill_i           ,  // latched fault / watchdog kill
   input      [  8-1: 0] dt_rise_i        ,  // deadtime before HO asserts (8 ns steps)
   input      [  8-1: 0] dt_fall_i        ,  // deadtime before LO asserts (8 ns steps)
   input      [  8-1: 0] min_pulse_i      ,  // minimum output pulse (clock cycles)
   input                 softstart_en_i   ,  // soft-start enable
   input      [ 16-1: 0] softstart_rate_i ,  // on-cap growth per source period (cycles)
   // outputs: switch on-states (1 = on), registered
   output                ho_o             ,
   output                lo_o
);

//---------------------------------------------------------------------------------
//  min-pulse delay line: FSM sees src_d, lookahead src_f runs min_pulse_i ahead

reg  [256-1:0] dly;
always @(posedge clk_i)
   dly <= {dly[254:0], src_i};

wire src_d = (min_pulse_i == 8'd0) ? src_i : dly[min_pulse_i-1];
wire src_f = src_i;

//---------------------------------------------------------------------------------
//  soft-start on-time cap

reg  [17-1:0] on_cap ;
reg  [17-1:0] on_cnt ;
reg  [18-1:0] cap_sum;  // pipelined saturating sum (updates are >= 1 period apart)
reg           src_d_q;

wire src_d_rise = src_d & ~src_d_q;
wire cap_hit    = softstart_en_i & (on_cnt >= on_cap);

always @(posedge clk_i)
if ((rstn_i == 1'b0) || (enable_i == 1'b0)) begin
   on_cap  <= 17'd0;
   cap_sum <= 18'd0;
   src_d_q <=  1'b0;
end else begin
   src_d_q <= src_d;
   cap_sum <= {1'b0, on_cap} + {2'b00, softstart_rate_i};
   if (src_d_rise)
      on_cap <= cap_sum[17] ? {17{1'b1}} : cap_sum[16:0];
end

//---------------------------------------------------------------------------------
//  one-hot pair FSM

localparam S_OFF  = 6'b000001;  // both off (entry / kill / disabled)
localparam S_DTR  = 6'b000010;  // rising deadtime: both off, waiting to assert HO
localparam S_HO   = 6'b000100;  // high side on
localparam S_WAIT = 6'b001000;  // soft-start early exit: both off until src_d falls
localparam S_DTF  = 6'b010000;  // falling deadtime: both off, waiting to assert LO
localparam S_LO   = 6'b100000;  // low side on

// EXTRACT_ENABLE = "no": the cases where these registers hold their value
// stay in the next-state logic instead of becoming a clock enable. Vivado
// otherwise built the enable from the late source (src_d), which made the
// counter's CE pins the worst HBG paths of build patch_fix_e (-0.083 ns);
// with the hold folded into D, src_d is the last select. A synthesis mapping
// choice only: the RTL, and therefore the behaviour, is unchanged
// (sim/test_runner.py::test_hbg_pair_equivalent proves it against 6668b3b).
(* EXTRACT_ENABLE = "no" *) reg  [ 6-1:0] state ;
(* EXTRACT_ENABLE = "no" *) reg  [ 8-1:0] dt_cnt;

wire dt_done = (dt_cnt == 8'd0);

// deadtime counter, written with the source as the last select: src_d comes
// late (PPG channel register -> source mux -> min-pulse mux), so the value for
// either source level is formed from the state alone and src_d only picks one.
// Same behaviour as loading dt_rise_i/dt_fall_i on each transition into
// S_DTR/S_DTF and counting down there (proven equivalent to the previous
// form, see PATCH_REVIEW_RESPONSE.md "Routed build results").
wire [ 8-1:0] dt_dec   = dt_done ? dt_cnt : (dt_cnt - 8'd1);
wire [ 8-1:0] dt_if_hi = ((state == S_OFF) || (state == S_DTF) || (state == S_LO)) ? dt_rise_i :
                         (state == S_DTR) ? dt_dec : dt_cnt;
wire [ 8-1:0] dt_if_lo = ((state == S_OFF) || (state == S_DTR) || (state == S_HO) || (state == S_WAIT)) ? dt_fall_i :
                         (state == S_DTF) ? dt_dec : dt_cnt;

always @(posedge clk_i)
if (rstn_i == 1'b0)
   dt_cnt <= 8'd0;
else if (~(kill_i || ~enable_i))
   dt_cnt <= src_d ? dt_if_hi : dt_if_lo;

always @(posedge clk_i)
if (rstn_i == 1'b0) begin
   state  <= S_OFF;
   on_cnt <= 17'd0;
end else if (kill_i || ~enable_i) begin
   // only the state register is in the kill cone (the outputs decode from it
   // and are additionally masked); the counters are reloaded on every state
   // entry, so keeping them out of this reset shortens the kill fanout
   state <= S_OFF;
end else begin
   case (state)
      S_OFF:
         if (src_d)
            state  <= S_DTR;
         else
            state  <= S_DTF;
      S_DTR:
         if (~src_d) begin
            state  <= S_DTF;
         end else if (dt_done) begin
            // lookahead veto: enter HO only if the pulse lasts >= min_pulse
            if (src_f) begin
               state  <= S_HO;
               on_cnt <= 17'd0;
            end
            // else: suppressed - hold both off until src_d falls
         end
      S_HO: begin
         on_cnt <= on_cnt + 17'd1;
         if (~src_d) begin
            state  <= S_DTF;
         end else if (cap_hit)
            state <= S_WAIT;
      end
      S_WAIT:
         if (~src_d) begin
            state  <= S_DTF;
         end
      S_DTF:
         if (src_d) begin
            state  <= S_DTR;
         end else if (dt_done) begin
            if (~src_f)
               state <= S_LO;
            // else: suppressed - hold both off until src_d rises
         end
      S_LO:
         if (src_d) begin
            state  <= S_DTR;
         end
      default: state <= S_OFF;
   endcase
end

//---------------------------------------------------------------------------------
//  output registers: exclusive by construction (decodes of one state register);
//  kill clears both within one clock cycle

// INIT 0 (the FPGA default, written out so the formal proof starts from it)
reg ho_int = 1'b0;
reg lo_int = 1'b0;

always @(posedge clk_i)
if (rstn_i == 1'b0) begin
   ho_int <= 1'b0;
   lo_int <= 1'b0;
end else begin
   ho_int <= (state == S_HO) & ~kill_i & enable_i;
   lo_int <= (state == S_LO) & ~kill_i & enable_i;
end

assign ho_o = ho_int;
assign lo_o = lo_int;

endmodule
