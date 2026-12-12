/**
 * @brief Formal harness for red_pitaya_hbg_pair (REQ-H3, REQ-H5 kill, disable).
 *
 * Every input of the pair is a free input of this harness, so
 * the solver may change source, enable, kill, deadtimes, min-pulse and
 * soft-start on any clock edge: the mid-operation, out-of-range and
 * adversarial settings of REQ-H3, all at once, not sampled. No assume: the
 * outputs start from their INIT value (0), every other register of the pair
 * from any value, and reset may come or go on any edge.
 *
 * The outputs are switch on-states (polarity is the E1 pin stage's, see
 * e1_pins.sby). This proof is about the pair; the guarantee at the pins does
 * not depend on it.
 *
 * Yosys reads neither concurrent SVA nor `bind`, so the properties are
 * immediate assertions on the ports.
 */

module hbg_pair_fv (
   input             clk_i            ,
   input             rstn_i           ,
   input             src_i            ,
   input             enable_i         ,
   input             kill_i           ,
   input  [ 8-1: 0]  dt_rise_i        ,
   input  [ 8-1: 0]  dt_fall_i        ,
   input  [ 8-1: 0]  min_pulse_i      ,
   input             softstart_en_i   ,
   input  [16-1: 0]  softstart_rate_i
);

wire ho_o, lo_o;

red_pitaya_hbg_pair dut (
   .clk_i            (clk_i           ),
   .rstn_i           (rstn_i          ),
   .src_i            (src_i           ),
   .enable_i         (enable_i        ),
   .kill_i           (kill_i          ),
   .dt_rise_i        (dt_rise_i       ),
   .dt_fall_i        (dt_fall_i       ),
   .min_pulse_i      (min_pulse_i     ),
   .softstart_en_i   (softstart_en_i  ),
   .softstart_rate_i (softstart_rate_i),
   .ho_o             (ho_o            ),
   .lo_o             (lo_o            )
);

reg past_valid = 1'b0;
always @(posedge clk_i) past_valid <= 1'b1;

wire ho_on = ho_o;
wire lo_on = lo_o;

// REQ-H3 at the pair: never both on, in every cycle from INIT
always @(*) assert (!(ho_on && lo_on));

// REQ-H5 / P10 kill path: kill clears both outputs on the next edge
always @(posedge clk_i)
   if (past_valid && $past(rstn_i) && $past(kill_i)) assert (!ho_on && !lo_on);

// outputs never on the cycle after the pair is disabled
always @(posedge clk_i)
   if (past_valid && $past(rstn_i) && !$past(enable_i)) assert (!ho_on && !lo_on);

// reachability: both sides do switch (guards against a vacuous proof)
always @(*) if (past_valid) begin
   cover (ho_on);
   cover (lo_on);
end

endmodule
