/**
 * @brief Half-Bridge Deadtime Generator: fault path + two complementary pairs.
 *
 * Derives two HO/LO pairs from selectable PPG channels (REQ-H1). The fault
 * input (REQ-H5) is the E1 pin of the build profile (FAULT_PIN, at the
 * profile's active level FAULT_POL), 2FF-synchronized and glitch-filtered with
 * a programmable persistence filter (default 2 cycles). Pin and polarity are
 * facts of the interlock wiring, so they are parameters (PATCH_REVIEW2
 * finding 2: a runtime selector could point the HBG at a driven gate pad and
 * a rearm then ran both pairs with the real interlock asserted). The runtime
 * fault_cfg fields must agree with the profile (same pin, same polarity, every
 * wired pair in the mask); while they do not, both pairs are held killed.
 *
 * Kill latches, one per pair (pair_latch):
 *   - set by a qualified fault for every pair in fault_mask_i and every wired
 *     pair; while the fault latch is set, setting a mask bit kills that pair
 *     too, and clearing one releases nothing;
 *   - set for both pairs by any write to fault_cfg (fault_cfg_wr_i) and on
 *     every clock the configuration is invalid;
 *   - set for both pairs at configuration (INIT) and in reset, so no pair
 *     drives before a rearm after the input was seen quiet;
 *   - cleared only by the rearm strobe, and only when the configuration is
 *     valid, nothing is qualified, the synchronized input is inactive now,
 *     and it has been inactive for filter + 1 consecutive samples since the
 *     last fault_cfg write (quiet).
 *     This decision uses delayed samples. A new fault present at the input
 *     can still coincide with an accepted rearm. See sim/rearm.sv for an
 *     unintended pulse with no complementary overlap.
 * The watchdog kill acts on both pairs unconditionally (REQ-P10).
 *
 * Outputs are switch on-states (1 = on). Receiver polarity and the pins are
 * the E1 pin stage's business (red_pitaya_e1_pins), which receives killed_o
 * as well and turns the pins off on its own.
 *
 * Latency (REQ-H5 as amended 2026-12-05, REQ-F4): qualified (post-filter)
 * fault -> kill latch 1 edge -> output register 2 -> E1 pins off 3 (24 ns).
 * Pad -> pins off: 2 (synchronizer) + filter + 1 (qualifier) + 3 = filter + 6.
 */

module red_pitaya_hbg #(
   // build profile: the fault input pin (0-7 = DIO_P, 8-15 = DIO_N), its
   // active level (1 = active low) and the pairs wired to gate drivers
   parameter [ 4-1:0] FAULT_PIN  = 4'd1,
   parameter          FAULT_POL  = 1'b0,
   parameter [ 2-1:0] PAIR_WIRED = 2'b11
)(
   // system signals
   input                 clk_i           ,  // clock
   input                 rstn_i          ,  // reset - active low
   // sources
   input      [  6-1: 0] ch_i            ,  // PPG channel waveforms
   input      [ 16-1: 0] exp_in_i        ,  // {exp_n_in, exp_p_in}; FAULT_PIN is read
   input                 wd_kill_i       ,  // watchdog kill
   // fault configuration (fault_cfg register)
   input                 fault_pol_i     ,  // must equal FAULT_POL
   input      [  2-1: 0] fault_mask_i    ,  // pairs killed by a fault; must include PAIR_WIRED
   input      [  8-1: 0] fault_filter_i  ,  // glitch filter length (cycles)
   input      [  4-1: 0] fault_pin_i     ,  // must equal FAULT_PIN
   input                 fault_cfg_wr_i  ,  // strobe: fault_cfg written
   input                 rearm_i         ,  // strobe: clear fault latch
   // pair configuration
   input      [  2-1: 0] pair_en_i       ,
   input      [  2-1: 0] softstart_en_i  ,
   input      [  3-1: 0] src0_i          ,  // pair 0 source channel
   input      [  3-1: 0] src1_i          ,  // pair 1 source channel
   input      [  8-1: 0] dt_rise0_i      ,  // deadtime registers update on write
   input      [  8-1: 0] dt_fall0_i      ,
   input      [  8-1: 0] dt_rise1_i      ,
   input      [  8-1: 0] dt_fall1_i      ,
   input      [  8-1: 0] min_pulse0_i    ,
   input      [  8-1: 0] min_pulse1_i    ,
   input      [ 16-1: 0] ss_rate0_i      ,
   input      [ 16-1: 0] ss_rate1_i      ,
   // status
   output reg            fault_latched_o ,
   output     [  2-1: 0] killed_o        ,
   output                cfg_invalid_o   ,  // fault_cfg disagrees with the profile
   output                quiet_o         ,  // input seen inactive through the filter
   // outputs: switch on-states (1 = on), registered
   output                ho0_o           ,
   output                lo0_o           ,
   output                ho1_o           ,
   output                lo1_o
);

//---------------------------------------------------------------------------------
//  fault input: profile pin, 2FF synchronizer, profile polarity, persistence
//  filter, quiet detector, latches

reg  [ 2-1:0] fault_ff  ;
reg  [ 8-1:0] fault_cnt ;   // consecutive active samples
reg           fault_qual;
reg  [ 8-1:0] quiet_cnt ;   // consecutive inactive samples since the last fault_cfg write
reg           quiet     ;   // inactive for filter + 1 samples since then
reg  [ 2-1:0] pair_latch = 2'b11;  // per-pair kill latch; killed from configuration

wire fault_raw = exp_in_i[FAULT_PIN];
wire fault_act = fault_ff[1] ^ FAULT_POL;

// the runtime configuration must describe the wiring the bitstream was built for
wire       cfg_valid = (fault_pin_i == FAULT_PIN) & (fault_pol_i == FAULT_POL) &
                       ((fault_mask_i & PAIR_WIRED) == PAIR_WIRED);
wire       hold_all  = ~cfg_valid | fault_cfg_wr_i;     // invalid or changing
wire [2-1:0] fault_kills = fault_mask_i | PAIR_WIRED;   // a wired pair is never exempt
wire       rearm_ok  = rearm_i & cfg_valid & ~fault_cfg_wr_i & ~fault_qual &
                       ~fault_act & quiet;

always @(posedge clk_i)
if (rstn_i == 1'b0) begin
   fault_ff        <= 2'b00;
   fault_cnt       <= 8'd0;
   fault_qual      <= 1'b0;
   quiet_cnt       <= 8'd0;
   quiet           <= 1'b0;
   fault_latched_o <= 1'b0;
   pair_latch      <= 2'b11;
end else begin
   fault_ff <= {fault_ff[0], fault_raw};

   if (~fault_act) begin
      fault_cnt  <= 8'd0;
      fault_qual <= 1'b0;
   end else if (fault_cnt >= fault_filter_i)
      fault_qual <= 1'b1;
   else
      fault_cnt <= fault_cnt + 8'd1;

   // the mirror image of the qualifier, restarted by any fault_cfg write: the
   // input must be seen inactive through the (new) filter before a rearm
   if (fault_act | fault_cfg_wr_i) begin
      quiet_cnt <= 8'd0;
      quiet     <= 1'b0;
   end else if (quiet_cnt >= fault_filter_i)
      quiet     <= 1'b1;
   else
      quiet_cnt <= quiet_cnt + 8'd1;

   // a mask bit can add a pair to a latched fault, never release one; an
   // invalid or changing configuration holds both pairs; only a rearm with
   // the input quiet releases
   if (fault_qual | hold_all) begin
      if (fault_qual)
         fault_latched_o <= 1'b1;
      pair_latch <= pair_latch | (fault_qual ? fault_kills : 2'b00) |
                                 (hold_all   ? 2'b11       : 2'b00);
   end else if (rearm_ok) begin
      fault_latched_o <= 1'b0;
      pair_latch      <= 2'b00;
   end else if (fault_latched_o)
      pair_latch      <= pair_latch | fault_kills;
end

assign cfg_invalid_o = ~cfg_valid;
assign quiet_o       = quiet;

//---------------------------------------------------------------------------------
//  per-pair kill and source selection

wire [2-1:0] kill_pair = {2{wd_kill_i}} | pair_latch;

assign killed_o = kill_pair;

reg src0, src1;
always @(*) begin
   src0 = (src0_i < 3'd6) ? ch_i[src0_i] : 1'b0;
   src1 = (src1_i < 3'd6) ? ch_i[src1_i] : 1'b0;
end

//---------------------------------------------------------------------------------
//  pairs

red_pitaya_hbg_pair i_pair0 (
   .clk_i            (clk_i           ),
   .rstn_i           (rstn_i          ),
   .src_i            (src0            ),
   .enable_i         (pair_en_i[0]    ),
   .kill_i           (kill_pair[0]    ),
   .dt_rise_i        (dt_rise0_i      ),
   .dt_fall_i        (dt_fall0_i      ),
   .min_pulse_i      (min_pulse0_i    ),
   .softstart_en_i   (softstart_en_i[0]),
   .softstart_rate_i (ss_rate0_i      ),
   .ho_o             (ho0_o           ),
   .lo_o             (lo0_o           )
);

red_pitaya_hbg_pair i_pair1 (
   .clk_i            (clk_i           ),
   .rstn_i           (rstn_i          ),
   .src_i            (src1            ),
   .enable_i         (pair_en_i[1]    ),
   .kill_i           (kill_pair[1]    ),
   .dt_rise_i        (dt_rise1_i      ),
   .dt_fall_i        (dt_fall1_i      ),
   .min_pulse_i      (min_pulse1_i    ),
   .softstart_en_i   (softstart_en_i[1]),
   .softstart_rate_i (ss_rate1_i      ),
   .ho_o             (ho1_o           ),
   .lo_o             (lo1_o           )
);

endmodule
