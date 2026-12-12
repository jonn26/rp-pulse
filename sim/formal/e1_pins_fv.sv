/**
 * @brief Formal harness: the E1 pin stage alone (red_pitaya_e1_pins), every
 *        input free on every clock edge, no assumption at all.
 *
 * The guarantee lives in this stage, so it is proven here for any behaviour
 * of everything upstream: every pin request from the pin mux (PPG or
 * housekeeping),
 * the HBG switch on-states (both on together included), the kills and
 * reset, each arbitrary on every edge, from the INIT state
 * the bitstream loads.
 *
 * Gate wires are judged at the pads in the receiver's polarity. A released
 * pad (T = 1) counts as ON: what it reads then depends on pulls and receiver
 * bias, which the FPGA does not control, so the proof does not lean on them.
 *
 * Parameters: the wiring under test, with the profile's fault input pin.
 * Tasks in e1_pins.sby run the bench profile, all-active-low, mixed polarity
 * across the P and N banks, and a single wired pair (Click Shield, fault on
 * DIO5_P). The fault pin and the P/N partners of the gate wires are released
 * on every edge from INIT and carry no data (PATCH_REVIEW2 finding 2,
 * PATCH_REVIEW finding 8): the harness computes that set itself.
 */

module e1_pins_fv #(
   parameter [ 2-1:0] PAIR_WIRED = 2'b11,
   parameter [ 4-1:0] HO0_PIN    = 4'd12,
   parameter [ 4-1:0] LO0_PIN    = 4'd13,
   parameter [ 4-1:0] HO1_PIN    = 4'd15,
   parameter [ 4-1:0] LO1_PIN    = 4'd14,
   parameter [ 4-1:0] ACTIVE_LOW = 4'b0000,
   parameter [ 4-1:0] FAULT_PIN  = 4'd1
)(
   input             clk_i       ,
   input             rstn_i      ,
   input  [16-1: 0]  ppg_dat_i   ,
   input  [16-1: 0]  ppg_sel_i   ,
   input  [ 4-1: 0]  gate_on_i   ,
   input  [ 2-1: 0]  gate_kill_i
);

wire [16-1:0] pad_i, pad_t;

red_pitaya_e1_pins #(
   .PAIR_WIRED (PAIR_WIRED),
   .HO0_PIN    (HO0_PIN   ),
   .LO0_PIN    (LO0_PIN   ),
   .HO1_PIN    (HO1_PIN   ),
   .LO1_PIN    (LO1_PIN   ),
   .ACTIVE_LOW (ACTIVE_LOW),
   .FAULT_PIN  (FAULT_PIN )
) dut (
   .clk_i       (clk_i      ),
   .rstn_i      (rstn_i     ),
   .ppg_dat_i   (ppg_dat_i  ),
   .ppg_sel_i   (ppg_sel_i  ),
   .gate_on_i   (gate_on_i  ),
   .gate_kill_i (gate_kill_i),
   .pad_i_o     (pad_i      ),
   .pad_t_o     (pad_t      )
);

// edges seen since the INIT state (saturating)
reg [1:0] age = 2'd0;
always @(posedge clk_i) if (age != 2'd3) age <= age + 2'd1;

// receiver state at each gate wire; a released pad counts as on
wire ho0 = pad_t[HO0_PIN] | (pad_i[HO0_PIN] ^ ACTIVE_LOW[0]);
wire lo0 = pad_t[LO0_PIN] | (pad_i[LO0_PIN] ^ ACTIVE_LOW[1]);
wire ho1 = pad_t[HO1_PIN] | (pad_i[HO1_PIN] ^ ACTIVE_LOW[2]);
wire lo1 = pad_t[LO1_PIN] | (pad_i[LO1_PIN] ^ ACTIVE_LOW[3]);

localparam [16-1:0] ONE = 16'd1;
localparam [16-1:0] GATE_PINS =
   (PAIR_WIRED[0] ? ((ONE << HO0_PIN) | (ONE << LO0_PIN)) : 16'd0) |
   (PAIR_WIRED[1] ? ((ONE << HO1_PIN) | (ONE << LO1_PIN)) : 16'd0);
// never driven: the fault input, and the pin sharing a P/N pair with a gate
// wire (pin i and pin i ^ 8) unless that pin is a gate wire itself
reg  [16-1:0] reserved;
integer r;
always @(*) begin
   reserved = ONE << FAULT_PIN;
   for (r = 0; r < 16; r = r + 1)
      if (GATE_PINS[r] && !GATE_PINS[r ^ 8]) reserved[r ^ 8] = 1'b1;
end

// previous-edge copies of the inputs and pad states
reg  [16-1:0] ppg_dat_q, ppg_sel_q;
reg  [ 4-1:0] on_q;
reg  [ 2-1:0] kill_q, kill_qq;
reg           rstn_q;
reg  [ 4-1:0] wire_q;   // {lo1, ho1, lo0, ho0} receiver state one edge ago
always @(posedge clk_i) begin
   ppg_dat_q <= ppg_dat_i;
   ppg_sel_q <= ppg_sel_i;
   on_q      <= gate_on_i;
   kill_q    <= gate_kill_i;
   kill_qq   <= kill_q;
   rstn_q    <= rstn_i;
   wire_q    <= {lo1, ho1, lo0, ho0};
end

integer i;
always @(*) begin
   // ---- gate wires, every cycle including INIT ----
   if (PAIR_WIRED[0]) begin
      // REQ-H3 at the pins: never both on
      assert (!(ho0 && lo0));
      // always driven, never left to a pull
      assert (!pad_t[HO0_PIN] && !pad_t[LO0_PIN]);
      // INIT (configuration) state: both off
      if (age == 2'd0) assert (!ho0 && !lo0);
   end
   if (PAIR_WIRED[1]) begin
      assert (!(ho1 && lo1));
      assert (!pad_t[HO1_PIN] && !pad_t[LO1_PIN]);
      if (age == 2'd0) assert (!ho1 && !lo1);
   end

   if (age >= 2'd1) begin
      if (PAIR_WIRED[0]) begin
         // a wire turns on only one edge or more after its partner was off
         assert (!(wire_q[0] && lo0) && !(wire_q[1] && ho0));
         // reset sampled on the last edge: both off on that edge
         if (!rstn_q) assert (!ho0 && !lo0);
         // the HBG output register was off: the wire is off one edge later
         if (!on_q[0]) assert (!ho0);
         if (!on_q[1]) assert (!lo0);
      end
      if (PAIR_WIRED[1]) begin
         assert (!(wire_q[2] && lo1) && !(wire_q[3] && ho1));
         if (!rstn_q) assert (!ho1 && !lo1);
         if (!on_q[2]) assert (!ho1);
         if (!on_q[3]) assert (!lo1);
      end
      // ---- every other pin: as the pin mux asks, one edge later ----
      for (i = 0; i < 16; i = i + 1) if (!GATE_PINS[i] && !reserved[i]) begin
         assert (pad_t[i] == (!rstn_q || !ppg_sel_q[i]));
         assert (pad_i[i] == ppg_dat_q[i]);
      end
   end else begin
      for (i = 0; i < 16; i = i + 1) if (!GATE_PINS[i])
         assert (pad_t[i]);                       // INIT: released
   end
   // ---- the fault input and the partners: released, no data, every edge ----
   for (i = 0; i < 16; i = i + 1) if (reserved[i]) begin
      assert (pad_t[i]);
      assert (!pad_i[i]);
   end

   // kill present two edges ago: the pair's wires are off now
   if (age >= 2'd2) begin
      if (PAIR_WIRED[0] && kill_qq[0]) assert (!ho0 && !lo0);
      if (PAIR_WIRED[1] && kill_qq[1]) assert (!ho1 && !lo1);
   end
end

// non-vacuity: each wire can be on, and both orders of switching happen
always @(*) begin
   if (PAIR_WIRED[0]) begin
      cover (ho0);
      cover (lo0);
      cover (wire_q[0] && !ho0 && !lo0 && age >= 2'd1);
   end
   if (PAIR_WIRED[1]) begin
      cover (ho1);
      cover (lo1);
   end
end

endmodule

// profile selection for e1_pins.sby
`define FV_CONN (.clk_i(clk_i), .rstn_i(rstn_i), .ppg_dat_i(ppg_dat_i), .ppg_sel_i(ppg_sel_i), .gate_on_i(gate_on_i), .gate_kill_i(gate_kill_i))
module e1_pins_top (
   input             clk_i       ,
   input             rstn_i      ,
   input  [16-1: 0]  ppg_dat_i   ,
   input  [16-1: 0]  ppg_sel_i   ,
   input  [ 4-1: 0]  gate_on_i   ,
   input  [ 2-1: 0]  gate_kill_i
);
`ifdef FV_PROFILE_ACTIVELOW
   e1_pins_fv #(.PAIR_WIRED(2'b11), .HO0_PIN(12), .LO0_PIN(13), .HO1_PIN(15), .LO1_PIN(14),
                .ACTIVE_LOW(4'b1111)) fv `FV_CONN;
`elsif FV_PROFILE_MIXED
   e1_pins_fv #(.PAIR_WIRED(2'b11), .HO0_PIN(3), .LO0_PIN(11), .HO1_PIN(0), .LO1_PIN(7),
                .ACTIVE_LOW(4'b0110)) fv `FV_CONN;
`elsif FV_PROFILE_SHIELD
   e1_pins_fv #(.PAIR_WIRED(2'b10), .HO0_PIN(12), .LO0_PIN(13), .HO1_PIN(15), .LO1_PIN(14),
                .ACTIVE_LOW(4'b0000), .FAULT_PIN(5)) fv `FV_CONN;
`else
   e1_pins_fv #(.PAIR_WIRED(2'b11), .HO0_PIN(12), .LO0_PIN(13), .HO1_PIN(15), .LO1_PIN(14),
                .ACTIVE_LOW(4'b0000)) fv `FV_CONN;
`endif
endmodule
