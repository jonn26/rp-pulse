/**
 * @brief E1 expansion pins: the last register stage before the sixteen pads,
 *        and the only logic that drives the half-bridge gate wires.
 *
 * This module models the registered data and output-enable signals.
 * The board buffers and placement constraints are outside this example.
 *
 * Gate wires (REQ-H3, REQ-H5, REQ-H6). The build-time gate profile names, for
 * each HBG pair that is wired to a gate driver, the pin of its HO wire, the
 * pin of its LO wire and the level at which each wire's receiver turns its
 * switch on (ACTIVE_LOW). Those four pins belong to this stage alone:
 *   - housekeeping and the PPG pin mux cannot drive them, whatever their
 *     direction, data or mux code (no software path reaches them);
 *   - they are always driven (T = 0, also as the INIT value), so no pull or
 *     receiver bias decides their level once the FPGA is configured;
 *   - each is at its off level (in its own receiver polarity) at INIT, on
 *     every edge that samples reset, one edge after a registered kill, and
 *     whenever its HBG output register is off;
 *   - the two wires of a pair are never on together, and a wire turns on only
 *     if its partner was off at the previous edge: at least one clock (8 ns)
 *     of both-off between the two, whatever the inputs do.
 * The digital assertions in sim/formal/e1_pins_fv.sv cover the four
 * specified profiles. An isolated pulse during a fault can satisfy
 * non-overlap. Run make reproduce to see this case.
 *
 * The receiver polarity is a property of the wiring, not of software, so it
 * is a parameter. The HBG's runtime polarity bits (pairN_cfg b3/b4) must
 * agree with it or the pair is held off (red_pitaya_ppg); they cannot change
 * what level this stage drives.
 *
 * All other pins: stock housekeeping, or the PPG pin mux where its code is
 * nonzero, as before (the choice is made in red_pitaya_ppg_pinmux), with
 * these changes: every pin is released (T = 1) on the first edge that
 * samples reset; the HBG fault input pin of the profile (FAULT_PIN) is never
 * driven, so no output can mask the interlock; and the P/N partner of every
 * gate wire is never driven either, so the pin routed beside a gate wire
 * stays quiet (guide section 2; PATCH_REVIEW findings 4c and 8). These pins
 * are build-time constants, released from INIT on, so no write and no
 * selector change can drive them for even one edge (PATCH_REVIEW2 finding
 * 2). A profile whose fault pin is a gate wire or a gate wire's partner does
 * not build.
 *
 * Latency (clock edges, 8 ns each). HBG output register -> gate pin: 1.
 * gate_kill_i -> kill_q -> gate pin off: 2, in parallel with the HBG's own
 * kill (kill -> HBG output register -> pin, also 2), so qualified fault ->
 * pins off stays 3 (latch, then these 2). PPG request -> pin: 1. Housekeeping
 * data/direction -> pin: 1. Reset sampled -> pins off/released: same edge.
 */

module red_pitaya_e1_pins #(
   // gate profile; pin index 0-7 = DIO0_P..DIO7_P, 8-15 = DIO0_N..DIO7_N
   // (the encoding of hbg.fault_pin). Set in red_pitaya_top.
   parameter [ 2-1:0] PAIR_WIRED = 2'b11,     // pair k drives gate wires
   parameter [ 4-1:0] HO0_PIN    = 4'd12,     // DIO4_N
   parameter [ 4-1:0] LO0_PIN    = 4'd13,     // DIO5_N
   parameter [ 4-1:0] HO1_PIN    = 4'd15,     // DIO7_N
   parameter [ 4-1:0] LO1_PIN    = 4'd14,     // DIO6_N
   parameter [ 4-1:0] ACTIVE_LOW = 4'b0000,   // {lo1, ho1, lo0, ho0}: on at a low pin
   parameter [ 4-1:0] FAULT_PIN  = 4'd1       // HBG fault input (DIO1_P), never driven
)(
   input              clk_i       ,  // adc_clk
   input              rstn_i      ,  // adc_rstn, active low
   // pin requests from the PPG pin mux, which has already chosen between a
   // PPG source and housekeeping (combinational from registered sources)
   input  [16-1: 0]   ppg_dat_i   ,  // {n, p}
   input  [16-1: 0]   ppg_sel_i   ,  // 1: drive the pin (PPG code or HK direction)
   // HBG
   input  [ 4-1: 0]   gate_on_i   ,  // {lo1, ho1, lo0, ho0}: output registers, 1 = switch on
   input  [ 2-1: 0]   gate_kill_i ,  // per pair: latched fault (masked) | watchdog
   // to the IOBUFs
   output [16-1: 0]   pad_i_o     ,  // IOBUF.I
   output [16-1: 0]   pad_t_o        // IOBUF.T, 1 = high impedance
);

localparam [16-1:0] ONE = 16'd1;

localparam [16-1:0] GATE_MASK =
   (PAIR_WIRED[0] ? ((ONE << HO0_PIN) | (ONE << LO0_PIN)) : 16'd0) |
   (PAIR_WIRED[1] ? ((ONE << HO1_PIN) | (ONE << LO1_PIN)) : 16'd0);

// pin level of each gate wire while its switch is off
localparam [16-1:0] OFF_LEVEL =
   ((PAIR_WIRED[0] & ACTIVE_LOW[0]) ? (ONE << HO0_PIN) : 16'd0) |
   ((PAIR_WIRED[0] & ACTIVE_LOW[1]) ? (ONE << LO0_PIN) : 16'd0) |
   ((PAIR_WIRED[1] & ACTIVE_LOW[2]) ? (ONE << HO1_PIN) : 16'd0) |
   ((PAIR_WIRED[1] & ACTIVE_LOW[3]) ? (ONE << LO1_PIN) : 16'd0);

// P/N partner of each gate wire (pin i and pin i ^ 8 share a differential
// pair), and every pin that is always released: the partners and the fault
// input
localparam [16-1:0] PARTNER_MASK  = {GATE_MASK[7:0], GATE_MASK[15:8]} & ~GATE_MASK;
localparam [16-1:0] RELEASED_MASK = PARTNER_MASK | (ONE << FAULT_PIN);

// a profile that puts the fault input on a gate wire or beside one cannot build
generate
   if (((ONE << FAULT_PIN) & (GATE_MASK | PARTNER_MASK)) != 16'd0)
   begin : bad_fault_pin
      fault_pin_error_on_or_beside_a_gate_wire u_error ();
   end
endgenerate

// a profile that puts two wires on one pin cannot build
generate
   if ((PAIR_WIRED[0] && (HO0_PIN == LO0_PIN)) ||
       (PAIR_WIRED[1] && (HO1_PIN == LO1_PIN)) ||
       ((PAIR_WIRED == 2'b11) &&
        ((HO0_PIN == HO1_PIN) || (HO0_PIN == LO1_PIN) ||
         (LO0_PIN == HO1_PIN) || (LO0_PIN == LO1_PIN))))
   begin : bad_gate_profile
      gate_profile_error_two_wires_on_one_pin u_error ();
   end
endgenerate

// INIT: gate wires driven at their off level, every other pin released.
// EXTRACT_RESET = "no": reset stays in the next-state logic, not on the
// flip-flops' SR pin. In an OLOGIC the output and tristate registers share
// one SR input; a reset extracted onto one of them but not the other (data
// has none on ordinary pins) would keep the pair from packing into the IOB.
(* IOB = "TRUE", EXTRACT_RESET = "no" *) reg [16-1:0] dat_q  = OFF_LEVEL;
(* IOB = "TRUE", EXTRACT_RESET = "no" *) reg [16-1:0] tri_q  = ~GATE_MASK;
reg                [ 2-1:0] kill_q = 2'b11;

// switch state the gate pins present now (pin level xor receiver polarity).
// Hardware implementations can replicate these registers for feedback.
// The formal model only includes the RTL below.
wire ho0_q = dat_q[HO0_PIN] ^ ACTIVE_LOW[0];
wire lo0_q = dat_q[LO0_PIN] ^ ACTIVE_LOW[1];
wire ho1_q = dat_q[HO1_PIN] ^ ACTIVE_LOW[2];
wire lo1_q = dat_q[LO1_PIN] ^ ACTIVE_LOW[3];

// next switch state: on only if requested, the partner is neither requested
// nor on now, no kill and no reset
wire ho0_d = rstn_i & ~kill_q[0] & gate_on_i[0] & ~gate_on_i[1] & ~lo0_q;
wire lo0_d = rstn_i & ~kill_q[0] & gate_on_i[1] & ~gate_on_i[0] & ~ho0_q;
wire ho1_d = rstn_i & ~kill_q[1] & gate_on_i[2] & ~gate_on_i[3] & ~lo1_q;
wire lo1_d = rstn_i & ~kill_q[1] & gate_on_i[3] & ~gate_on_i[2] & ~ho1_q;

// pin levels of the gate wires (continuous assignment: an always @(*) here
// would not run at time zero in Icarus while its inputs stay constant)
wire [16-1:0] gate_dat =
   (PAIR_WIRED[0] ? (({15'd0, ho0_d ^ ACTIVE_LOW[0]} << HO0_PIN) |
                     ({15'd0, lo0_d ^ ACTIVE_LOW[1]} << LO0_PIN)) : 16'd0) |
   (PAIR_WIRED[1] ? (({15'd0, ho1_d ^ ACTIVE_LOW[2]} << HO1_PIN) |
                     ({15'd0, lo1_d ^ ACTIVE_LOW[3]} << LO1_PIN)) : 16'd0);

// every other pin: as the pin mux asks (PPG where selected, else
// housekeeping); released in reset, and always for the fault input and the
// gate wires' partners. Those always-released pins carry constant data 0 and
// T = 1, so no register is left for them: IOBUF.I = GND, IOBUF.T = VCC.
wire [16-1:0] pin_dat   = ppg_dat_i & ~RELEASED_MASK;
wire [16-1:0] pin_tri   = {16{~rstn_i}} | ~ppg_sel_i | RELEASED_MASK;

always @(posedge clk_i) begin
   kill_q <= gate_kill_i;
   dat_q  <= (pin_dat & ~GATE_MASK) | gate_dat;
   tri_q  <=  pin_tri & ~GATE_MASK;
end

assign pad_i_o = dat_q;
assign pad_t_o = tri_q;

endmodule
