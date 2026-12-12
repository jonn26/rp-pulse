/**
 * @brief PPG burst gate engine (one per NCO).
 *
 * Modes (REQ-P6):
 *   0 - continuous: gate permanently asserted, engine idle.
 *   1 - repeat: after arm, N fundamental cycles on / M cycles off, repeating
 *       until abort.
 *   2 - single-shot: after arm, waits for the software or external trigger,
 *       then gates exactly N fundamental cycles and returns to IDLE (re-arm
 *       required for the next burst).
 *
 * Cycle counters are 24 bit (up to 16.7M fundamental cycles per burst) and
 * count from N down to 1, so no N-1 pre-subtraction is needed. All gate
 * transitions are aligned to the NCO wrap strobe, so bursts consist of whole
 * fundamental cycles; per-channel whole-pulse alignment is handled by the gate
 * resampler inside red_pitaya_ppg_ch. abort_i stops immediately (emergency
 * stop, not phase aligned).
 *
 * active_o asserts while a burst is in progress and drives the burst-active
 * trigger output (DIO pin and scope trigger fabric).
 */

module red_pitaya_ppg_gate (
   // system signals
   input                 clk_i        ,  // clock
   input                 rstn_i       ,  // reset - active low
   // NCO timing
   input                 wrap_i       ,  // fundamental cycle boundary strobe
   // configuration
   input      [  2-1: 0] mode_i       ,  // 0 continuous, 1 repeat, 2 single-shot
   input                 trig_src_i   ,  // single-shot trigger: 0 software, 1 external
   input                 ext_trig_i   ,  // external trigger (already synchronized)
   input      [ 24-1: 0] on_cycles_i  ,  // N: gated-on fundamental cycles (>= 1)
   input      [ 24-1: 0] off_cycles_i ,  // M: gated-off fundamental cycles (repeat mode)
   // command strobes
   input                 arm_i        ,  // arm the engine
   input                 sw_trig_i    ,  // software trigger (single-shot)
   input                 abort_i      ,  // stop and disarm immediately
   // outputs
   output reg            gate_o       ,  // channel gate
   output reg            active_o     ,  // burst in progress
   output                armed_o         // engine armed, waiting for boundary/trigger
);

localparam ST_IDLE  = 2'd0;
localparam ST_ARMED = 2'd1;
localparam ST_ON    = 2'd2;
localparam ST_OFF   = 2'd3;

reg  [ 2-1:0] state    ;
reg  [24-1:0] cnt      ;
reg           cnt_last ;  // look-ahead (cnt will be 1 after this wrap): keeps
                          // the 24-bit compare off the counter's single-cycle
                          // enable loop; wraps are >= 2 cycles apart
reg           ext_q    ;
reg           trig_pend;

wire continuous = (mode_i == 2'd0);
wire single     = (mode_i == 2'd2);
wire trig_fire  = trig_src_i ? (ext_trig_i & ~ext_q) : sw_trig_i;

assign armed_o = (state == ST_ARMED);

always @(posedge clk_i)
if (rstn_i == 1'b0) begin
   state     <= ST_IDLE;
   cnt       <= 24'd0;
   cnt_last  <= 1'b0;
   ext_q     <= 1'b0;
   trig_pend <= 1'b0;
   gate_o    <= 1'b0;
   active_o  <= 1'b0;
end else begin
   ext_q <= ext_trig_i;

   if (continuous) begin
      state     <= ST_IDLE;
      trig_pend <= 1'b0;
      gate_o    <= 1'b1;
      active_o  <= 1'b0;
   end else if (abort_i) begin
      state     <= ST_IDLE;
      trig_pend <= 1'b0;
      gate_o    <= 1'b0;
      active_o  <= 1'b0;
   end else begin
      case (state)
         ST_IDLE: begin
            gate_o   <= 1'b0;
            active_o <= 1'b0;
            if (arm_i) begin
               state     <= ST_ARMED;
               trig_pend <= 1'b0;
            end
         end
         ST_ARMED: begin
            if (single & trig_fire)
               trig_pend <= 1'b1;
            // repeat mode starts at first boundary after arming;
            // single-shot starts at first boundary after the trigger
            if (wrap_i & (~single | trig_pend | trig_fire)) begin
               state     <= ST_ON;
               cnt       <= on_cycles_i;
               cnt_last  <= (on_cycles_i == 24'd1);
               trig_pend <= 1'b0;
               gate_o    <= 1'b1;
               active_o  <= 1'b1;
            end
         end
         ST_ON: begin
            if (wrap_i) begin
               if (cnt_last) begin
                  if (single) begin
                     state    <= ST_IDLE;
                     gate_o   <= 1'b0;
                     active_o <= 1'b0;
                  end else if (off_cycles_i == 24'd0) begin
                     cnt      <= on_cycles_i;  // M = 0: stay on
                     cnt_last <= (on_cycles_i == 24'd1);
                  end else begin
                     state    <= ST_OFF;
                     cnt      <= off_cycles_i;
                     cnt_last <= (off_cycles_i == 24'd1);
                     gate_o   <= 1'b0;
                     active_o <= 1'b0;
                  end
               end else begin
                  cnt      <= cnt - 24'd1;
                  cnt_last <= (cnt == 24'd2);
               end
            end
         end
         ST_OFF: begin
            if (wrap_i) begin
               if (cnt_last) begin
                  state    <= ST_ON;
                  cnt      <= on_cycles_i;
                  cnt_last <= (on_cycles_i == 24'd1);
                  gate_o   <= 1'b1;
                  active_o <= 1'b1;
               end else begin
                  cnt      <= cnt - 24'd1;
                  cnt_last <= (cnt == 24'd2);
               end
            end
         end
         default: state <= ST_IDLE;
      endcase
   end
end

endmodule
