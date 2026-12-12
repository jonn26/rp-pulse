/**
 * @brief PPG/HBG client-heartbeat watchdog (REQ-P10).
 *
 * Dormant after reset until the first heartbeat write, so a freshly loaded
 * bitstream without a connected client is not flagged. While dormant (or with
 * en_i clear) the PPG admits no gate drive at all (red_pitaya_ppg, drive_armed;
 * PATCH_REVIEW2 finding 1). Every heartbeat reloads the down-counter with timeout_i.
 * On expiry, expired_o latches and kill_o forces all PPG channels low and kills
 * the HBG pairs. Heartbeats received after expiry keep the counter alive but do
 * NOT clear the latch: an explicit rearm strobe is required, which also returns
 * the watchdog to the dormant state until the next heartbeat.
 *
 * en_i (ppg control b3) only stops a running countdown from expiring; it does
 * not release a latched expiry. Clearing it after expiry leaves the kill on
 * until rearm (PATCH_REVIEW finding 3: it used to mask the kill).
 */

module red_pitaya_ppg_wdog (
   // system signals
   input                 clk_i       ,  // clock
   input                 rstn_i      ,  // reset - active low
   // control
   input                 en_i        ,  // countdown enable (0: cannot expire; a latched expiry stays)
   input                 heartbeat_i ,  // strobe: client heartbeat (reload + arm)
   input                 rearm_i     ,  // strobe: clear latch, return to dormant
   input      [ 32-1: 0] timeout_i   ,  // timeout in clock cycles
   // status
   output reg            expired_o   ,  // latched expiry flag
   output reg            armed_o     ,  // watchdog running
   output reg            kill_o         // force safe state (registered)
);

(* use_dsp = "yes" *) reg [32-1:0] cnt;  // DSP-mapped down-counter (LUT budget)

// dormant from configuration (the FPGA's default INIT, written out so the
// top-level proof starts from it): no gate drive before the first heartbeat
initial armed_o = 1'b0;

always @(posedge clk_i)
if (rstn_i == 1'b0) begin
   cnt       <= 32'd0;
   expired_o <=  1'b0;
   armed_o   <=  1'b0;
   kill_o    <=  1'b0;
end else begin
   // registered; a latched expiry kills until rearm, whatever en_i does
   kill_o <= expired_o;
   if (rearm_i) begin
      expired_o <= 1'b0;
      armed_o   <= 1'b0;
   end else if (heartbeat_i) begin
      cnt     <= timeout_i;
      armed_o <= 1'b1;
   end else if (armed_o & en_i) begin
      if (cnt == 32'd0)
         expired_o <= 1'b1;
      else
         cnt <= cnt - 32'd1;
   end
end

endmodule
