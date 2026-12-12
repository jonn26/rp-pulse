/**
 * @brief PPG/HBG pin-request multiplexer for the sixteen E1 pins (REQ-P1).
 *
 * Pure combinational logic, moved out of red_pitaya_ppg so the pin path can
 * be checked on its own (sim/formal/). 4 bits per pin select the pin source;
 * code 0 and codes 9-15 leave the pin to stock housekeeping (sel = 0).
 *
 *   code  source                 code  source
 *   0     hk (not selected)      7     burst-active A (forced low by wd_kill)
 *   1-6   PPG channel out0-out5  8     burst-active B (forced low by wd_kill)
 *   9-12  formerly ho0/lo0/ho1/lo1: no longer routed here (= hk)
 *
 * The final choice against housekeeping is made here as well, so the pin
 * data reaches the E1 pin stage's IOB register through one LUT tree inside
 * this module rather than a second one across the module boundary (routed
 * build 2026-12-05: the thinnest E1 paths were three LUTs in two modules):
 *   p_dat_o = PPG source where a code selects one, else housekeeping data
 *   p_sel_o = 1 where the pin is to be driven: a PPG code, or housekeeping's
 *             direction bit
 *
 * The HBG gate outputs do not pass through this mux. They reach the
 * connector only on the gate wires of the build-time gate profile, through
 * the E1 pin stage (red_pitaya_e1_pins), which ignores these outputs on
 * those pins. The register that follows is that stage, one cycle, packed
 * into the pin's IOB.
 */

module red_pitaya_ppg_pinmux (
   input      [ 32-1: 0] pinmux_p_i  ,  // 8 x 4 bit, pin i at [4i+3:4i]
   input      [ 32-1: 0] pinmux_n_i  ,
   input      [  6-1: 0] ch_i        ,  // PPG channel outputs out0..out5
   input                 active_a_i  ,  // burst-active, gate engine A
   input                 active_b_i  ,  // burst-active, gate engine B
   input                 wd_kill_i   ,  // watchdog kill
   input      [  8-1: 0] hk_p_dat_i  ,  // housekeeping data and direction (1 = drive)
   input      [  8-1: 0] hk_p_dir_i  ,
   input      [  8-1: 0] hk_n_dat_i  ,
   input      [  8-1: 0] hk_n_dir_i  ,
   output     [  8-1: 0] p_dat_o     ,  // pin data
   output     [  8-1: 0] p_sel_o     ,  // 1: pin driven (PPG code or HK direction)
   output     [  8-1: 0] n_dat_o     ,
   output     [  8-1: 0] n_sel_o
);

// what the PPG asks for, by code (0 where the code leaves the pin to HK)
reg  [8-1:0] p_req_dat, p_req_sel, n_req_dat, n_req_sel;

assign p_dat_o = (p_req_sel & p_req_dat) | (~p_req_sel & hk_p_dat_i);
assign p_sel_o =  p_req_sel | hk_p_dir_i;
assign n_dat_o = (n_req_sel & n_req_dat) | (~n_req_sel & hk_n_dat_i);
assign n_sel_o =  n_req_sel | hk_n_dir_i;

integer i;

always @(*) begin
   for (i=0; i<8; i=i+1) begin
      case (pinmux_p_i[i*4 +: 4])
         4'd1:    begin p_req_dat[i] = ch_i[0];                p_req_sel[i] = 1'b1; end
         4'd2:    begin p_req_dat[i] = ch_i[1];                p_req_sel[i] = 1'b1; end
         4'd3:    begin p_req_dat[i] = ch_i[2];                p_req_sel[i] = 1'b1; end
         4'd4:    begin p_req_dat[i] = ch_i[3];                p_req_sel[i] = 1'b1; end
         4'd5:    begin p_req_dat[i] = ch_i[4];                p_req_sel[i] = 1'b1; end
         4'd6:    begin p_req_dat[i] = ch_i[5];                p_req_sel[i] = 1'b1; end
         4'd7:    begin p_req_dat[i] = active_a_i & ~wd_kill_i; p_req_sel[i] = 1'b1; end
         4'd8:    begin p_req_dat[i] = active_b_i & ~wd_kill_i; p_req_sel[i] = 1'b1; end
         default: begin p_req_dat[i] = 1'b0;                   p_req_sel[i] = 1'b0; end
      endcase
      case (pinmux_n_i[i*4 +: 4])
         4'd1:    begin n_req_dat[i] = ch_i[0];                n_req_sel[i] = 1'b1; end
         4'd2:    begin n_req_dat[i] = ch_i[1];                n_req_sel[i] = 1'b1; end
         4'd3:    begin n_req_dat[i] = ch_i[2];                n_req_sel[i] = 1'b1; end
         4'd4:    begin n_req_dat[i] = ch_i[3];                n_req_sel[i] = 1'b1; end
         4'd5:    begin n_req_dat[i] = ch_i[4];                n_req_sel[i] = 1'b1; end
         4'd6:    begin n_req_dat[i] = ch_i[5];                n_req_sel[i] = 1'b1; end
         4'd7:    begin n_req_dat[i] = active_a_i & ~wd_kill_i; n_req_sel[i] = 1'b1; end
         4'd8:    begin n_req_dat[i] = active_b_i & ~wd_kill_i; n_req_sel[i] = 1'b1; end
         default: begin n_req_dat[i] = 1'b0;                   n_req_sel[i] = 1'b0; end
      endcase
   end
end

endmodule
