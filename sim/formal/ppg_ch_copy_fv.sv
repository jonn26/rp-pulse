// Harness for ppg_ch_copy.sby: every input of red_pitaya_ppg_ch free.
module ppg_ch_copy_fv (
   input           clk_i,
   input           rstn_i,
   input  [35-1:0] phase_i,
   input           gate_i,
   input  [16-1:0] phase_offset_i,
   input  [12-1:0] duty_i,
   input  [ 2-1:0] div_log2_i,
   input           invert_i,
   input           enable_i,
   input           kill_i
);
wire out, out_hbg;
red_pitaya_ppg_ch dut (
   .clk_i(clk_i), .rstn_i(rstn_i), .phase_i(phase_i), .gate_i(gate_i),
   .phase_offset_i(phase_offset_i), .duty_i(duty_i), .div_log2_i(div_log2_i),
   .invert_i(invert_i), .enable_i(enable_i), .kill_i(kill_i),
   .out_o(out), .out_hbg_o(out_hbg));
always @(*) assert (out_hbg == out);
always @(*) cover (out);
endmodule
