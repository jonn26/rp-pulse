`timescale 1ns/1ps
// A counterexample to "a pair cannot start while the fault input is high".
// Isolate one HBG pair and the output register stage. No CPU or bus model.
// The fault is high at the rearm edge but has yet to traverse the synchronizer.
module rearm;
    reg clk = 0, rstn = 0, fault = 0, request = 0;
    wire [3:0] state;
    wire [1:0] killed;
    wire [15:0] pads, released;
    wire quiet;
    wire [1:0] pair = pads[13:12];
    integer active_clocks = 0;
    always #4 clk = ~clk;

    red_pitaya_hbg hbg (
        .clk_i(clk), .rstn_i(rstn), .ch_i(6'd0), .exp_in_i({14'd0, fault, 1'b0}),
        .wd_kill_i(1'b0), .fault_pol_i(1'b0), .fault_mask_i(2'b11),
        .fault_filter_i(8'd2), .fault_pin_i(4'd1), .fault_cfg_wr_i(1'b0),
        .rearm_i(request), .pair_en_i(2'b01), .softstart_en_i(2'b00),
        .src0_i(3'd0), .src1_i(3'd0), .dt_rise0_i(8'd0), .dt_fall0_i(8'd0),
        .dt_rise1_i(8'd0), .dt_fall1_i(8'd0), .min_pulse0_i(8'd0),
        .min_pulse1_i(8'd0), .ss_rate0_i(16'd0), .ss_rate1_i(16'd0),
        .killed_o(killed), .quiet_o(quiet), .ho0_o(state[0]), .lo0_o(state[1]),
        .ho1_o(state[2]), .lo1_o(state[3])
    );

    red_pitaya_e1_pins pins (
        .clk_i(clk), .rstn_i(rstn), .ppg_dat_i(16'd0), .ppg_sel_i(16'd0),
        .gate_on_i(state), .gate_kill_i(killed), .pad_i_o(pads), .pad_t_o(released)
    );

    initial begin
        $dumpfile("sim/build/rearm.vcd");
        $dumpvars(0, clk, fault, request, quiet, killed, pair);
        repeat (4) @(negedge clk);
        rstn = 1;
        repeat (12) @(negedge clk);
        if (quiet !== 1 || killed[0] !== 1 || pair !== 0) $fatal(1, "Unexpected initial state");
        fault = 1;
        request = 1;
        repeat (16) begin
            @(negedge clk);
            request = 0;
            if (released[13:12] !== 0 || (pair !== 2'b00 && pair !== 2'b10))
                $fatal(1, "Unexpected output state %b", pair);
            if (pair == 2'b10) active_clocks = active_clocks + 1;
        end
        if (pair !== 0 || killed[0] !== 1) $fatal(1, "Pair did not return to off");
        if (active_clocks != 3)
            $fatal(1, "Expected the known 3-cycle counterexample, observed %0d. Review the behavior.", active_clocks);
        $display("KNOWN ISSUE reproduced: one output active for %0d clocks while fault stayed high.", active_clocks);
        $finish;
    end
endmodule
