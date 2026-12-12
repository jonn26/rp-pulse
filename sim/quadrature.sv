`timescale 1ns/1ps
// Four logic signals from one oscillator. Observe the core before the E1 pin stage.
// The half-bridge channels remain disabled. This is a simulation testbench.
module quadrature;
    reg clk = 0, rstn = 0, write = 0;
    reg [31:0] addr = 0, data = 0;
    wire ack, err;
    wire [7:0] requests;
    wire [3:0] phases = requests[3:0];
    always #4 clk = ~clk;

    red_pitaya_ppg dut (
        .clk_i(clk), .rstn_i(rstn),
        .exp_p_dat_i(8'd0), .exp_n_dat_i(8'd0), .dsp_sync_i(8'hff),
        .hk_p_dat_i(8'd0), .hk_p_dir_i(8'd0), .hk_n_dat_i(8'd0), .hk_n_dir_i(8'd0),
        .ppg_p_dat_o(requests),
        .sys_addr(addr), .sys_wdata(data), .sys_sel(4'hf),
        .sys_wen(write), .sys_ren(1'b0), .sys_ack(ack), .sys_err(err)
    );

    // Pulse the request for one cycle and keep the payload stable until ACK.
    task automatic put(input [31:0] offset, input [31:0] value);
        @(negedge clk);
        addr = offset;
        data = value;
        write = 1;
        @(negedge clk);
        write = 0;
        wait (ack === 1'b1);
        if (err !== 1'b0) $fatal(1, "Bus error on %h", offset);
        @(negedge clk);
    endtask

    // Sample four steady periods, checking every high and low sample.
    // Positive phase advances the rising edge relative to channel zero.
    task automatic check(input integer period);
        integer i, ch;
        reg previous;
        repeat (2 * period) @(negedge clk);
        previous = phases[0];
        @(negedge clk);
        while (!(previous === 1'b0 && phases[0] === 1'b1)) begin
            previous = phases[0];
            @(negedge clk);
        end
        for (i = 0; i < 4 * period; i = i + 1) begin
            for (ch = 0; ch < 4; ch = ch + 1)
                if (phases[ch] !== (((i + ch * period / 4) % period) < period / 2))
                    $fatal(1, "Phase mismatch on channel %0d at cycle %0d", ch, i);
            @(negedge clk);
        end
        $display("PASS  period %0d clocks   phase spacing %0d clocks", period, period/4);
    endtask

    integer channel;
    initial begin
        $dumpfile("sim/build/quadrature.vcd");
        $dumpvars(0, clk, phases, addr, data, write, ack);
        repeat (5) @(negedge clk);
        rstn = 1;
        put('h14, 'h4321);            // route channels 0..3 to request bits 0..3
        put('h20, 32'h0400_0000);     // oscillator A, 2^32 / 64
        for (channel = 0; channel < 4; channel = channel + 1) begin
            put('h60 + 16*channel, 'h10);
            put('h64 + 16*channel, 'h4000*channel);  // 0, 90, 180, 270 degrees
            put('h68 + 16*channel, 'h800);           // 50% duty
        end
        put('h04, 'h109);             // commit and enable pulse generation
        check(64);
        put('h20, 32'h0800_0000);     // stage a frequency change
        check(64);                    // the old period still holds
        put('h04, 'h109);             // commit
        check(32);
        $finish;
    end

    initial #20000 $fatal(1, "Timeout waiting for bus or pulses");
endmodule
