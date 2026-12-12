/**
 * @brief Polyphase Pump Generator + Half-Bridge Deadtime Generator, bus block 5.
 *
 * Occupies system bus region 5 (0x40500000). Sub-decode on sys_addr[16]:
 * PPG registers at 0x0xxxx, HBG registers at 0x1xxxx, so the Python layer sees
 * two modules (Ppg at 0x40500000, Hbg at 0x40510000) behind one bus port.
 *
 * Double buffering (REQ-P4): frequency, ramp and per-channel phase/duty/config
 * writes land in shadow registers; writing the commit strobe (control bit 0)
 * copies every shadow to its active register in a single clock cycle, so a
 * running multi-phase pattern retunes atomically. Readback of every RW
 * register is served by the write-mirror RAM (quantized readback, REQ-S2).
 * Register addresses are decoded on {addr[16], addr[7:0]}; higher offsets
 * within the 64 kB banks alias onto these registers.
 *
 * Pin mux (REQ-P1): 4 bits per E1 pin in pinmux_p/pinmux_n select the pin
 * source; code 0 (reset default) leaves the pin under stock housekeeping
 * control, satisfying safe defaults at load (REQ-P10) together with the
 * default-off master enable. The pin requests leave this module unregistered;
 * the one register between them and the pad is the top-level E1 pin stage
 * (red_pitaya_e1_pins), packed into the pin's IOB.
 *
 * Gate outputs: the HBG pairs leave this module as switch on-states
 * (gate_on_o) plus their kills (gate_kill_o); the E1 pin stage drives them
 * onto the gate wires of the build-time gate profile (GATE_PROFILE, set in
 * red_pitaya_top), in each wire's fixed receiver polarity. They are not in
 * the pin mux. A pair runs only while its enable bit, the PPG master enable
 * and a polarity match hold: pairN_cfg inv_ho/inv_lo must equal the
 * profile's receiver polarity for that pair, otherwise the pair is held off.
 *
 * Phase coherence (REQ-P7): with sync_mode set, both NCOs are held at zero
 * phase while the selected bit of the (read-only observed) DSP sync register
 * is cleared - one write to the existing DSP sync register restarts the IQ
 * NCO and the PPG NCOs on the same clock edge. A snapshot strobe latches both
 * NCO phases and a free-running 64-bit cycle counter simultaneously.
 *
 * === PPG register map (offset from 0x40500000) ===
 * 0x00  ID/version (RO)
 * 0x04  control: b0 commit (strobe), b1 sync_mode, b2 trig_to_scope_en,
 *                b3 wd_en, b4 wd_rearm (strobe), b8 master_enable
 * 0x08  status (RO): b0 wd_expired, b1 gate A active, b2 gate B active,
 *                    b3 gate A armed, b4 gate B armed, b5 wd_armed,
 *                    b6 gate drive armed (wd_armed and wd_en)
 * 0x0C  heartbeat (any write reloads the watchdog)
 * 0x10  sync_source (3 bit, default 5 = IQ0)
 * 0x14  pinmux_p (8 x 4 bit)   0x18 pinmux_n (8 x 4 bit)   (read back from the registers)
 * 0x1C  snapshot (any write latches snap registers)
 * 0x20  nco_a_ftw [S]          0x24 nco_b_ftw [S]
 * 0x28  nco_a_ramp low 32 bits [S]   0x2C nco_a_ramp high 16 bits [S]
 *       (48-bit signed ramp word; rate = word * 360 * f_clk / 2^48 deg/s)
 * 0x30  gate_a_cfg: b1:0 mode, b2 trig_src
 * 0x34  gate_a_on_cycles       0x38 gate_a_off_cycles
 * 0x3C  gate_a_cmd: b0 arm, b1 sw_trig, b2 abort (strobes)
 * 0x40-0x4C  gate_b (same layout)
 * 0x50  wd_timeout (cycles, default 125,000,000 = 1 s)
 * 0x60 + i*0x10  ch{i}_cfg: b0 nco, b2:1 div_log2, b3 invert, b4 enable [S]
 * 0x64 + i*0x10  ch{i}_phase (16 bit) [S]
 * 0x68 + i*0x10  ch{i}_duty (12 bit) [S]          (i = 0..5)
 * 0xC0  snap_phase_a (RO)      0xC4 snap_phase_b (RO)
 * 0xC8  snap_cycles low (RO)   0xCC snap_cycles high (RO)
 * 0xD0  nco_b_ramp low 32 bits [S]   0xD4 nco_b_ramp high 16 bits [S]
 *
 * === HBG register map (offset from 0x40510000) ===
 * 0x00  control: b0/b1 pair enable, b2/b3 soft-start enable, b4 rearm (strobe)
 *       (a pair runs only with its enable, ppg master_enable, a polarity
 *       match and the gate drive armed by the watchdog; see below)
 * 0x04  status (RO): b0 fault_latched, b1/b2 pair killed, b3 wd_kill,
 *                    b4/b5 pair polarity mismatch (pair held off),
 *                    b6 fault_cfg invalid (both pairs held killed),
 *                    b7 fault input quiet (a rearm can release),
 *                    b8 gate drive not armed (no heartbeat since reset or
 *                    watchdog rearm, or wd_en clear)
 * 0x08  fault_cfg: b0 polarity, b2:1 pair mask, b11:4 glitch filter,
 *                  b15:12 fault pin (0-7 DIO_P, 8-15 DIO_N). Pin and
 *                  polarity must equal the profile's (0x0C b25:22, b26) and
 *                  the mask must include every wired pair, or both pairs are
 *                  held killed. Any write kills both pairs until a rearm,
 *                  which is refused until the input has been seen inactive
 *                  for filter + 1 samples. Read back from the register.
 *                  Reset value FAULT_CFG_RESET (build profile).
 * 0x0C  gate profile (RO, build time): b3:0 HO0 pin, b7:4 LO0 pin,
 *       b11:8 HO1 pin, b15:12 LO1 pin, b19:16 receiver active-low
 *       {lo1, ho1, lo0, ho0}, b21:20 pairs wired to gate pins, b25:22 fault
 *       input pin, b26 fault input active low, b27 gate partner pins reserved,
 *       b31 IIR filter absent (bench profile BENCH_NO_IIR)
 * 0x10 + p*0x20  pair{p}_cfg: b2:0 source channel, b3 inv_ho, b4 inv_lo;
 *       inv_* must equal the profile's receiver polarity (0x0C b19:16) or
 *       the pair is held off. Read back from the register.
 * 0x14 + p*0x20  pair{p}_dt_rise ((code+1)*8 ns)
 * 0x18 + p*0x20  pair{p}_dt_fall
 * 0x1C + p*0x20  pair{p}_min_pulse (cycles)
 * 0x20 + p*0x20  pair{p}_softstart_rate
 * (HBG timing registers take effect immediately; non-overlap is structural)
 *
 * Arming (PATCH_REVIEW2 finding 1): after configuration or reset both pairs
 * are held killed until (a) the watchdog is armed by a heartbeat with wd_en
 * set, and (b) an HBG rearm is accepted with the fault input quiet. Clearing
 * wd_en, or a watchdog rearm (which returns it to dormant), holds the pairs
 * off again until the next heartbeat.
 */

module red_pitaya_ppg #(
   // build-time gate profile (layout of HBG register 0x0C); red_pitaya_top
   // passes the same values to the E1 pin stage
   parameter [32-1:0] GATE_PROFILE    = 32'h0870_EFDC,
   // fault_cfg after reset: DIO1_P, filter 2, both pairs, active high
   parameter [16-1:0] FAULT_CFG_RESET = 16'h1026
)(
   // system signals
   input                 clk_i          ,  // clock
   input                 rstn_i         ,  // reset - active low
   // expansion connector inputs (taps for trigger and fault)
   input      [  8-1: 0] exp_p_dat_i    ,
   input      [  8-1: 0] exp_n_dat_i    ,
   // housekeeping's expansion data and direction (stock registers in
   // red_pitaya_hk): the pin mux makes the final choice against them
   input      [  8-1: 0] hk_p_dat_i     ,
   input      [  8-1: 0] hk_p_dir_i     ,  // 1: housekeeping drives the pin
   input      [  8-1: 0] hk_n_dat_i     ,
   input      [  8-1: 0] hk_n_dir_i     ,
   // expansion connector pin requests (combinational; registered once in the
   // top-level E1 pin stage): data, and 1 where the pin is to be driven (a
   // PPG code selects it, or housekeeping's direction bit)
   output     [  8-1: 0] ppg_p_dat_o    ,
   output     [  8-1: 0] ppg_p_sel_o    ,
   output     [  8-1: 0] ppg_n_dat_o    ,
   output     [  8-1: 0] ppg_n_sel_o    ,
   // HBG gate outputs to the E1 pin stage
   output     [  4-1: 0] gate_on_o      ,  // {lo1, ho1, lo0, ho0}: switch on-states
   output     [  2-1: 0] gate_kill_o    ,  // per pair: latched fault | watchdog
   // DSP sync register observation (REQ-P7)
   input      [  8-1: 0] dsp_sync_i     ,
   // burst-active to scope trigger fabric
   output                trig_scope_o   ,
   // System bus
   input      [ 32-1: 0] sys_addr       ,
   input      [ 32-1: 0] sys_wdata      ,
   input      [  4-1: 0] sys_sel        ,
   input                 sys_wen        ,
   input                 sys_ren        ,
   output reg [ 32-1: 0] sys_rdata      ,
   output reg            sys_err        ,
   output reg            sys_ack
);

localparam [32-1:0] ID_VALUE = 32'h50504701;  // "PPG", version 1

//---------------------------------------------------------------------------------
//  configuration registers (non-shadowed)

reg           sync_mode     ;
reg           trig_scope_en ;
reg           wd_en         ;
reg           master_en     ;
reg  [ 3-1:0] sync_source   ;
reg  [32-1:0] pinmux_p      ;
reg  [32-1:0] pinmux_n      ;
reg  [ 3-1:0] gate_a_cfg    ;  // b1:0 mode, b2 trig_src
reg  [ 3-1:0] gate_b_cfg    ;
reg  [24-1:0] gate_a_on     ;
reg  [24-1:0] gate_a_off    ;
reg  [24-1:0] gate_b_on     ;
reg  [24-1:0] gate_b_off    ;
reg  [32-1:0] wd_timeout    ;
reg  [ 5-1:0] pair_cfg   [0:1];  // b2:0 source, b3 inv_ho, b4 inv_lo
reg  [ 2-1:0] hbg_pair_en   ;
reg  [ 2-1:0] hbg_ss_en     ;
reg  [16-1:0] fault_cfg     ;  // b0 pol, b2:1 mask, b11:4 filter, b15:12 pin

//---------------------------------------------------------------------------------
//  shadow / active register pairs (committed atomically, REQ-P4)

reg  [32-1:0] sh_ftw_a  , a_ftw_a  ;
reg  [32-1:0] sh_ftw_b  , a_ftw_b  ;
reg  [48-1:0] sh_ramp_a , a_ramp_a ;
reg  [48-1:0] sh_ramp_b , a_ramp_b ;
reg  [ 5-1:0] sh_ch_cfg   [0:5], a_ch_cfg   [0:5];
reg  [16-1:0] sh_ch_phase [0:5], a_ch_phase [0:5];
reg  [12-1:0] sh_ch_duty  [0:5], a_ch_duty  [0:5];
// HBG timing registers are not shadowed: REQ-P4 mandates double buffering for
// frequency/phase/duty only, and the pair non-overlap is structural for any
// register value including mid-update (REQ-H3), so deadtime, minimum-pulse
// and soft-start writes take effect immediately
reg  [ 8-1:0] a_dt_rise  [0:1];
reg  [ 8-1:0] a_dt_fall  [0:1];
reg  [ 8-1:0] a_min_pulse[0:1];
reg  [16-1:0] a_ss_rate  [0:1];

//---------------------------------------------------------------------------------
//  bus input pipeline: the PS write-data/address nets span the whole (nearly
//  full) device; registering them once here turns the long cross-die routes
//  into a hop onto one compact register bank. Costs one bus cycle, which the
//  ack-waiting PS bridge absorbs.

//  Hold address and write data stable after the one-cycle request until
//  sys_ack. This example uses a single outstanding request. It includes
//  neither the processor bridge nor the original board timing constraints.

reg  [17-1:0] sysa_q;
reg  [32-1:0] sysw_q;
reg           wen_q ;
reg           ren_q ;
// the qualifying enables fan out to every register CE across the scattered
// module; let synthesis replicate them so each copy lands near its loads
(* max_fanout = 10 *) reg wen_q2;
(* max_fanout = 10 *) reg ren_q2;

always @(posedge clk_i)
if (rstn_i == 1'b0) begin
   sysa_q <= 17'd0;
   sysw_q <= 32'd0;
   wen_q  <=  1'b0;
   ren_q  <=  1'b0;
   wen_q2 <=  1'b0;
   ren_q2 <=  1'b0;
end else begin
   sysa_q <= sys_addr[16:0];
   sysw_q <= sys_wdata;
   wen_q  <= sys_wen;
   ren_q  <= sys_ren;
   wen_q2 <= wen_q;
   ren_q2 <= ren_q;
end

//---------------------------------------------------------------------------------
//  write strobes

wire ppg_wr  = wen_q2 & ~sysa_q[16];
wire hbg_wr  = wen_q2 &  sysa_q[16];

wire commit_stb    = ppg_wr & (sysa_q[7:0] == 8'h04) & sysw_q[0];
wire wd_rearm_stb  = ppg_wr & (sysa_q[7:0] == 8'h04) & sysw_q[4];
wire heartbeat_stb = ppg_wr & (sysa_q[7:0] == 8'h0C);
wire snapshot_stb  = ppg_wr & (sysa_q[7:0] == 8'h1C);
wire ga_arm_stb    = ppg_wr & (sysa_q[7:0] == 8'h3C) & sysw_q[0];
wire ga_trig_stb   = ppg_wr & (sysa_q[7:0] == 8'h3C) & sysw_q[1];
wire ga_abort_stb  = ppg_wr & (sysa_q[7:0] == 8'h3C) & sysw_q[2];
wire gb_arm_stb    = ppg_wr & (sysa_q[7:0] == 8'h4C) & sysw_q[0];
wire gb_trig_stb   = ppg_wr & (sysa_q[7:0] == 8'h4C) & sysw_q[1];
wire gb_abort_stb  = ppg_wr & (sysa_q[7:0] == 8'h4C) & sysw_q[2];
wire hbg_rearm_stb = hbg_wr & (sysa_q[7:0] == 8'h00) & sysw_q[4];
wire fault_cfg_wr  = hbg_wr & (sysa_q[7:0] == 8'h08);

//---------------------------------------------------------------------------------
//  register writes, defaults, atomic commit

integer k;

always @(posedge clk_i)
if (rstn_i == 1'b0) begin
   sync_mode     <=  1'b0;
   trig_scope_en <=  1'b0;
   wd_en         <=  1'b1;             // enabled but dormant until first heartbeat
   master_en     <=  1'b0;             // safe default: all channels off (REQ-P10)
   sync_source   <=  3'd5;             // IQ0
   pinmux_p      <= 32'd0;             // all pins under housekeeping control
   pinmux_n      <= 32'd0;
   gate_a_cfg    <=  3'd0;             // continuous
   gate_b_cfg    <=  3'd0;
   gate_a_on     <= 24'd1;
   gate_a_off    <= 24'd0;
   gate_b_on     <= 24'd1;
   gate_b_off    <= 24'd0;
   wd_timeout    <= 32'd125000000;     // 1 s
   hbg_pair_en   <=  2'b00;
   hbg_ss_en     <=  2'b00;
   fault_cfg     <= FAULT_CFG_RESET;   // default DIO1_P, filter 2, both pairs, active high
   pair_cfg[0]   <=  5'd0;             // source ch0, no inversion
   pair_cfg[1]   <=  5'd1;             // source ch1
   sh_ftw_a  <= 32'd0;  a_ftw_a  <= 32'd0;
   sh_ftw_b  <= 32'd0;  a_ftw_b  <= 32'd0;
   sh_ramp_a <= 48'd0;  a_ramp_a <= 48'd0;
   sh_ramp_b <= 48'd0;  a_ramp_b <= 48'd0;
   for (k=0; k<6; k=k+1) begin
      sh_ch_cfg  [k] <=  5'd0;     a_ch_cfg  [k] <=  5'd0;
      sh_ch_phase[k] <= 16'd0;     a_ch_phase[k] <= 16'd0;
      sh_ch_duty [k] <= 12'd0;     a_ch_duty [k] <= 12'd0;
   end
   for (k=0; k<2; k=k+1) begin
      a_dt_rise  [k] <=  8'd11;  // 96 ns (REQ-H2)
      a_dt_fall  [k] <=  8'd11;
      a_min_pulse[k] <=  8'd3;   // REQ-H4 default
      a_ss_rate  [k] <= 16'd0;
   end
end else begin
   if (ppg_wr) begin
      case (sysa_q[7:0])
         8'h04: begin
            sync_mode     <= sysw_q[1];
            trig_scope_en <= sysw_q[2];
            wd_en         <= sysw_q[3];
            master_en     <= sysw_q[8];
         end
         8'h10: sync_source <= sysw_q[ 3-1:0];
         8'h14: pinmux_p    <= sysw_q;
         8'h18: pinmux_n    <= sysw_q;
         8'h20: sh_ftw_a    <= sysw_q;
         8'h24: sh_ftw_b    <= sysw_q;
         8'h28: sh_ramp_a[31: 0] <= sysw_q;
         8'h2C: sh_ramp_a[47:32] <= sysw_q[16-1:0];
         8'hD0: sh_ramp_b[31: 0] <= sysw_q;
         8'hD4: sh_ramp_b[47:32] <= sysw_q[16-1:0];
         8'h30: gate_a_cfg  <= sysw_q[ 3-1:0];
         8'h34: gate_a_on   <= sysw_q[24-1:0];
         8'h38: gate_a_off  <= sysw_q[24-1:0];
         8'h40: gate_b_cfg  <= sysw_q[ 3-1:0];
         8'h44: gate_b_on   <= sysw_q[24-1:0];
         8'h48: gate_b_off  <= sysw_q[24-1:0];
         8'h50: wd_timeout  <= sysw_q;
         8'h60: sh_ch_cfg[0] <= sysw_q[5-1:0];
         8'h64: sh_ch_phase[0] <= sysw_q[16-1:0];
         8'h68: sh_ch_duty[0] <= sysw_q[12-1:0];
         8'h70: sh_ch_cfg[1] <= sysw_q[5-1:0];
         8'h74: sh_ch_phase[1] <= sysw_q[16-1:0];
         8'h78: sh_ch_duty[1] <= sysw_q[12-1:0];
         8'h80: sh_ch_cfg[2] <= sysw_q[5-1:0];
         8'h84: sh_ch_phase[2] <= sysw_q[16-1:0];
         8'h88: sh_ch_duty[2] <= sysw_q[12-1:0];
         8'h90: sh_ch_cfg[3] <= sysw_q[5-1:0];
         8'h94: sh_ch_phase[3] <= sysw_q[16-1:0];
         8'h98: sh_ch_duty[3] <= sysw_q[12-1:0];
         8'hA0: sh_ch_cfg[4] <= sysw_q[5-1:0];
         8'hA4: sh_ch_phase[4] <= sysw_q[16-1:0];
         8'hA8: sh_ch_duty[4] <= sysw_q[12-1:0];
         8'hB0: sh_ch_cfg[5] <= sysw_q[5-1:0];
         8'hB4: sh_ch_phase[5] <= sysw_q[16-1:0];
         8'hB8: sh_ch_duty[5] <= sysw_q[12-1:0];
         default: ;
      endcase
   end
   if (hbg_wr) begin
      case (sysa_q[7:0])
         8'h00: begin
            hbg_pair_en <= sysw_q[1:0];
            hbg_ss_en   <= sysw_q[3:2];
         end
         8'h08: fault_cfg      <= sysw_q[16-1:0];
         8'h10: pair_cfg[0]    <= sysw_q[ 5-1:0];
         8'h14: a_dt_rise[0]   <= sysw_q[ 8-1:0];
         8'h18: a_dt_fall[0]   <= sysw_q[ 8-1:0];
         8'h1C: a_min_pulse[0] <= sysw_q[ 8-1:0];
         8'h20: a_ss_rate[0]   <= sysw_q[16-1:0];
         8'h30: pair_cfg[1]    <= sysw_q[ 5-1:0];
         8'h34: a_dt_rise[1]   <= sysw_q[ 8-1:0];
         8'h38: a_dt_fall[1]   <= sysw_q[ 8-1:0];
         8'h3C: a_min_pulse[1] <= sysw_q[ 8-1:0];
         8'h40: a_ss_rate[1]   <= sysw_q[16-1:0];
         default: ;
      endcase
   end
   if (commit_stb) begin
      a_ftw_a  <= sh_ftw_a ;
      a_ftw_b  <= sh_ftw_b ;
      a_ramp_a <= sh_ramp_a;
      a_ramp_b <= sh_ramp_b;
      for (k=0; k<6; k=k+1) begin
         a_ch_cfg  [k] <= sh_ch_cfg  [k];
         a_ch_phase[k] <= sh_ch_phase[k];
         a_ch_duty [k] <= sh_ch_duty [k];
      end
   end
end

//---------------------------------------------------------------------------------
//  watchdog (REQ-P10)

wire wd_expired, wd_armed, wd_kill;

red_pitaya_ppg_wdog i_wdog (
   .clk_i       (clk_i        ),
   .rstn_i      (rstn_i       ),
   .en_i        (wd_en        ),
   .heartbeat_i (heartbeat_stb),
   .rearm_i     (wd_rearm_stb ),
   .timeout_i   (wd_timeout   ),
   .expired_o   (wd_expired   ),
   .armed_o     (wd_armed     ),
   .kill_o      (wd_kill      )
);

//---------------------------------------------------------------------------------
//  NCOs; en gated by the observed DSP sync register in sync_mode (REQ-P7)

// the selected DSP sync bit is registered once here: a single-flop landing
// point for the cross-die net, giving a constant one-cycle release skew of
// the PPG NCOs relative to the IQ NCO (documented; determinism preserved)
reg           nco_sync_q;

always @(posedge clk_i)
if (rstn_i == 1'b0)
   nco_sync_q <= 1'b1;
else
   nco_sync_q <= dsp_sync_i[sync_source];

wire          nco_en = sync_mode ? nco_sync_q : 1'b1;
wire [35-1:0] phase_a, phase_b;
wire [32-1:0] raw_phase_a, raw_phase_b;
wire          wrap_a, wrap_b;

red_pitaya_ppg_nco i_nco_a (
   .clk_i        (clk_i      ),
   .rstn_i       (rstn_i     ),
   .en_i         (nco_en     ),
   .ftw_i        (a_ftw_a    ),
   .ramp_i       (a_ramp_a   ),
   .phase_o      (phase_a    ),
   .raw_phase_o  (raw_phase_a),
   .wrap_o       (wrap_a     )
);

red_pitaya_ppg_nco i_nco_b (
   .clk_i        (clk_i      ),
   .rstn_i       (rstn_i     ),
   .en_i         (nco_en     ),
   .ftw_i        (a_ftw_b    ),
   .ramp_i       (a_ramp_b   ),
   .phase_o      (phase_b    ),
   .raw_phase_o  (raw_phase_b),
   .wrap_o       (wrap_b     )
);

//---------------------------------------------------------------------------------
//  burst gate engines; external trigger from DIO0_P (2FF synchronized)

reg  [2-1:0] ext_trig_ff;
always @(posedge clk_i)
if (rstn_i == 1'b0) ext_trig_ff <= 2'b00;
else                ext_trig_ff <= {ext_trig_ff[0], exp_p_dat_i[0]};

wire gate_a, gate_b, active_a, active_b, armed_a, armed_b;

red_pitaya_ppg_gate i_gate_a (
   .clk_i        (clk_i          ),
   .rstn_i       (rstn_i         ),
   .wrap_i       (wrap_a         ),
   .mode_i       (gate_a_cfg[1:0]),
   .trig_src_i   (gate_a_cfg[2]  ),
   .ext_trig_i   (ext_trig_ff[1] ),
   .on_cycles_i  (gate_a_on      ),
   .off_cycles_i (gate_a_off     ),
   .arm_i        (ga_arm_stb     ),
   .sw_trig_i    (ga_trig_stb    ),
   .abort_i      (ga_abort_stb   ),
   .gate_o       (gate_a         ),
   .active_o     (active_a       ),
   .armed_o      (armed_a        )
);

red_pitaya_ppg_gate i_gate_b (
   .clk_i        (clk_i          ),
   .rstn_i       (rstn_i         ),
   .wrap_i       (wrap_b         ),
   .mode_i       (gate_b_cfg[1:0]),
   .trig_src_i   (gate_b_cfg[2]  ),
   .ext_trig_i   (ext_trig_ff[1] ),
   .on_cycles_i  (gate_b_on      ),
   .off_cycles_i (gate_b_off     ),
   .arm_i        (gb_arm_stb     ),
   .sw_trig_i    (gb_trig_stb    ),
   .abort_i      (gb_abort_stb   ),
   .gate_o       (gate_b         ),
   .active_o     (active_b       ),
   .armed_o      (armed_b        )
);

assign trig_scope_o = trig_scope_en & (active_a | active_b);

//---------------------------------------------------------------------------------
//  output channels

wire [6-1:0] ch_out;
wire [6-1:0] ch_hbg;   // the same channel outputs, from the copies kept for the HBG

genvar g;
generate
for (g=0; g<6; g=g+1) begin : channels
   red_pitaya_ppg_ch i_ch (
      .clk_i          (clk_i                                        ),
      .rstn_i         (rstn_i                                       ),
      .phase_i        (a_ch_cfg[g][0] ? phase_b : phase_a           ),
      .gate_i         (a_ch_cfg[g][0] ? gate_b  : gate_a            ),
      .phase_offset_i (a_ch_phase[g]                                ),
      .duty_i         (a_ch_duty[g]                                 ),
      .div_log2_i     (a_ch_cfg[g][2:1]                             ),
      .invert_i       (a_ch_cfg[g][3]                               ),
      .enable_i       (a_ch_cfg[g][4] & master_en                   ),
      .kill_i         (wd_kill                                      ),
      .out_o          (ch_out[g]                                    ),
      .out_hbg_o      (ch_hbg[g]                                    )
   );
end
endgenerate

//---------------------------------------------------------------------------------
//  HBG

wire        fault_latched;
wire [2-1:0] hbg_killed;
wire        ho0, lo0, ho1, lo1;

// a pair runs only while enabled, with the PPG master enable on (so master
// disable is a safe state for the gates as well), and with its polarity bits
// equal to the receiver polarity the gate profile was built for
wire [4-1:0] gate_active_low = GATE_PROFILE[19:16];  // {lo1, ho1, lo0, ho0}
wire [2-1:0] pol_ok = {(pair_cfg[1][4:3] == gate_active_low[3:2]),
                       (pair_cfg[0][4:3] == gate_active_low[1:0])};
// gate drive is admitted only while the watchdog guards it: armed by a
// heartbeat since the last reset or watchdog rearm, and enabled
wire         drive_armed = wd_armed & wd_en;
wire [2-1:0] pair_run = hbg_pair_en & {2{master_en & drive_armed}} & pol_ok;
wire         fault_cfg_invalid, fault_quiet;

red_pitaya_hbg #(
   .FAULT_PIN       (FAULT_CFG_RESET[15:12]    ),
   .FAULT_POL       (FAULT_CFG_RESET[0]        ),
   .PAIR_WIRED      (GATE_PROFILE[21:20]       )
) i_hbg (
   .clk_i           (clk_i                     ),
   .rstn_i          (rstn_i                    ),
   .ch_i            (ch_hbg                    ),
   .exp_in_i        ({exp_n_dat_i, exp_p_dat_i}),
   .wd_kill_i       (wd_kill                   ),
   .fault_pol_i     (fault_cfg[0]              ),
   .fault_mask_i    (fault_cfg[2:1]            ),
   .fault_filter_i  (fault_cfg[11:4]           ),
   .fault_pin_i     (fault_cfg[15:12]          ),
   .fault_cfg_wr_i  (fault_cfg_wr              ),
   .rearm_i         (hbg_rearm_stb             ),
   .pair_en_i       (pair_run                  ),
   .softstart_en_i  (hbg_ss_en                 ),
   .src0_i          (pair_cfg[0][2:0]          ),
   .src1_i          (pair_cfg[1][2:0]          ),
   .dt_rise0_i      (a_dt_rise[0]              ),
   .dt_fall0_i      (a_dt_fall[0]              ),
   .dt_rise1_i      (a_dt_rise[1]              ),
   .dt_fall1_i      (a_dt_fall[1]              ),
   .min_pulse0_i    (a_min_pulse[0]            ),
   .min_pulse1_i    (a_min_pulse[1]            ),
   .ss_rate0_i      (a_ss_rate[0]              ),
   .ss_rate1_i      (a_ss_rate[1]              ),
   .fault_latched_o (fault_latched             ),
   .killed_o        (hbg_killed                ),
   .cfg_invalid_o   (fault_cfg_invalid         ),
   .quiet_o         (fault_quiet               ),
   .ho0_o           (ho0                       ),
   .lo0_o           (lo0                       ),
   .ho1_o           (ho1                       ),
   .lo1_o           (lo1                       )
);

assign gate_on_o   = {lo1, ho1, lo0, ho0};
assign gate_kill_o = hbg_killed;

//---------------------------------------------------------------------------------
//  snapshot: NCO phases + free-running cycle counter latched together (REQ-P7)

(* use_dsp = "yes" *) reg [48-1:0] cycle_cnt;  // 48 bit = 26 days at 125 MHz, DSP-mapped
reg [32-1:0] snap_phase_a, snap_phase_b;
reg [48-1:0] snap_cycles;

always @(posedge clk_i)
if (rstn_i == 1'b0) begin
   cycle_cnt    <= 48'd0;
   snap_phase_a <= 32'd0;
   snap_phase_b <= 32'd0;
   snap_cycles  <= 48'd0;
end else begin
   cycle_cnt <= cycle_cnt + 48'd1;
   if (snapshot_stb) begin
      snap_phase_a <= raw_phase_a;
      snap_phase_b <= raw_phase_b;
      snap_cycles  <= cycle_cnt;
   end
end

//---------------------------------------------------------------------------------
//  pin mux request, including the choice against housekeeping. The single
//  pin register is in the separate red_pitaya_e1_pins stage.
//  The HBG outputs are not in this mux (gate_on_o above).

red_pitaya_ppg_pinmux i_pinmux (
   .pinmux_p_i  (pinmux_p ),
   .pinmux_n_i  (pinmux_n ),
   .ch_i        (ch_out   ),
   .active_a_i  (active_a ),
   .active_b_i  (active_b ),
   .wd_kill_i   (wd_kill  ),
   .hk_p_dat_i  (hk_p_dat_i),
   .hk_p_dir_i  (hk_p_dir_i),
   .hk_n_dat_i  (hk_n_dat_i),
   .hk_n_dir_i  (hk_n_dir_i),
   .p_dat_o     (ppg_p_dat_o),
   .p_sel_o     (ppg_p_sel_o),
   .n_dat_o     (ppg_n_dat_o),
   .n_sel_o     (ppg_n_sel_o)
);

//---------------------------------------------------------------------------------
//  register readback mirror: every bus write is stored (strobe bits masked)
//  in a block RAM addressed by {bank, addr[7:2]}, and reads of RW registers
//  return the mirrored word - this replaces a ~45-entry 32-bit readback
//  multiplexer (LUT budget on the near-full xc7z010). Live registers (ID,
//  control, status, snapshots) keep a small direct mux. Mirror reads take one
//  extra cycle; the PS bus bridge waits for sys_ack, so this is transparent.

(* ram_style = "block" *) reg [32-1:0] mirror [0:127];
reg  [32-1:0] mirror_dout;
reg           ren_d;

wire [ 7-1:0] mirror_idx = {sysa_q[16], sysa_q[7:2]};

// strobe bits and pure-strobe registers must not persist in the mirror
reg  [32-1:0] mirror_wdata;
always @(*) begin
   mirror_wdata = sysw_q;
   if (~sysa_q[16] & (sysa_q[7:0] == 8'h04))
      mirror_wdata = sysw_q & ~32'h00000011;   // ppg control: commit, wd_rearm
   if ( sysa_q[16] & (sysa_q[7:0] == 8'h00))
      mirror_wdata = sysw_q & ~32'h00000010;   // hbg control: rearm
   if (~sysa_q[16] & ((sysa_q[7:0] == 8'h0C) | (sysa_q[7:0] == 8'h1C) |
                        (sysa_q[7:0] == 8'h3C) | (sysa_q[7:0] == 8'h4C)))
      mirror_wdata = 32'd0;                       // heartbeat, snapshot, gate commands
end

// reset defaults of the mirrored registers (must match the register resets).
// The mirror has no reset: after a fabric reset it still returns the last
// value written. The pin mux words, fault_cfg and pair_cfg are therefore
// read back from the registers themselves (bus read below), so software sees
// the active value of everything that decides what a pin does.
integer mi;
initial begin
   for (mi = 0; mi < 128; mi = mi + 1)
      mirror[mi] = 32'd0;
   mirror[7'h04] = 32'd5;           // 0x10 sync_source
   mirror[7'h0D] = 32'd1;           // 0x34 gate_a_on_cycles
   mirror[7'h11] = 32'd1;           // 0x44 gate_b_on_cycles
   mirror[7'h14] = 32'd125000000;   // 0x50 wd_timeout
   mirror[7'h45] = 32'd11;          // hbg 0x14 pair0 dt_rise (96 ns)
   mirror[7'h46] = 32'd11;          // hbg 0x18 pair0 dt_fall
   mirror[7'h47] = 32'd3;           // hbg 0x1C pair0 min_pulse
   mirror[7'h4D] = 32'd11;          // hbg 0x34 pair1 dt_rise
   mirror[7'h4E] = 32'd11;          // hbg 0x38 pair1 dt_fall
   mirror[7'h4F] = 32'd3;           // hbg 0x3C pair1 min_pulse
end

always @(posedge clk_i) begin
   if (wen_q2)
      mirror[mirror_idx] <= mirror_wdata;
   mirror_dout <= mirror[mirror_idx];
end

//---------------------------------------------------------------------------------
//  bus read

wire sys_en = wen_q2 | ren_q2;

always @(posedge clk_i)
if (rstn_i == 1'b0) begin
   sys_err <= 1'b0;
   sys_ack <= 1'b0;
   ren_d   <= 1'b0;
end else begin
   sys_err <= 1'b0;
   ren_d   <= ren_q2;

   casez ({sysa_q[16], sysa_q[7:0]})
      {1'b0, 8'h00}: begin sys_ack <= sys_en; sys_rdata <= ID_VALUE; end
      {1'b0, 8'h04}: begin sys_ack <= sys_en; sys_rdata <= {23'd0, master_en, 4'd0, wd_en, trig_scope_en, sync_mode, 1'b0}; end
      {1'b0, 8'h08}: begin sys_ack <= sys_en; sys_rdata <= {25'd0, drive_armed, wd_armed, armed_b, armed_a, active_b, active_a, wd_expired}; end
      {1'b0, 8'h14}: begin sys_ack <= sys_en; sys_rdata <= pinmux_p; end
      {1'b0, 8'h18}: begin sys_ack <= sys_en; sys_rdata <= pinmux_n; end
      {1'b0, 8'hC0}: begin sys_ack <= sys_en; sys_rdata <= snap_phase_a; end
      {1'b0, 8'hC4}: begin sys_ack <= sys_en; sys_rdata <= snap_phase_b; end
      {1'b0, 8'hC8}: begin sys_ack <= sys_en; sys_rdata <= snap_cycles[31:0]; end
      {1'b0, 8'hCC}: begin sys_ack <= sys_en; sys_rdata <= {16'd0, snap_cycles[47:32]}; end
      {1'b1, 8'h00}: begin sys_ack <= sys_en; sys_rdata <= {28'd0, hbg_ss_en, hbg_pair_en}; end
      {1'b1, 8'h04}: begin sys_ack <= sys_en; sys_rdata <= {23'd0, ~drive_armed, fault_quiet, fault_cfg_invalid, ~pol_ok, wd_kill, hbg_killed, fault_latched}; end
      {1'b1, 8'h08}: begin sys_ack <= sys_en; sys_rdata <= {16'd0, fault_cfg}; end
      {1'b1, 8'h0C}: begin sys_ack <= sys_en; sys_rdata <= GATE_PROFILE; end
      {1'b1, 8'h10}: begin sys_ack <= sys_en; sys_rdata <= {27'd0, pair_cfg[0]}; end
      {1'b1, 8'h30}: begin sys_ack <= sys_en; sys_rdata <= {27'd0, pair_cfg[1]}; end
      default:          begin sys_ack <= wen_q2 | ren_d; sys_rdata <= mirror_dout; end
   endcase
end

endmodule
