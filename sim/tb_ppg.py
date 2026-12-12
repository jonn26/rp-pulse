"""cocotb testbench for red_pitaya_ppg (PPG + HBG behind the block-5 bus port).

Covers register access, NCO frequency/duty/phase/divider behavior, atomic
commit (REQ-P4), burst gating (REQ-P6, V5), watchdog (REQ-P10, V4), sync/
snapshot phase coherence (REQ-P7), and the HBG bus path including deadtime and
fault kill (REQ-H2/H5).

This standalone runner observes gate_on_o before the separate pin stage.
"""

import cocotb
from cocotb.triggers import RisingEdge

from bus import SysBus
from tbutil import start_clock, reset, sample, edges, bit

# PPG register offsets (block-local)
R_ID       = 0x0000
R_CTRL     = 0x0004
R_STATUS   = 0x0008
R_HEART    = 0x000C
R_SYNCSRC  = 0x0010
R_PINMUX_P = 0x0014
R_PINMUX_N = 0x0018
R_SNAP     = 0x001C
R_FTW_A    = 0x0020
R_FTW_B    = 0x0024
R_RAMPA_LO = 0x0028
R_RAMPA_HI = 0x002C
R_RAMPB_LO = 0x00D0
R_RAMPB_HI = 0x00D4
R_GA_CFG   = 0x0030
R_GA_ON    = 0x0034
R_GA_OFF   = 0x0038
R_GA_CMD   = 0x003C
R_WDTIME   = 0x0050
R_SNAP_A   = 0x00C0
R_SNAP_B   = 0x00C4
R_SNAP_CL  = 0x00C8
R_SNAP_CH  = 0x00CC

# HBG register offsets
H_CTRL     = 0x10000
H_STATUS   = 0x10004
H_FAULT    = 0x10008
H_PROFILE  = 0x1000C
H_P0_CFG   = 0x10010
H_P0_DTR   = 0x10014
H_P0_DTF   = 0x10018
H_P0_MINP  = 0x1001C

def r_ch_cfg(i):   return 0x0060 + i * 0x10
def r_ch_phase(i): return 0x0064 + i * 0x10
def r_ch_duty(i):  return 0x0068 + i * 0x10


# Profile reported by the standalone pulse core.
PPG_DEFAULT_PROFILE = 0x0870EFDC


def gate_levels(dut):
    """Read the two complementary pairs at the output registers."""
    g = int(dut.gate_on_o.value)
    return (g & 1, (g >> 1) & 1, (g >> 2) & 1, (g >> 3) & 1)


def ctrl_word(commit=False, sync_mode=False, trig_scope=False, wd_en=True,
              wd_rearm=False, master_en=True):
    return (int(commit) | (int(sync_mode) << 1) | (int(trig_scope) << 2) |
            (int(wd_en) << 3) | (int(wd_rearm) << 4) | (int(master_en) << 8))


async def init(dut):
    await start_clock(dut)
    dut.exp_p_dat_i.value = 0
    dut.exp_n_dat_i.value = 0
    dut.dsp_sync_i.value = 0xFF  # DSP reset default: all modules on
    for name in ("hk_p_dat_i", "hk_p_dir_i", "hk_n_dat_i", "hk_n_dir_i"):
        getattr(dut, name).value = 0
    bus = SysBus(dut)            # drive bus inputs before releasing reset
    await reset(dut)
    return bus


async def setup_channel(bus, ch, ftw, duty=0x800, phase=0, div=0, nco_b=False,
                        invert=False, pin=None, commit=True):
    """Program one channel and optionally map it to a DIO P pin."""
    await bus.write(R_FTW_B if nco_b else R_FTW_A, ftw)
    cfg = int(nco_b) | (div << 1) | (int(invert) << 3) | (1 << 4)
    await bus.write(r_ch_cfg(ch), cfg)
    await bus.write(r_ch_phase(ch), phase)
    await bus.write(r_ch_duty(ch), duty)
    if pin is not None:
        # 4 bits per pin, code = channel + 1
        pm = await bus.read(R_PINMUX_P)
        pm = (pm & ~(0xF << (pin * 4))) | ((ch + 1) << (pin * 4))
        await bus.write(R_PINMUX_P, pm)
    await bus.write(R_CTRL, ctrl_word(commit=commit))


@cocotb.test()
async def test_id_and_defaults(dut):
    bus = await init(dut)
    assert await bus.read(R_ID) == 0x50504701
    # watchdog enabled (dormant), master off
    ctrl = await bus.read(R_CTRL)
    assert bit(ctrl, 3) == 1 and bit(ctrl, 8) == 0
    # HBG deadtime defaults: code 11 = 96 ns
    assert await bus.read(H_P0_DTR) == 11
    assert await bus.read(H_P0_DTF) == 11
    assert await bus.read(H_P0_MINP) == 3
    # fault config default: pin 1, filter 2, both pairs, active high
    assert await bus.read(H_FAULT) == 0x1026
    # gate profile of the build (read-only)
    assert await bus.read(H_PROFILE) == PPG_DEFAULT_PROFILE
    # gate drive not armed (no heartbeat yet), both pairs killed from reset
    # until a rearm, the configuration valid, the fault input quiet
    status = await bus.read(H_STATUS)
    assert status & 0x1C7 == 0x186, hex(status)
    # pin mux words read from the registers: all pins housekeeping
    assert await bus.read(R_PINMUX_P) == 0
    assert await bus.read(R_PINMUX_N) == 0
    # The standalone core requests no pins at reset.
    assert int(dut.ppg_p_sel_o.value) == 0
    assert int(dut.ppg_n_sel_o.value) == 0
    assert int(dut.ppg_n_dat_o.value) == 0
    assert gate_levels(dut) == (0, 0, 0, 0)


@cocotb.test()
async def test_register_readback(dut):
    bus = await init(dut)
    for addr, value, mask in [
        (R_FTW_A, 0x12345678, 0xFFFFFFFF),
        (R_FTW_B, 0xDEADBEEF, 0xFFFFFFFF),
        (R_RAMPA_LO, 0x0BAD_CAFE, 0xFFFFFFFF),
        (R_RAMPA_HI, 0x8765, 0xFFFF),
        (R_RAMPB_LO, 0x1357_9BDF, 0xFFFFFFFF),
        (R_RAMPB_HI, 0x0F0F, 0xFFFF),
        (r_ch_phase(3), 0x4321, 0xFFFF),
        (r_ch_duty(5), 0xABC, 0xFFF),
        (r_ch_cfg(0), 0x1F, 0x1F),
        (R_GA_ON, 1000, 0xFFFFFFFF),
        (R_WDTIME, 250, 0xFFFFFFFF),
        (R_PINMUX_P, 0x87654321, 0xFFFFFFFF),
        (H_P0_DTR, 0x37, 0xFF),
    ]:
        await bus.write(addr, value)
        assert await bus.read(addr) == (value & mask), hex(addr)


@cocotb.test()
async def test_frequency_and_duty(dut):
    """Period 64 cycles, duty 25 % -> 16 cycles high, exactly."""
    bus = await init(dut)
    period = 64
    await setup_channel(bus, 0, 2**32 // period, duty=0x400, pin=2)
    trace = []
    await sample(dut, period * 8, lambda c: trace.append(bit(dut.ppg_p_dat_o.value, 2)))
    rises = edges(trace)[2:]          # steady state: skip start-up transient
    assert len(rises) >= 3
    periods = [b - a for a, b in zip(rises, rises[1:])]
    assert all(p == period for p in periods), periods
    falls = [f for f in edges(trace, rising=False) if f > rises[0]]
    assert falls[0] - rises[0] == period // 4


@cocotb.test()
async def test_phase_offset(dut):
    """90 deg offset = period/4 earlier rising edge (offset is added to phase)."""
    bus = await init(dut)
    period = 64
    ftw = 2**32 // period
    await setup_channel(bus, 0, ftw, duty=0x800, phase=0x0000, pin=2, commit=False)
    await setup_channel(bus, 1, ftw, duty=0x800, phase=0x4000, pin=3, commit=True)
    t0, t1 = [], []
    def grab(_):
        t0.append(bit(dut.ppg_p_dat_o.value, 2))
        t1.append(bit(dut.ppg_p_dat_o.value, 3))
    await sample(dut, period * 6, grab)
    r0, r1 = edges(t0)[2], None
    # rising edge of ch1 nearest after r0 - period
    r1 = min(edges(t1), key=lambda r: abs((r - (r0 - period // 4))))
    assert (r0 - r1) % period == period // 4, (r0, r1)


@cocotb.test()
async def test_divider_phase_relation(dut):
    """ch1 divided by 2: double period; both keep a fixed edge relation."""
    bus = await init(dut)
    period = 64
    ftw = 2**32 // period
    await setup_channel(bus, 0, ftw, duty=0x800, pin=2, commit=False)
    await setup_channel(bus, 1, ftw, duty=0x800, div=1, pin=3, commit=True)
    t0, t1 = [], []
    def grab(_):
        t0.append(bit(dut.ppg_p_dat_o.value, 2))
        t1.append(bit(dut.ppg_p_dat_o.value, 3))
    await sample(dut, period * 12, grab)
    r1s = edges(t1)[1:]               # steady state: skip start-up transient
    p1 = [b - a for a, b in zip(r1s, r1s[1:])]
    assert all(p == 2 * period for p in p1), p1
    # every second ch0 rising edge coincides with a ch1 rising edge
    r0 = edges(t0)
    assert all(any(rr == r for rr in r0) for r in r1s), (r0, r1s)


@cocotb.test()
async def test_atomic_commit(dut):
    """Shadow writes have no effect until the commit strobe (REQ-P4)."""
    bus = await init(dut)
    period = 64
    await setup_channel(bus, 0, 2**32 // period, duty=0x800, pin=2)
    for _ in range(3 * period):          # let the output reach steady state
        await RisingEdge(dut.clk_i)
    # rewrite everything without commit
    await bus.write(R_FTW_A, 2**32 // 32)
    await bus.write(r_ch_duty(0), 0x400)
    await bus.write(r_ch_phase(0), 0x8000)
    # shadow readback shows the new value already
    assert await bus.read(R_FTW_A) == 2**32 // 32
    trace = []
    await sample(dut, period * 6, lambda c: trace.append(bit(dut.ppg_p_dat_o.value, 2)))
    rises = edges(trace)
    assert all(b - a == period for a, b in zip(rises, rises[1:])), "changed before commit"
    # commit: new period takes effect
    await bus.write(R_CTRL, ctrl_word(commit=True))
    for _ in range(2 * period):
        await RisingEdge(dut.clk_i)
    trace = []
    await sample(dut, 32 * 8, lambda c: trace.append(bit(dut.ppg_p_dat_o.value, 2)))
    rises = edges(trace)[1:]
    assert all(b - a == 32 for a, b in zip(rises, rises[1:])), edges(trace)


@cocotb.test()
async def test_single_shot_burst(dut):
    """Single-shot burst of N cycles contains exactly N output pulses (V5)."""
    bus = await init(dut)
    period = 64
    n = 10
    await setup_channel(bus, 0, 2**32 // period, duty=0x800, pin=2)
    await bus.write(R_GA_CFG, 0x2)      # single-shot, software trigger
    await bus.write(R_GA_ON, n)
    # burst-active on pin 3 (code 7)
    pm = await bus.read(R_PINMUX_P)
    await bus.write(R_PINMUX_P, pm | (7 << 12))
    # switching out of continuous mode: channel gate drops at its next wrap
    for _ in range(3 * period):
        await RisingEdge(dut.clk_i)
    await bus.write(R_GA_CMD, 0x1)      # arm
    await bus.write(R_GA_CMD, 0x2)      # software trigger
    trace, act = [], []
    def grab(_):
        trace.append(bit(dut.ppg_p_dat_o.value, 2))
        act.append(bit(dut.ppg_p_dat_o.value, 3))
    await sample(dut, period * (n + 6), grab)
    assert len(edges(trace)) == n, f"expected {n} pulses, got {len(edges(trace))}"
    assert len(edges(act)) == 1 and len(edges(act, rising=False)) == 1
    # engine returned to idle: no further pulses without re-arm
    trace2 = []
    await sample(dut, period * 4, lambda c: trace2.append(bit(dut.ppg_p_dat_o.value, 2)))
    assert len(edges(trace2)) == 0


@cocotb.test()
async def test_repeat_gate(dut):
    """Repeating N-on/M-off gate produces N pulses per N+M periods (REQ-P6)."""
    bus = await init(dut)
    period = 64
    await setup_channel(bus, 0, 2**32 // period, duty=0x800, pin=2)
    await bus.write(R_GA_CFG, 0x1)      # repeat mode
    await bus.write(R_GA_ON, 3)
    await bus.write(R_GA_OFF, 2)
    for _ in range(3 * period):
        await RisingEdge(dut.clk_i)
    await bus.write(R_GA_CMD, 0x1)      # arm
    trace = []
    await sample(dut, period * 26, lambda c: trace.append(bit(dut.ppg_p_dat_o.value, 2)))
    # bursts of 3 rising edges separated by 2 idle periods
    rises = edges(trace)[3:]            # steady state: from the second burst on
    assert len(rises) >= 9
    gaps = [b - a for a, b in zip(rises, rises[1:])]
    assert set(gaps) == {period, 3 * period}, gaps


@cocotb.test()
async def test_watchdog(dut):
    """Missing heartbeat forces outputs low and latches; rearm required (V4)."""
    bus = await init(dut)
    period = 64
    await setup_channel(bus, 0, 2**32 // period, duty=0x800, pin=2)
    await bus.write(R_WDTIME, 300)
    await bus.write(R_HEART, 1)         # arm the watchdog
    # alive: pulses present while heartbeats keep coming
    trace = []
    await sample(dut, 200, lambda c: trace.append(bit(dut.ppg_p_dat_o.value, 2)))
    assert len(edges(trace)) > 0
    await bus.write(R_HEART, 1)
    # starve the heartbeat
    for _ in range(400):
        await RisingEdge(dut.clk_i)
    status = await bus.read(R_STATUS)
    assert bit(status, 0) == 1, "watchdog should have expired"
    trace = []
    await sample(dut, 3 * period, lambda c: trace.append(bit(dut.ppg_p_dat_o.value, 2)))
    assert not any(trace), "outputs must be low after watchdog expiry"
    # heartbeat alone must NOT clear the latch
    await bus.write(R_HEART, 1)
    assert bit(await bus.read(R_STATUS), 0) == 1
    # rearm clears
    await bus.write(R_CTRL, ctrl_word(wd_rearm=True))
    assert bit(await bus.read(R_STATUS), 0) == 0
    trace = []
    await sample(dut, 3 * period, lambda c: trace.append(bit(dut.ppg_p_dat_o.value, 2)))
    assert len(edges(trace)) > 0, "outputs should resume after rearm"


@cocotb.test()
async def test_sync_and_snapshot(dut):
    """sync_mode holds phase at zero until the observed DSP sync bit rises;
    snapshots relate phase and cycle counter exactly (REQ-P7)."""
    bus = await init(dut)
    ftw = 0x01234567
    dut.dsp_sync_i.value = 0xFF & ~(1 << 5)   # IQ0 sync bit low
    await bus.write(R_FTW_A, ftw)
    await bus.write(R_CTRL, ctrl_word(commit=True, sync_mode=True))
    await bus.write(R_SYNCSRC, 5)
    for _ in range(50):
        await RisingEdge(dut.clk_i)
    await bus.write(R_SNAP, 1)
    assert await bus.read(R_SNAP_A) == 0, "NCO must be held at zero"
    # release sync: NCO starts
    dut.dsp_sync_i.value = 0xFF
    for _ in range(20):
        await RisingEdge(dut.clk_i)
    await bus.write(R_SNAP, 1)
    p1 = await bus.read(R_SNAP_A)
    c1 = await bus.read(R_SNAP_CL) | (await bus.read(R_SNAP_CH) << 32)
    assert p1 != 0
    for _ in range(137):
        await RisingEdge(dut.clk_i)
    await bus.write(R_SNAP, 1)
    p2 = await bus.read(R_SNAP_A)
    c2 = await bus.read(R_SNAP_CL) | (await bus.read(R_SNAP_CH) << 32)
    dc = c2 - c1
    assert dc > 0
    assert (p2 - p1) % 2**32 == (ftw * dc) % 2**32, "phase must advance by ftw per cycle"


@cocotb.test()
async def test_hbg_deadtime_and_fault(dut):
    """HBG pair through the bus: complementary outputs with default deadtime,
    fault kill + latch + rearm (REQ-H2, REQ-H5)."""
    bus = await init(dut)
    period = 200
    await setup_channel(bus, 0, 2**32 // period, duty=0x800)
    # Gate drive needs the watchdog armed (heartbeat) and an accepted rearm
    # (PATCH_REVIEW2 finding 1): without them the pair stays off.
    await bus.write(H_CTRL, 0x1)        # enable pair 0, not armed
    for _ in range(60):
        await RisingEdge(dut.clk_i)
    assert gate_levels(dut)[:2] == (0, 0)
    await bus.write(R_HEART, 1)
    await bus.write(H_CTRL, 0x1 | 0x10) # rearm + enable pair 0
    # readback layout must match the write layout: b1:0 pair_en, b3:2 ss_en
    # (caught on hardware: the readback was shifted one bit left)
    assert await bus.read(H_CTRL) == 0x1
    await bus.write(H_CTRL, 0x5)        # + soft-start pair 0
    assert await bus.read(H_CTRL) == 0x5
    await bus.write(H_CTRL, 0x1)
    ho, lo = [], []
    def grab(_):
        g = gate_levels(dut)
        ho.append(g[0])
        lo.append(g[1])
    await sample(dut, period * 6, grab)
    assert not any(h and l for h, l in zip(ho, lo)), "HO and LO overlap"
    assert edges(ho) and edges(lo), "both sides must switch"
    # deadtime: gap between LO fall and next HO rise == code 11 + 1 = 12 cycles
    gaps = []
    for f in edges(lo, rising=False):
        nxt = [r for r in edges(ho) if r >= f]
        if nxt:
            gaps.append(nxt[0] - f)
    assert gaps and all(g == 12 for g in gaps), gaps
    # fault: default pin DIO1_P, active high, filter 2
    dut.exp_p_dat_i.value = 0x02
    for _ in range(12):
        await RisingEdge(dut.clk_i)
    status = await bus.read(H_STATUS)
    assert bit(status, 0) == 1, "fault must latch"
    ho2, lo2 = [], []
    await sample(dut, period * 3, lambda c: (ho2.append(gate_levels(dut)[0]),
                                             lo2.append(gate_levels(dut)[1])))
    assert not any(ho2) and not any(lo2), "outputs must be killed after fault"
    # clearing fault input alone does not resume
    dut.exp_p_dat_i.value = 0
    for _ in range(20):
        await RisingEdge(dut.clk_i)
    assert bit(await bus.read(H_STATUS), 0) == 1
    # rearm resumes switching
    await bus.write(H_CTRL, 0x1 | 0x10)
    assert bit(await bus.read(H_STATUS), 0) == 0
    ho3 = []
    await sample(dut, period * 4, lambda c: ho3.append(gate_levels(dut)[0]))
    assert edges(ho3), "HO should resume after rearm"
