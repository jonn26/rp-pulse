"""cocotb testbench for red_pitaya_hbg_pair.

Exercises non-overlap under randomized register changes (REQ-H3),
deadtime accuracy (REQ-H2),
minimum-pulse suppression (REQ-H4), kill latency (REQ-H5) and the soft-start
ramp (REQ-H7).
"""

import random

import cocotb
from cocotb.triggers import FallingEdge, RisingEdge

from tbutil import start_clock, reset, sample, edges


async def init(dut, dt_rise=11, dt_fall=11, min_pulse=0, ss_en=0, ss_rate=0):
    await start_clock(dut)
    dut.src_i.value = 0
    dut.enable_i.value = 0
    dut.kill_i.value = 0
    dut.dt_rise_i.value = dt_rise
    dut.dt_fall_i.value = dt_fall
    dut.min_pulse_i.value = min_pulse
    dut.softstart_en_i.value = ss_en
    dut.softstart_rate_i.value = ss_rate
    await reset(dut)
    dut.enable_i.value = 1


async def drive_square(dut, half_period):
    while True:
        dut.src_i.value = 1
        for _ in range(half_period):
            await RisingEdge(dut.clk_i)
        dut.src_i.value = 0
        for _ in range(half_period):
            await RisingEdge(dut.clk_i)


@cocotb.test()
async def test_deadtime_codes(dut):
    """Measured both-off gap equals (code + 1) cycles for a range of codes."""
    for code in [0, 2, 11, 49, 255]:
        await init(dut, dt_rise=code, dt_fall=code, min_pulse=3)
        drv = cocotb.start_soon(drive_square(dut, 300))
        ho, lo = [], []
        await sample(dut, 300 * 8, lambda c: (ho.append(int(dut.ho_o.value)),
                                              lo.append(int(dut.lo_o.value))))
        drv.cancel()
        assert not any(h and l for h, l in zip(ho, lo))
        gaps_rise = []
        for f in edges(lo, rising=False):
            nxt = [r for r in edges(ho) if r >= f]
            if nxt:
                gaps_rise.append(nxt[0] - f)
        gaps_fall = []
        for f in edges(ho, rising=False):
            nxt = [r for r in edges(lo) if r >= f]
            if nxt:
                gaps_fall.append(nxt[0] - f)
        assert gaps_rise and all(g == code + 1 for g in gaps_rise), (code, gaps_rise)
        assert gaps_fall and all(g == code + 1 for g in gaps_fall), (code, gaps_fall)


@cocotb.test()
async def test_nonoverlap_fuzz(dut):
    """Randomized configuration changes mid-operation: HO and LO must never be
    simultaneously asserted at the pins, where 'asserted' accounts for the
    polarity configured in the same cycle (REQ-H3)."""
    random.seed(42)
    await init(dut)
    violations = []

    async def monitor():
        while True:
            await FallingEdge(dut.clk_i)
            ho = int(dut.ho_o.value)
            lo = int(dut.lo_o.value)
            if ho and lo:
                violations.append(cocotb.utils.get_sim_time("ns"))

    mon = cocotb.start_soon(monitor())
    for _ in range(1500):
        # random source activity
        dut.src_i.value = random.randint(0, 1)
        # random reconfiguration burst, mid-operation, adversarial values
        if random.random() < 0.3:
            dut.dt_rise_i.value = random.randint(0, 255)
            dut.dt_fall_i.value = random.randint(0, 255)
            dut.min_pulse_i.value = random.choice([0, 1, 2, 3, 5, 8, 255])
            dut.softstart_en_i.value = random.randint(0, 1)
            dut.softstart_rate_i.value = random.randint(0, 65535)
        if random.random() < 0.05:
            dut.enable_i.value = random.randint(0, 1)
        if random.random() < 0.03:
            dut.kill_i.value = 1
        elif random.random() < 0.3:
            dut.kill_i.value = 0
        for _ in range(random.randint(1, 40)):
            await RisingEdge(dut.clk_i)
    mon.cancel()
    assert not violations, f"non-overlap violated at t={violations[:5]} ns"


@cocotb.test()
async def test_min_pulse_suppression(dut):
    """Source pulses shorter than min_pulse are suppressed entirely (REQ-H4)."""
    await init(dut, dt_rise=2, dt_fall=2, min_pulse=10)
    # settle into LO with source low
    for _ in range(50):
        await RisingEdge(dut.clk_i)

    async def pulse(width):
        dut.src_i.value = 1
        for _ in range(width):
            await RisingEdge(dut.clk_i)
        dut.src_i.value = 0

    # narrow pulse: HO must never assert
    ho = []
    p = cocotb.start_soon(pulse(5))
    await sample(dut, 80, lambda c: ho.append(int(dut.ho_o.value)))
    assert not any(ho), "runt pulse must be suppressed entirely"
    # wide pulse: HO asserts
    ho = []
    p = cocotb.start_soon(pulse(60))
    await sample(dut, 120, lambda c: ho.append(int(dut.ho_o.value)))
    assert any(ho), "wide pulse must pass"
    on = sum(ho)
    assert on >= 10, f"emitted pulse shorter than min_pulse: {on}"


@cocotb.test()
async def test_kill_latency(dut):
    """Outputs deassert within 2 clock cycles of kill_i (REQ-H5)."""
    await init(dut, dt_rise=2, dt_fall=2, min_pulse=0)
    drv = cocotb.start_soon(drive_square(dut, 100))
    # wait until HO is on
    for _ in range(2000):
        await FallingEdge(dut.clk_i)
        if int(dut.ho_o.value):
            break
    assert int(dut.ho_o.value) == 1
    dut.kill_i.value = 1
    await RisingEdge(dut.clk_i)
    await RisingEdge(dut.clk_i)
    await FallingEdge(dut.clk_i)
    drv.cancel()
    assert int(dut.ho_o.value) == 0 and int(dut.lo_o.value) == 0, \
        "kill must clear outputs within 2 cycles"


@cocotb.test()
async def test_softstart_ramp(dut):
    """HO on-time grows by ~softstart_rate per source period (REQ-H7)."""
    rate = 5
    await init(dut, dt_rise=2, dt_fall=2, min_pulse=0, ss_en=1, ss_rate=rate)
    drv = cocotb.start_soon(drive_square(dut, 50))
    ho = []
    await sample(dut, 100 * 12, lambda c: ho.append(int(dut.ho_o.value)))
    drv.cancel()
    # on-time of successive HO pulses
    rises = edges(ho)
    falls = edges(ho, rising=False)
    widths = []
    for r in rises:
        nxt = [f for f in falls if f > r]
        if nxt:
            widths.append(nxt[0] - r)
    assert len(widths) >= 5, widths
    diffs = [b - a for a, b in zip(widths, widths[1:5])]
    assert all(0 < d <= rate + 2 for d in diffs), (widths, diffs)
    assert widths[0] <= rate + 2, widths
