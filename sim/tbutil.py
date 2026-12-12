"""Shared helpers for the PPG/HBG cocotb testbenches.

All monitors sample on the falling clock edge so that every registered output
of the DUT is stable, and count time in rising-edge cycle indices.
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge

CLK_PERIOD_NS = 8


async def start_clock(dut):
    cocotb.start_soon(Clock(dut.clk_i, CLK_PERIOD_NS, unit="ns").start())


async def reset(dut, cycles=5):
    dut.rstn_i.value = 0
    for _ in range(cycles):
        await RisingEdge(dut.clk_i)
    dut.rstn_i.value = 1
    # at the real top the reset decision is synchronised (two stages) and then
    # copied: the design leaves reset three edges after rstn_i rises
    for _ in range(5):
        await RisingEdge(dut.clk_i)


async def sample(dut, n_cycles, fn):
    """Call fn(cycle_index) at each falling edge for n_cycles cycles."""
    for cycle in range(n_cycles):
        await FallingEdge(dut.clk_i)
        fn(cycle)


def edges(trace, rising=True):
    """Cycle indices of edges in a list of 0/1 samples."""
    out = []
    for i in range(1, len(trace)):
        if rising and trace[i] and not trace[i - 1]:
            out.append(i)
        elif not rising and not trace[i] and trace[i - 1]:
            out.append(i)
    return out


def bit(value, n):
    return (int(value) >> n) & 1
