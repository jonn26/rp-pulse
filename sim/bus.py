"""Minimal BFM for the Red Pitaya custom system bus as seen by a slave module.

Drive a one-cycle strobe and hold the payload until sys_ack.
The simulation accesses the block directly, without a processor bridge.
"""

from cocotb.triggers import FallingEdge, RisingEdge


class SysBus:
    """Drive the sys_* slave port of a module under test.

    Sample read data on acknowledgement, allowing variable response time.
    """

    def __init__(self, dut):
        self.dut = dut
        dut.sys_addr.value = 0
        dut.sys_wdata.value = 0
        dut.sys_sel.value = 0xF
        dut.sys_wen.value = 0
        dut.sys_ren.value = 0

    async def write(self, addr, value):
        # like the PS bridge: single-cycle wen, then addr/wdata held stable
        # until the slave acknowledges
        dut = self.dut
        dut.sys_addr.value = addr
        dut.sys_wdata.value = value & 0xFFFFFFFF
        dut.sys_wen.value = 1
        await RisingEdge(dut.clk_i)
        dut.sys_wen.value = 0
        for _ in range(10):
            await FallingEdge(dut.clk_i)
            if int(dut.sys_ack.value):
                await RisingEdge(dut.clk_i)
                return
        raise TimeoutError("no sys_ack for write at 0x%05x" % addr)

    async def read(self, addr):
        dut = self.dut
        dut.sys_addr.value = addr
        dut.sys_ren.value = 1
        await RisingEdge(dut.clk_i)
        dut.sys_ren.value = 0
        for _ in range(10):
            await FallingEdge(dut.clk_i)
            if int(dut.sys_ack.value):
                value = int(dut.sys_rdata.value)
                await RisingEdge(dut.clk_i)
                return value
        raise TimeoutError("no sys_ack for read at 0x%05x" % addr)
