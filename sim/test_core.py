"""Run the two standalone cocotb suites with Icarus Verilog."""

from pathlib import Path

from cocotb_tools.runner import get_runner

SIM = Path(__file__).resolve().parent
RTL = SIM.parent / "rtl"


def run(top, sources, module):
    runner = get_runner("icarus")
    build = SIM / "build" / top
    runner.build(
        sources=sources,
        hdl_toplevel=top,
        build_dir=build,
        timescale=("1ns", "1ps"),
        always=True,
    )
    runner.test(
        hdl_toplevel=top,
        test_module=module,
        build_dir=build,
        test_dir=SIM,
    )


def test_pulse_generator():
    modules = sorted(RTL.glob("red_pitaya_ppg*.v")) + sorted(RTL.glob("red_pitaya_hbg*.v"))
    run("red_pitaya_ppg", modules, "tb_ppg")


def test_deadtime_pair():
    run("red_pitaya_hbg_pair", [RTL / "red_pitaya_hbg_pair.v"], "tb_hbg_pair")
