# RP Pulse

Generate six digital pulse channels from two shared phase accumulators in Verilog. Set phase, duty and frequency, then commit a group of changes on one clock edge. A four-channel simulation shows how to change frequency while keeping the channels in quadrature.

**Simulation only.** The optional half-bridge logic can produce an unexpected pulse during a fault. Do not use this design to control a power stage. This release includes no FPGA image, board project or host driver. [Reproduce the fault in simulation](#a-counterexample-worth-running).

## Try it with Icarus Verilog

Run these commands from this directory with Make, `iverilog` and `vvp` on your path. The demo needs no board, vendor tools or Python.

```sh
make demo
```

[The testbench](sim/quadrature.sv) sets four channels to 0°, 90°, 180° and 270° with 50% duty. It writes a new frequency, waits, then commits the change. The output should include these three lines.

```text
PASS  period 64 clocks   phase spacing 16 clocks
PASS  period 64 clocks   phase spacing 16 clocks
PASS  period 32 clocks   phase spacing 8 clocks
```

The repeated line shows that the staged write left the old frequency running. The third line shows that the quarter-period spacing survived the retune. The test checks steady periods on each side of the change. It makes no assertion about pulse widths during the transition.

Open `sim/build/quadrature.vcd` in a waveform viewer and expand `phases[3:0]`. These are internal requests before pin assignment. The simulated clock runs at 125 MHz, so each edge falls on an 8 ns grid. Fine frequency and phase settings do not create sub-clock edges.

## What to reuse

- [Oscillator](rtl/red_pitaya_ppg_nco.v) and [channel](rtl/red_pitaya_ppg_ch.v) implement shared phase, per-channel offsets, divide by 1, 2, 4 or 8, duty and polarity. A positive phase offset advances an edge. The offset applies before division.
- [Burst engine](rtl/red_pitaya_ppg_gate.v) counts whole oscillator periods for single shots and repeating bursts.
- [Pulse core](rtl/red_pitaya_ppg.v) combines those blocks. Its header lists register offsets. [The simulated bus](sim/bus.py) holds address and data until acknowledgement. Frequency, ramp and channel settings share a commit strobe. Half-bridge timing writes take effect separately.
- [Complementary pair](rtl/red_pitaya_hbg_pair.v) and [output stage](rtl/red_pitaya_e1_pins.v) have separate formal test harnesses. Explore the limits of non-overlap with the example below.

## A counterexample worth running

```sh
make reproduce
```

[The reproducer](sim/rearm.sv) starts with the pair off. A new fault and a rearm request arrive together. The logic acts on an older synchronized sample. In this case one output becomes active for three clocks (24 ns in the model) while the fault remains asserted. The other output stays off. Both observations are compatible with a proof that the outputs never overlap.

The trace in `sim/build/rearm.vcd` illustrates the difference. A non-overlap check rejects `11`, while the requirement that both outputs stay off during a fault also rejects `10`.

| Model time | Fault input | Output pair | What changed |
| --- | --- | --- | --- |
| 128 ns | High | `00` | The testbench asserts fault and rearm together. |
| 164 ns | High | `10` | One output activates. |
| 188 ns | High | `00` | Both outputs are off again. |

The command succeeds when it reproduces this known defect. This example uses one filter setting and one input sequence. The duration is neither a measured hardware result nor a worst-case bound.

## Verification

| Command | Requirements | What runs |
| --- | --- | --- |
| `make test` | Icarus Verilog, uv, Python 3.11 or newer | 11 cocotb cases for the pulse core and 5 for the complementary pair, grouped into two pytest tests |
| `make lint` | Yosys | Elaborate and check the pulse core and output stage separately |
| `make formal` | SymbiYosys, Yosys, Yices | Six proof tasks and two cover tasks for the channel copy, complementary pair and four pin profiles |

Use a distribution build of Icarus for cocotb if a bundled simulator overrides the Python interpreter. The first test run may fetch the locked Python packages. The formal checks model synchronous digital logic. They do not establish board timing, electrical behavior, operation through clock loss, or correct handling of every fault.

## Background

These blocks were developed for a Red Pitaya STEMlab extension to [PyRPL](https://github.com/pyrpl-fpga/pyrpl). The simulation is self-contained. The original board integration, including the processor bus bridge, is outside this release. The bridge has unresolved readback and response issues. Requirement numbers and review names in source comments refer to the original project.

## License

[MIT](LICENSE) for the original work. See [attribution and third-party notices](NOTICE.md).
