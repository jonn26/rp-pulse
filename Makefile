.PHONY: demo test formal

demo:
	mkdir -p sim/build
	iverilog -g2012 -s quadrature -o sim/build/quadrature.vvp rtl/*.v sim/quadrature.sv
	vvp -n sim/build/quadrature.vvp

test:
	cd sim && uv run --locked pytest -s test_core.py

formal:
	cd sim/formal && sby -f hbg_pair.sby && sby -f e1_pins.sby && sby -f ppg_ch_copy.sby

.PHONY: reproduce
reproduce:
	mkdir -p sim/build
	iverilog -g2012 -s rearm -o sim/build/rearm.vvp rtl/*.v sim/rearm.sv
	vvp -n sim/build/rearm.vvp

.PHONY: lint
lint:
	yosys -Q -T -p 'read_verilog rtl/*.v; hierarchy -check -top red_pitaya_ppg; proc; check -assert'
	yosys -Q -T -p 'read_verilog rtl/*.v; hierarchy -check -top red_pitaya_e1_pins; proc; check -assert'
