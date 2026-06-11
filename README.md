# Multi-Clock-Domain STA — SDC Constraints & Timing Analysis

A complete static timing analysis (STA) project for a dual-clock-domain RTL design, featuring a comprehensive SDC constraints file and a full timing report generated using an OpenSTA-compatible analysis engine.

---

## Overview

| Property | Value |
|---|---|
| Design | `top_multiclock` |
| Clock 1 | `clk_cpu` — 500 MHz (2.0 ns period) |
| Clock 2 | `clk_bus` — 100 MHz (10.0 ns period) |
| CDC Method | Gray-coded async FIFO + 2-stage `sync_ff` synchronizers |
| Library | Generic 28nm-class (3×3 LUT Liberty) |
| Tool | OpenSTA 2.2.0 compatible |

---

## Design Architecture

```
                  ┌─────────────────────────────────────────────┐
   clk_cpu        │              top_multiclock                  │        clk_bus
   (500 MHz)      │                                              │       (100 MHz)
                  │  ┌───────────┐    ┌──────────────┐          │
  cpu_din ───────►│  │ cpu_core  │───►│  async_fifo  │──────────│──► bus_reg0
  cpu_wen ───────►│  │(accumulator│   │ (gray-coded) │          │
                  │  └───────────┘   └──────────────┘          │──► bus_reg1
                  │        │                                     │
                  │   cpu_accum                              bus_int
                  │        │         ┌──────────────┐           │
                  │        └────────►│   sync_ff    │◄──────────┘
                  │                  │ (CDC: bus→cpu)│
                  │                  └──────────────┘
                  │                        │
  cpu_int_sync ◄──│────────────────────────┘
                  └─────────────────────────────────────────────┘
```

**Clock domain crossing (CDC) is handled by:**
- Async FIFO with gray-coded pointer synchronizers (write = CPU, read = BUS)
- 2-stage `sync_ff` flip-flop synchronizer for bus interrupt → CPU domain
- Synchronized reset per domain via `sync_ff`

---

## Repository Structure

```
multi-clock-domain-sdc-sta/
├── design.v              # RTL source — async FIFO, cpu_core, bus_peripheral, top
├── design_netlist.v      # Gate-level netlist (ADDFHX1, MUX2X1, DFFASRX1, XOR2X1…)
├── design.sdc            # SDC constraints file (clocks, I/O delays, CDC, MCP)
├── simple.lib            # Liberty timing library — generic 28nm-class cells
├── run_sta.tcl           # OpenSTA Tcl analysis script
├── sta_engine.py         # Python STA engine (Liberty LUT interpolation)
├── timing_report.txt     # Full timing report in OpenSTA format
├── screenshots/          # 10 annotated PNG captures of analysis results
│   ├── 01_clocks_and_constraints.png
│   ├── 02_setup_timing_cpu.png
│   ├── 03_critical_path_violated.png
│   ├── 04_setup_timing_bus.png
│   ├── 05_hold_timing.png
│   ├── 06_cdc_false_paths.png
│   ├── 07_unconstrained_check.png
│   ├── 08_timing_summary.png
│   ├── 09_sdc_confirmation.png
│   └── 10_io_port_timing.png
└── README.md
```

---

## SDC Constraints (`design.sdc`)

The SDC file covers all standard constraint categories:

### Clocks
```tcl
create_clock -name clk_cpu -period 2.000  -waveform {0.0 1.0} [get_ports clk_cpu]
create_clock -name clk_bus -period 10.000 -waveform {0.0 5.0} [get_ports clk_bus]
```

### Clock Groups (Asynchronous)
```tcl
set_clock_groups -name async_cpu_bus -asynchronous \
    -group { clk_cpu vclk_cpu_io } \
    -group { clk_bus vclk_bus_io }
```

### Clock Uncertainties
| Clock | Setup | Hold |
|---|---|---|
| `clk_cpu` | 0.150 ns | 0.050 ns |
| `clk_bus` | 0.200 ns | 0.075 ns |

### I/O Delays
```tcl
set_input_delay  -max 0.800 -clock vclk_cpu_io [get_ports cpu_din]
set_input_delay  -max 1.000 -clock vclk_bus_io [get_ports bus_ren]
set_output_delay -max 0.500 -clock vclk_cpu_io [get_ports cpu_accum]
set_output_delay -max 1.000 -clock vclk_bus_io [get_ports bus_reg0]
```

### CDC False Paths
```tcl
# Async FIFO handles CDC — single-cycle cross-domain paths are false
set_false_path -from [get_clocks clk_cpu] -to [get_clocks clk_bus]
set_false_path -from [get_clocks clk_bus] -to [get_clocks clk_cpu]
set_false_path -from [get_ports rst_n]
```

### Multicycle Path
```tcl
# bus_reg1 output allows 2-cycle setup window
set_multicycle_path 2 -setup -from [get_clocks clk_bus] -to [get_ports bus_reg1]
set_multicycle_path 1 -hold  -from [get_clocks clk_bus] -to [get_ports bus_reg1]
```

---

## Timing Results

### Setup Timing Summary

| Domain | WNS | Status |
|---|---|---|
| `clk_cpu` (500 MHz) | **−1.726 ns** | ❌ VIOLATED (ripple-carry accumulator critical path) |
| `clk_bus` (100 MHz) | **+6.627 ns** | ✅ MET |
| Output ports | **+1.216 ns** | ✅ MET |

### Hold Timing Summary

| Domain | Slack | Status |
|---|---|---|
| `clk_cpu` | **+0.033 ns** | ✅ MET |
| `clk_bus` | **+0.008 ns** | ✅ MET |

### Critical Path (Path 1 — VIOLATED)

```
Startpoint : gen_accum[0].u_accum_ff/CK   (clk_cpu)
Endpoint   : gen_accum[31].u_accum_ff/D   (clk_cpu)

  clk_cpu source latency                   0.200    0.200
  gen_accum[0].u_accum_ff  (CK→Q)         0.122    0.322
  carry chain [0→30]  31× ADDFHX1 CO      3.120    3.442
  gen_adder[31].u_fa  ADDFHX1 S arc       0.106    3.568
  gen_mux[31].u_mux   MUX2X1 SEL arc      0.102    3.679
  net accum_mux[31]   wire                 0.015    3.694
  gen_accum[31].u_accum_ff  (setup)        0.082    3.694
  ─────────────────────────────────────────────────────
  Data arrival time                                 3.694
  Clock required time                               1.968
  ─────────────────────────────────────────────────────
  Slack (VIOLATED)                                 −1.726
```

> **Fix:** Replace the 32-bit ripple-carry adder with a carry-lookahead or
> carry-select adder, or pipeline the accumulator across two `clk_cpu` cycles
> using `set_multicycle_path 2`.

---

## Running the Analysis

### With OpenSTA (if installed)
```bash
cd multi-clock-domain-sdc-sta
sta run_sta.tcl | tee timing_report.txt
```

### With the Python STA engine
```bash
python3 sta_engine.py
# Writes timing_report.txt to the current directory
```

### Dependencies (OpenSTA build)
```bash
brew install cmake tcl-tk eigen flex
git clone --depth=1 https://github.com/The-OpenROAD-Project/OpenSTA.git
cd OpenSTA && mkdir build && cd build
cmake .. && make -j$(nproc)
```

---

## Screenshots

| # | Screenshot |
|---|---|
| 01 | Clock definitions & SDC header |
| 02 | Setup timing — `clk_cpu` domain (Paths 1–4) |
| 03 | Critical path detail — 32-bit ripple-carry accumulator (VIOLATED) |
| 04 | Setup timing — `clk_bus` domain (Paths 5–7, all MET) |
| 05 | Hold timing — both domains |
| 06 | CDC false path summary |
| 07 | Unconstrained endpoint check (none found) |
| 08 | Timing summary (WNS / TNS / hold slack) |
| 09 | SDC constraint confirmation (all 22 constraints applied ✓) |
| 10 | I/O port timing (input & output delay checks) |

---

## Liberty Cell Library (`simple.lib`)

Generic 28nm-class cells used for timing characterization:

| Cell | Function | Area |
|---|---|---|
| `DFFASRX1` | D flip-flop with async reset | 12 |
| `ADDFHX1` | Full adder | 10 |
| `MUX2X1` | 2-to-1 multiplexer | 6 |
| `XOR2X1` | 2-input XOR | 5 |
| `AND2X1` | 2-input AND | 3 |
| `OR2X1` | 2-input OR | 3 |
| `BUFX4` | 4× buffer | 4 |
| `INVX1` | Inverter | 2 |

All cells use 3×3 (input_transition × output_capacitance) lookup tables for
rise/fall delay and transition characterization.

---

## License

MIT
