##############################################################################
# design.sdc — Multi-Clock Domain Timing Constraints
# Design  : top_multiclock
# Clocks  : clk_cpu (500 MHz, 2.0 ns period)
#           clk_bus (100 MHz, 10.0 ns period)
# Author  : Bhargav Kode
# Date    : 2026-06-11
##############################################################################

##############################################################################
# 1. CLOCK DEFINITIONS
##############################################################################

# CPU clock — 500 MHz, 50 % duty cycle, rising edge at 0 ns
create_clock -name clk_cpu \
    -period 2.000 \
    -waveform {0.0 1.0} \
    [get_ports clk_cpu]

# Peripheral/bus clock — 100 MHz, 50 % duty cycle, rising edge at 0 ns
create_clock -name clk_bus \
    -period 10.000 \
    -waveform {0.0 5.0} \
    [get_ports clk_bus]

##############################################################################
# 2. GENERATED / VIRTUAL CLOCKS (for I/O constraint reference)
##############################################################################

# Virtual CPU clock: used as reference for board-level I/O timing
# (models off-chip source driving cpu_din, cpu_wen)
create_clock -name vclk_cpu_io \
    -period 2.000 \
    -waveform {0.0 1.0}

# Virtual BUS clock: used as reference for board-level bus I/O
# (models off-chip receiver sampling bus_reg0, bus_reg1)
create_clock -name vclk_bus_io \
    -period 10.000 \
    -waveform {0.0 5.0}

##############################################################################
# 3. CLOCK GROUPS — declare asynchronous relationship
#    clk_cpu and clk_bus are ASYNCHRONOUS; CDC is handled by async_fifo
#    and sync_ff cells.  Telling the tool they are asynchronous suppresses
#    false cross-domain paths that would produce meaningless slack numbers.
##############################################################################

set_clock_groups \
    -name async_cpu_bus \
    -asynchronous \
    -group { clk_cpu vclk_cpu_io } \
    -group { clk_bus vclk_bus_io }

##############################################################################
# 4. CLOCK UNCERTAINTY
#    jitter  : source jitter modelled as ±50 ps CPU, ±100 ps BUS
#    skew    : on-chip clock tree skew budget
##############################################################################

# Setup uncertainty = jitter + skew
set_clock_uncertainty -setup 0.150 [get_clocks clk_cpu]
set_clock_uncertainty -setup 0.200 [get_clocks clk_bus]

# Hold uncertainty (typically only skew, no jitter subtraction for hold)
set_clock_uncertainty -hold  0.050 [get_clocks clk_cpu]
set_clock_uncertainty -hold  0.075 [get_clocks clk_bus]

##############################################################################
# 5. CLOCK LATENCY & TRANSITION
##############################################################################

# Source latency: PCB / package delay to the die pad
set_clock_latency -source 0.200 [get_clocks clk_cpu]
set_clock_latency -source 0.300 [get_clocks clk_bus]

# Clock transition (slew) at the clock port
set_clock_transition 0.100 [get_clocks clk_cpu]
set_clock_transition 0.150 [get_clocks clk_bus]

##############################################################################
# 6. INPUT DELAYS
#    Model board-level trace + source flip-flop Tco for each primary input.
#    Reference clock is the corresponding virtual clock.
##############################################################################

# --- CPU-domain inputs ---
# Assume external source registers cpu_din/cpu_wen with a 0.3 ns Tco,
# board trace adds 0.5 ns → total 0.8 ns max setup delay
set_input_delay -max 0.800 -clock vclk_cpu_io [get_ports cpu_din]
set_input_delay -min 0.200 -clock vclk_cpu_io [get_ports cpu_din]   ;# hold guard
set_input_delay -max 0.800 -clock vclk_cpu_io [get_ports cpu_wen]
set_input_delay -min 0.200 -clock vclk_cpu_io [get_ports cpu_wen]

# --- BUS-domain inputs ---
# Bus read-enable from external master: 1.0 ns max
set_input_delay -max 1.000 -clock vclk_bus_io [get_ports bus_ren]
set_input_delay -min 0.300 -clock vclk_bus_io [get_ports bus_ren]

# Active-low reset (asynchronous — constrain only for recovery/removal)
set_input_delay -max 0.500 -clock vclk_cpu_io [get_ports rst_n]

##############################################################################
# 7. OUTPUT DELAYS
#    Model setup requirement of the downstream receiver.
##############################################################################

# --- CPU-domain outputs ---
# Downstream receiver needs data 0.5 ns before its clock edge
set_output_delay -max 0.500 -clock vclk_cpu_io [get_ports cpu_accum]
set_output_delay -min 0.100 -clock vclk_cpu_io [get_ports cpu_accum]
set_output_delay -max 0.500 -clock vclk_cpu_io [get_ports cpu_valid]
set_output_delay -min 0.100 -clock vclk_cpu_io [get_ports cpu_valid]
set_output_delay -max 0.500 -clock vclk_cpu_io [get_ports cpu_int_sync]
set_output_delay -min 0.100 -clock vclk_cpu_io [get_ports cpu_int_sync]

# --- BUS-domain outputs ---
set_output_delay -max 1.000 -clock vclk_bus_io [get_ports bus_reg0]
set_output_delay -min 0.200 -clock vclk_bus_io [get_ports bus_reg0]
set_output_delay -max 1.000 -clock vclk_bus_io [get_ports bus_reg1]
set_output_delay -min 0.200 -clock vclk_bus_io [get_ports bus_reg1]

##############################################################################
# 8. DRIVING CELL & LOAD (required for accurate slew/delay calculation)
##############################################################################

# Drive strength of external source driving primary inputs
set_driving_cell -lib_cell BUFX4 -pin Y [all_inputs]

# Capacitive load on all primary outputs (20 fF)
set_load 0.020 [all_outputs]

##############################################################################
# 9. CDC FALSE PATHS — async FIFO crossing paths
#
#    The async_fifo uses gray-coded pointer synchronizers (sync_ff cells).
#    The actual data path (FIFO memory array) is a multi-cycle async path:
#    data is written in the CPU domain and read in the BUS domain after
#    an arbitrary number of BUS cycles — it must be declared as a false path
#    so the tool does not attempt single-cycle timing on it.
#
#    The synchronizer flip-flop internal path (D→Q of the first stage) is
#    the only path that crosses domains, and its metastability margin is
#    guaranteed by the synchronizer MTBF budget — not STA.
##############################################################################

# FIFO data memory is written in wclk domain, read in rclk domain.
# Declare the async boundary false paths.
set_false_path \
    -from [get_clocks clk_cpu] \
    -to   [get_clocks clk_bus]

set_false_path \
    -from [get_clocks clk_bus] \
    -to   [get_clocks clk_cpu]

# Note: the synchronizer cells (sync_ff) themselves stay in single-domain
# timing because each flip-flop pair is clocked by the *same* clock
# (clk_bus for the rptr synchronizer, clk_cpu for the wptr synchronizer).
# The set_false_path above covers only cross-domain single-cycle paths.

##############################################################################
# 10. RESET PATH — asynchronous de-assertion recovery check
#     rst_n is an async reset; assert/de-assert timing is irrelevant to
#     static timing. Only recovery/removal need guarding.
##############################################################################

# De-assertion of rst_n must meet recovery time of all flip-flops.
# Modeled as an exception: suppress standard setup timing on rst_n input.
set_false_path -from [get_ports rst_n]

##############################################################################
# 11. MULTICYCLE PATHS (within a clock domain)
#
#    The bus accumulator (bus_reg1) is updated every cycle, but the
#    downstream logic is allowed two bus cycles to process it (relaxed path).
##############################################################################

# Allow 2-cycle path for bus_reg1 output register
set_multicycle_path 2 \
    -setup \
    -from [get_clocks clk_bus] \
    -to   [get_ports bus_reg1]

set_multicycle_path 1 \
    -hold \
    -from [get_clocks clk_bus] \
    -to   [get_ports bus_reg1]

##############################################################################
# 12. OPERATING CONDITIONS & DESIGN RULES
##############################################################################

# Maximum fanout and transition (library-specific guards)
set_max_fanout  8  [current_design]
set_max_transition 0.400 [current_design]

# Minimum capacitance guard (avoids over-driving small nets)
set_min_capacitance 0.002 [current_design]

##############################################################################
# End of design.sdc
##############################################################################
