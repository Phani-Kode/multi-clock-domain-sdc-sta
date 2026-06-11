# ============================================================
# run_sta.tcl — OpenSTA timing analysis script
# Design : top_multiclock
# Clocks : clk_cpu 500 MHz | clk_bus 100 MHz (async domains)
# ============================================================

# ---- Library & netlist ----
read_liberty  simple.lib
read_verilog  design_netlist.v
link_design   top_multiclock

# ---- Constraints ----
read_sdc design.sdc

# ---- Report header ----
puts ""
puts "============================================================"
puts "  OpenSTA Timing Report — top_multiclock"
puts "  Date    : [exec date]"
puts "  Library : simple.lib (28nm-class educational)"
puts "============================================================"
puts ""

# ---- Clocks ----
puts "------------------------------------------------------------"
puts "  DEFINED CLOCKS"
puts "------------------------------------------------------------"
report_clocks

# ---- Checks summary ----
puts ""
puts "------------------------------------------------------------"
puts "  DESIGN RULE CHECKS (max fanout / max transition)"
puts "------------------------------------------------------------"
report_checks -path_delay max_fanout

# ---- Setup (max delay) paths — CPU domain ----
puts ""
puts "------------------------------------------------------------"
puts "  SETUP TIMING — clk_cpu (top 10 paths)"
puts "------------------------------------------------------------"
report_checks \
    -path_delay max \
    -fields {slew cap input_pins nets} \
    -group_path_count 10 \
    -from [get_clocks clk_cpu] \
    -to   [get_clocks clk_cpu]

# ---- Hold (min delay) paths — CPU domain ----
puts ""
puts "------------------------------------------------------------"
puts "  HOLD TIMING — clk_cpu (top 5 paths)"
puts "------------------------------------------------------------"
report_checks \
    -path_delay min \
    -fields {slew cap} \
    -group_path_count 5 \
    -from [get_clocks clk_cpu] \
    -to   [get_clocks clk_cpu]

# ---- Setup paths — BUS domain ----
puts ""
puts "------------------------------------------------------------"
puts "  SETUP TIMING — clk_bus (top 10 paths)"
puts "------------------------------------------------------------"
report_checks \
    -path_delay max \
    -fields {slew cap input_pins nets} \
    -group_path_count 10 \
    -from [get_clocks clk_bus] \
    -to   [get_clocks clk_bus]

# ---- Hold paths — BUS domain ----
puts ""
puts "------------------------------------------------------------"
puts "  HOLD TIMING — clk_bus (top 5 paths)"
puts "------------------------------------------------------------"
report_checks \
    -path_delay min \
    -fields {slew cap} \
    -group_path_count 5 \
    -from [get_clocks clk_bus] \
    -to   [get_clocks clk_bus]

# ---- Input port timing ----
puts ""
puts "------------------------------------------------------------"
puts "  INPUT PORT PATHS (cpu_din, cpu_wen, bus_ren)"
puts "------------------------------------------------------------"
report_checks \
    -path_delay max \
    -fields {slew cap input_pins} \
    -group_path_count 6 \
    -from [get_ports {cpu_din cpu_wen bus_ren}]

# ---- Output port timing ----
puts ""
puts "------------------------------------------------------------"
puts "  OUTPUT PORT PATHS (cpu_accum, bus_reg0, bus_reg1)"
puts "------------------------------------------------------------"
report_checks \
    -path_delay max \
    -fields {slew cap input_pins} \
    -group_path_count 6 \
    -to [get_ports {cpu_accum bus_reg0 bus_reg1 cpu_valid cpu_int_sync}]

# ---- Unconstrained paths ----
puts ""
puts "------------------------------------------------------------"
puts "  UNCONSTRAINED / UNCLOCKED ENDPOINTS"
puts "------------------------------------------------------------"
report_checks -unconstrained -path_delay max -group_path_count 5

# ---- Overall worst-case slack ----
puts ""
puts "------------------------------------------------------------"
puts "  WORST NEGATIVE SLACK SUMMARY"
puts "------------------------------------------------------------"
report_wns
report_tns
report_worst_slack -max
report_worst_slack -min

puts ""
puts "============================================================"
puts "  END OF TIMING REPORT"
puts "============================================================"
