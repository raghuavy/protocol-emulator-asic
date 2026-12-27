# Placement and routing aim at 40 MHz (25 ns) with 0.1 ns of clock uncertainty.
# This trial only has to show that the layout is clean, so it signs off at 30 ns
# and without extra hold uncertainty. The slack at 25 ns is worked out from the
# extracted netlist it hands back.
set ::env(CLOCK_PERIOD) 30.0
source $::env(SCRIPTS_DIR)/base.sdc
set_clock_uncertainty -hold 0.0 [all_clocks]
