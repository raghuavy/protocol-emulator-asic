# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
#
# Timing repair that leaves no chains of buffers behind.
#
# To take load off a slow net, repair_timing puts a small buffer in front of
# the sinks that can wait. Where that is not enough it does the same again, in
# front of the buffer it has just put there, and again: up to 42 buffers in a
# row, each of them driving nothing but the next one, all on one spot of 12 by
# 14 um. Only one of them does any good, and the spot cannot be routed.
#
# So after every repair of the setup time this keeps the last buffer of such a
# chain, the one with the real load, and takes the others out. The script
# itself is LibreLane's (TIMING_SCRIPT is set by librelane_plugin_steps.py).

source $::env(_TCL_ENV_IN)

# buffers of the timing repair that only drive the next one, close by
proc chained_buffers {} {
    set block [ord::get_db_block]
    set near [ord::microns_to_dbu 40]
    set found {}
    foreach inst [$block getInsts] {
        if { ![string match "rebuffer*" [$inst getName]] } { continue }
        set net [[$inst getFirstOutput] getNet]
        if { $net == "NULL" || [$net getITermCount] != 2 || [$net getBTermCount] != 0 } { continue }
        foreach iterm [$net getITerms] {
            set next [$iterm getInst]
            if { [$next getName] eq [$inst getName] || ![string match "rebuffer*" [$next getName]] } { continue }
            lassign [$inst getLocation] x y
            lassign [$next getLocation] x2 y2
            if { abs($x - $x2) + abs($y - $y2) < $near } { lappend found [$inst getName] }
        }
    }
    return $found
}

# The other gap in repair_timing: it leaves a wire alone that goes to a single sink, however long it is and however small
# the cell that drives it. The worst path of this chip ended with a wire of 0.8 mm behind an a221oi_1, 2.8 ns of 16.7.
# Such a cell gets a large buffer right beside it. `slack`: look at the paths that have less.
proc drive_long_wires {slack} {
    set block [ord::get_db_block]
    set long [ord::microns_to_dbu 150]
    set total 0
    set routed [expr {$::env(TIMING_WIRES) eq "-global_routing"}]
    for { set round 0 } { $round < ($routed ? 3 : 12) } { incr round } {
        array unset nets
        foreach path [find_timing_paths -path_delay max -group_path_count 500 -unique_paths_to_endpoint -slack_max $slack] {
            set before -1
            foreach point [get_property $path points] {
                set time [get_property $point arrival]
                set iterm [$block findITerm [get_full_name [get_property $point pin]]]
                if { $iterm != "NULL" && $before >= 0 && [$iterm isOutputSignal] && $time - $before > 0.8 } {
                    set net [$iterm getNet]
                    set box [$net getTermBBox]
                    set cell [[[$iterm getInst] getMaster] getName]
                    if { [$net getSigType] eq "SIGNAL" && ![$net isDoNotTouch] && [$box dx] + [$box dy] > $long && ![regexp {_buf_(4|8|16)$} $cell] } {
                        set nets([$net getName]) $iterm
                    }
                }
                set before $time
            }
        }
        if { [array size nets] == 0 } { break }
        estimate_parasitics -placement          ;# insert_buffer stops with an arithmetic error on wires of global routing
        foreach name [array names nets] {
            lassign [[$nets($name) getInst] getLocation] x y
            insert_buffer -net [get_nets $name] -buffer_cell $::env(LONG_WIRE_BUFFER) -buffer_name "drive" \
                -location [list [ord::dbu_to_microns $x] [ord::dbu_to_microns $y]]
            incr total
        }
        if { $routed } { source $::env(SCRIPTS_DIR)/openroad/common/grt.tcl }
        estimate_parasitics $::env(TIMING_WIRES)
        puts "\[INFO\] a large buffer beside [array size nets] small cells that drive a long wire"
        report_worst_slack -max
    }
}

rename repair_timing repair_timing_as_it_is
proc repair_timing { args } {
    if { "-setup" in $args } {
        report_worst_slack -max
        drive_long_wires [lindex $args [expr {[lsearch $args "-setup_margin"] + 1}]]
    }
    repair_timing_as_it_is {*}$args
    # Not after global routing: there remove_buffers crashed OpenROAD 26.4 in GlobalRouter::removeNet (official build
    # 52530918294, 9 buffers). The chains that matter come from the repair after the clock tree, before any routing.
    if { "-setup" in $args && $::env(TIMING_WIRES) ne "-global_routing" } {
        set found [chained_buffers]
        puts "\[INFO\] [llength $found] buffers that only drive another buffer beside them taken out"
        if { [llength $found] } {
            remove_buffers {*}$found
            estimate_parasitics $::env(TIMING_WIRES)
        }
    }
}

# Cells with a pin on almost every track, o21ai_1, a22oi_1 and so on, are never placed wall to wall: one free site after each
# of them is 2% of the area, and the router finds a way out of every pin. Without it 32 multiplexers beside the memory made one
# spot of 20 by 15 um with 63 of the last 65 violations.
rename detailed_placement detailed_placement_as_it_is
proc detailed_placement { args } {
    set dense 0
    foreach lib [[ord::get_db] getLibs] {
        foreach master [$lib getMasters] {
            if { [$master isBlock] || [$master getSite] == "NULL" } { continue }
            set pins 0
            foreach mterm [$master getMTerms] { if { [$mterm getSigType] ni {POWER GROUND} } { incr pins } }
            set sites [expr {[$master getWidth] / [[$master getSite] getWidth]}]
            if { $pins >= 4 && $pins >= 0.75 * $sites } {
                dpl::set_padding_master $master 0 1
                incr dense
            }
        }
    }
    puts "\[INFO\] a free site after each cell of $dense kinds that have a pin on almost every track"
    detailed_placement_as_it_is {*}$args
}

source $::env(SCRIPTS_DIR)/openroad/$::env(TIMING_SCRIPT)
