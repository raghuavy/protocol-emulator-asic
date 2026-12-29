# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
#
# Detailed routing that does not get stuck.
#
# The detailed router of OpenROAD sometimes solves everything but a few
# violations in one crowded spot, and then tries that spot again until the time
# is up. One official build ended like that: 39,508 violations came down to 55
# in 75 minutes, to 4 in two more hours, and stayed there until GitHub stopped
# it after six.
#
# This gives the router twelve rounds. If something is left, the cells around it
# move a little apart, the wires of every net that is attached to one of them or
# that takes part in a violation are forgotten, and the router does those nets
# again, each time in another order. (It has to be all of them: a violation between wires that stay is
# reported again, but in a second call the router does not work on it.) Then the
# same for the antenna rule: diodes where the wires need them, and again.
# LibreLane's own step for that comes next in the flow and finds nothing to do.

source $::env(SCRIPTS_DIR)/openroad/common/io.tcl
read_current_odb
source $::env(SCRIPTS_DIR)/openroad/common/set_routing_layers.tcl
source $::env(SCRIPTS_DIR)/openroad/common/drt.tcl
drt_ndr

# the boxes in a report of the detailed router, in database units
proc spots {} {
    set f [open $::env(STEP_DIR)/$::env(DESIGN_NAME).drc]
    set text [read $f]
    close $f
    set dbu [[ord::get_db_block] getDbUnitsPerMicron]
    set boxes {}
    foreach {all x1 y1 x2 y2} [regexp -all -inline {bbox = \(([-\d.]+), ([-\d.]+)\) - \(([-\d.]+), ([-\d.]+)\)} $text] {
        lappend boxes [lmap v [list $x1 $y1 $x2 $y2] { expr {round($v * $dbu)} }]
    }
    return $boxes
}

# the nets in it
proc culprits {} {
    set f [open $::env(STEP_DIR)/$::env(DESIGN_NAME).drc]
    set text [read $f]
    close $f
    set names {}
    foreach {all name} [regexp -all -inline {net:(\S+)} $text] { lappend names $name }
    return [lsort -unique $names]
}

# index of the last line of the routing grid at or before v
proc line_before {lines v} {
    set a 0
    set b [expr {[llength $lines] - 1}]
    while {$a < $b} {
        set m [expr {($a + $b + 1) / 2}]
        if {[lindex $lines $m] <= $v} { set a $m } else { set b [expr {$m - 1}] }
    }
    return $a
}

# Give the cells within `reach` (x and y, in microns) of a box so many free sites on both sides.
proc spread_cells {boxes sites reach} {
    set block [ord::get_db_block]
    set dx [ord::microns_to_dbu [lindex $reach 0]]
    set dy [ord::microns_to_dbu [lindex $reach 1]]
    set grid [$block getGCellGrid]
    set gx [$grid getGridX]
    set gy [$grid getGridY]
    set near {}
    foreach inst [$block getInsts] {
        if { [[$inst getMaster] isBlock] || [$inst isFixed] } { continue }
        set b [$inst getBBox]
        set was($inst) [list [$b xMin] [$b yMin] [$inst getOrient]]
        foreach s $boxes {
            lassign $s x1 y1 x2 y2
            if { [$b xMin] < $x2 + $dx && [$b xMax] > $x1 - $dx && [$b yMin] < $y2 + $dy && [$b yMax] > $y1 - $dy } {
                lappend near $inst
                break
            }
        }
        foreach iterm [$inst getITerms] {
            if { [$iterm getNet] == "NULL" } { continue }
            lassign [$iterm getAvgXY] found x y
            if { $found } { set pin($iterm) [list [line_before $gx $x] [line_before $gy $y]] }
        }
    }
    foreach inst $near { dpl::set_padding_inst $inst $sites $sites }
    detailed_placement
    foreach inst $near { dpl::set_padding_inst $inst 0 0 }
    foreach inst [array names was] {            ;# the legalizer also undoes the mirroring of cells that it leaves alone
        lassign $was($inst) x y orient
        set b [$inst getBBox]
        if { [$b xMin] == $x && [$b yMin] == $y && [$inst getOrient] ne $orient } { $inst setLocationOrient $orient }
    }
    foreach inst $near {
        foreach iterm [$inst getITerms] {
            set net [$iterm getNet]
            if { $net != "NULL" && [$net getSigType] ni {POWER GROUND} } { set nets($net) 1 }
        }
    }
    foreach name [culprits] {
        set net [$block findNet $name]
        if { $net != "NULL" && [$net getSigType] ni {POWER GROUND} } { set nets($net) 1 }
    }
    set moved 0
    set far 0
    set layers [list [[ord::get_db_tech] findRoutingLayer 2] [[ord::get_db_tech] findRoutingLayer 3]]
    foreach inst [array names was] {
        set b [$inst getBBox]
        if { $was($inst) eq [list [$b xMin] [$b yMin] [$inst getOrient]] } { continue }
        incr moved
        foreach iterm [$inst getITerms] {
            set net [$iterm getNet]
            if { $net == "NULL" || [$net getSigType] in {POWER GROUND} } { continue }
            set nets($net) 1
            if { ![info exists pin($iterm)] } { continue }
            lassign [$iterm getAvgXY] found x y
            lassign $pin($iterm) i j
            set k [line_before $gx $x]
            set l [line_before $gy $y]
            if { $i == $k && $j == $l } { continue }
            incr far                            ;# in another cell of the routing grid: the guides of the net have to reach it
            if { $i > $k } { lassign [list $k $i] i k }
            if { $j > $l } { lassign [list $l $j] j l }
            set x2 [expr {$k + 1 < [llength $gx] ? [lindex $gx [expr {$k + 1}]] : [[$block getDieArea] xMax]}]
            set y2 [expr {$l + 1 < [llength $gy] ? [lindex $gy [expr {$l + 1}]] : [[$block getDieArea] yMax]}]
            set box [odb::new_Rect [lindex $gx $i] [lindex $gy $j] $x2 $y2]
            foreach layer $layers { odb::dbGuide_create $net $layer $layer $box 0 }
        }
    }
    foreach net [array names nets] {
        if { [$net getWire] != "NULL" } { odb::dbWire_destroy [$net getWire] }
    }
    check_placement -verbose
    puts "\[INFO\] [llength $boxes] violations left: $sites free sites on both sides of [llength $near] cells around them. $moved cells moved, [array size nets] nets to route again, $far pins in another cell of the routing grid"
}

set run 0
proc route {rounds {seed ""}} {                 ;# a seed of its own changes the order in which the router takes the nets
    global run
    if { $seed eq "" } { set seed $::env(DRT_SEED) }
    drt_run $run -droute_end_iter $rounds -or_seed $seed -verbose 1
    incr run
    return [llength [spots]]
}

proc route_all {rounds} {
    set left [route $rounds]
    if { $left > 0 && [info exists ::env(KEEP_STUCK_LAYOUT)] } { write_db $::env(STEP_DIR)/stuck$::run.odb }
    foreach {sites reach seed} {1 {3 3} 11 1 {6 5} 23 2 {3 3} 37 2 {6 5} 51 3 {4 5} 67 3 {8 9} 83} {
        if { $left == 0 } { return }
        spread_cells [spots] $sites $reach
        set left [route 8 $seed]
    }
    if { $left > 0 } { route $::env(DRT_OPT_ITERS) }
}

route_all 11
set diode [lindex [split $::env(DIODE_CELL) "/"] 0]
for { set i 0 } { $i < $::env(DRT_ANTENNA_REPAIR_ITERS) } { incr i } {
    set cells [llength [[ord::get_db_block] getInsts]]
    log_cmd repair_antennas $diode -ratio_margin $::env(DRT_ANTENNA_REPAIR_MARGIN) -allow_congestion
    if { [llength [[ord::get_db_block] getInsts]] == $cells } { break }         ;# no diode was needed
    route_all 8
}
write_views
