# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
#
# LibreLane's voltage drop report, with the SRAM as it is laid out and not as
# its abstract draws it.
#
# The array columns of the IHP SRAM have two supply pins on Metal4, VDD! and
# above it VDDARRAY!, with a gap of 6.6 um. The tile's VPWR stripe runs over
# both and across the gap (odb_stripes.py). The LEF file draws an obstruction
# in the gap, the GDS has nothing there (test/sram_gap.py checks that), and
# OpenROAD since 26.4 calls the crossing a short and stops with PSM-0069.
#
# A macro may cover its own pins, so this adds a piece of VDD! pin inside each
# of those obstructions, in the copy in memory and for this one report. It
# touches neither pin, so a supply pin that no stripe reaches is still found.
# The report has to find every shape of VPWR and VGND connected, or the build
# stops. The step writes no layout, so nothing else sees the change.
proc open_gaps {} {
    foreach inst [[ord::get_db_block] getInsts] {
        set master [$inst getMaster]
        if { ![$master isBlock] || [info exists seen([$master getName])] } { continue }
        set seen([$master getName]) 1
        set pins [list]                 ;# the supply pins on Metal4: net, mpin, x1, y1, x2, y2
        foreach iterm [$inst getITerms] {
            set net [$iterm getNet]
            if { $net eq "NULL" || ![$net isSpecial] } { continue }
            foreach mpin [[$iterm getMTerm] getMPins] {
                foreach box [$mpin getGeometry] {
                    if { [[$box getTechLayer] getName] ne "Metal4" } { continue }
                    lappend pins [list [$net getName] $mpin [$box xMin] [$box yMin] [$box xMax] [$box yMax]]
                }
            }
        }
        set gaps 0
        foreach box [$master getObstructions] {
            if { [[$box getTechLayer] getName] ne "Metal4" } { continue }
            set below [list]
            set above [list]
            foreach pin $pins {
                lassign $pin net mpin x1 y1 x2 y2
                if { $x1 >= [$box xMax] || $x2 <= [$box xMin] } { continue }
                if { $y2 <= [$box yMin] } { lappend below $pin }
                if { $y1 >= [$box yMax] } { lappend above $pin }
            }
            # one pin below, one above, in the same column and on the same net
            if { [llength $below] != 1 || [llength $above] != 1 } { continue }
            lassign [lindex $below 0] net mpin x1 y1 x2 y2
            lassign [lindex $above 0] net2 mpin2 u1 v1 u2 v2
            if { $net ne $net2 || $x1 != $u1 || $x2 != $u2 } { continue }
            odb::dbBox_create $mpin [$box getTechLayer] $x1 [$box yMin] $x2 [$box yMax]
            incr gaps
        }
        puts "\[INFO\] [$master getName]: $gaps gaps between two supply pins of one column opened for this report"
    }
}
rename read_spef read_spef_file
proc read_spef { args } {
    open_gaps
    uplevel 1 [list read_spef_file {*}$args]
}
source $::env(SCRIPTS_DIR)/openroad/irdrop.tcl
