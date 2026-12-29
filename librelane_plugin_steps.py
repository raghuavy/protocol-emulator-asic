"""
LibreLane plugin with the build steps of this chip.

RepairDesign: buffer nets for their load, not for their fanout. The CMOS5L
cell library says default_max_fanout : 8, and OpenROAD takes the tighter of
that number and the design's own limit. A net with nine gate inputs of 3 fF
each then gets buffers that nothing electrical asks for: 6,254 of them in this
chip, in chains of up to eight on the slowest path, and 20% more wire. The
limits that matter, load and slope, are checked on every pin anyway.

This step is LibreLane's design repair after global placement, run with a copy
of the library in which that one number is the design's MAX_FANOUT_CONSTRAINT.
All other steps, the signoff timing included, use the library as it is.

ResizerTimingPostCTS, ResizerTimingPostGRT: LibreLane's two timing repairs, and
after them no chains of up to 42 buffers in one spot (timing.tcl).

ConnectGuides: stop if global routing sent a net across the SRAM, and join
guides that the detailed router would find cut in two (odb_guides.py).

DetailedRouting: detailed routing that does not get stuck. If a few violations
are left in a crowded spot, the cells there move a little apart and their nets
are routed again, instead of trying the same spot until the time is up
(route.tcl). It takes care of the antenna rule in the same way.

IRDropReport: LibreLane's voltage drop report without a short that only exists
in the SRAM's abstract (irdrop.tcl).

LibreLane loads this file automatically (librelane_plugin_*). The "meta" block
in src/config.json puts ConnectGuides right before the detailed routing, and
every other step in place of the one of LibreLane that it is made from.
"""
import os
import re

from librelane.common import Path
from librelane.steps import OpenROAD, Step
from librelane.steps.odb import OdbpyStep

HERE = os.path.dirname(os.path.abspath(__file__))


@Step.factory.register()
class RepairDesign(OpenROAD.RepairDesignPostGPL):
    id = "Project.RepairDesign"
    name = "Repair Design (Post-Global Placement), fanout limit from the design"

    def run(self, state_in, **kwargs):
        limit = self.config["MAX_FANOUT_CONSTRAINT"]
        libs = {}
        for corner, files in self.config["CELL_LIBS"].items():
            libs[corner] = []
            for f in files:
                text, n = re.subn(r"default_max_fanout\s*:\s*[\d.]+", "default_max_fanout : %d" % limit, open(f).read())
                if n != 1:
                    raise RuntimeError("no default_max_fanout in %s" % f)
                out = os.path.join(self.step_dir, os.path.basename(f))
                with open(out, "w") as h:
                    h.write(text)
                libs[corner].append(Path(out))
        self.config = self.config.copy(CELL_LIBS=libs)
        return super().run(state_in, **kwargs)


class _NoChains:
    def get_script_path(self):
        return os.path.join(HERE, "timing.tcl")

    def run(self, state_in, **kwargs):
        kwargs, env = self.extract_env(kwargs)
        env["TIMING_SCRIPT"], env["TIMING_WIRES"] = self.timing_script, self.timing_wires
        env["LONG_WIRE_BUFFER"] = "sg13cmos5l_buf_8"
        return super().run(state_in, env=env, **kwargs)


@Step.factory.register()
class ResizerTimingPostCTS(_NoChains, OpenROAD.ResizerTimingPostCTS):
    id = "Project.ResizerTimingPostCTS"
    name = "Timing Repair (Post-Clock Tree Synthesis), Without Chains of Buffers"
    timing_script = "rsz_timing_postcts.tcl"
    timing_wires = "-placement"


@Step.factory.register()
class ResizerTimingPostGRT(_NoChains, OpenROAD.ResizerTimingPostGRT):
    id = "Project.ResizerTimingPostGRT"
    name = "Timing Repair (Post-Global Routing), Without Chains of Buffers"
    timing_script = "rsz_timing_postgrt.tcl"
    timing_wires = "-global_routing"


@Step.factory.register()
class ConnectGuides(OdbpyStep):
    id = "Project.ConnectGuides"
    name = "Check and Join Routing Guides"

    def get_script_path(self):
        return os.path.join(HERE, "odb_guides.py")


@Step.factory.register()
class DetailedRouting(OpenROAD.DetailedRouting):
    id = "Project.DetailedRouting"
    name = "Detailed Routing and Antenna Repair, With Room Where It Is Needed"
    config_vars = OpenROAD.DetailedRouting.config_vars + [v for v in OpenROAD._DRTAntennaRepair.config_vars
                                                          if v.name.startswith("DRT_ANTENNA")]

    def get_script_path(self):
        return os.path.join(HERE, "route.tcl")


@Step.factory.register()
class IRDropReport(OpenROAD.IRDropReport):
    id = "Project.IRDropReport"
    name = "IR Drop Report With the SRAM as Laid Out"

    def get_script_path(self):
        return os.path.join(HERE, "irdrop.tcl")
