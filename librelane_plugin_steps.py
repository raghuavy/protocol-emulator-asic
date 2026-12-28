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


@Step.factory.register()
class ConnectGuides(OdbpyStep):
    id = "Project.ConnectGuides"
    name = "Check and Join Routing Guides"

    def get_script_path(self):
        return os.path.join(HERE, "odb_guides.py")


@Step.factory.register()
class IRDropReport(OpenROAD.IRDropReport):
    id = "Project.IRDropReport"
    name = "IR Drop Report With the SRAM as Laid Out"

    def get_script_path(self):
        return os.path.join(HERE, "irdrop.tcl")
