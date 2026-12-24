# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
Design space of the v3 options: one branch per FEATURES value.

    python3 sw/combos.py make [base]    create combo/c00 .. combo/c31 from base (default v3)
    python3 sw/combos.py names          list them

Each branch sets the FEATURES default in src/project.v, uses
sw/combo_gds.yaml as its gds workflow (no Pages viewer, metrics pushed to
res/<branch>) and drops the docs workflow. Order does not matter for a set of
options, so the 5 options give 2^5 = 32 builds.
"""

import os
import re
import subprocess
import sys

NAMES = ["cdr", "cpin", "crcsw", "idle", "fbuf"]


def label(n):
    on = [NAMES[b] for b in range(5) if n >> b & 1]
    return "+".join(on) if on else "v2 baseline"


def branch(n):
    return "combo/c%02d" % n


def git(*args, cwd):
    return subprocess.run(["git"] + list(args), cwd=cwd, check=True,
                          capture_output=True, text=True).stdout


def make(base="v3"):
    repo = subprocess.run(["git", "rev-parse", "--show-toplevel"], check=True,
                          capture_output=True, text=True).stdout.strip()
    tmp = os.path.join(repo, "..", "pe-combos")
    if not os.path.isdir(tmp):
        git("worktree", "add", "-q", "--detach", tmp, base, cwd=repo)
    wf = open(os.path.join(repo, "sw", "combo_gds.yaml")).read()
    for n in range(32):
        git("checkout", "-q", "-B", branch(n), base, cwd=tmp)
        p = os.path.join(tmp, "src", "project.v")
        s = open(p).read()
        s2 = re.sub(r"parameter \[4:0\] FEATURES = 5'b00000",
                    "parameter [4:0] FEATURES = 5'd%d" % n, s)
        assert s2 != s or n == 0
        open(p, "w").write(s2 if n else s.replace("5'b00000", "5'd0"))
        open(os.path.join(tmp, ".github", "workflows", "gds.yaml"), "w").write(wf)
        docs = os.path.join(tmp, ".github", "workflows", "docs.yaml")
        if os.path.exists(docs):
            os.remove(docs)
        git("add", "-A", cwd=tmp)
        git("commit", "-q", "-m", "Design space build %02d: %s" % (n, label(n)), cwd=tmp)
        print(branch(n), label(n))
    git("checkout", "-q", "--detach", base, cwd=tmp)


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "make":
        make(*sys.argv[2:3])
    else:
        for n in range(32):
            print(branch(n), label(n))
