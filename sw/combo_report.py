#!/usr/bin/env python3
# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
"""
combo_report: collect the 32 design space builds (sw/combos.py) from GitHub
Actions and rank them.

    python3 sw/combo_report.py            status table and ranking (uses gh api)
    python3 sw/combo_report.py --json F   also write everything to F

A build counts as passing when the test, gds, precheck and gl_test jobs all
succeed and signoff has no setup or hold violations at the 25 MHz target.
Passing builds are ranked by how many probe gaps their options close (the
capabilities below, each shown by a test in test/test_v3_proto.py or
test/test_v3.py), then by cell area, then by worst setup slack.
"""

import json
import subprocess
import sys

REPO = "raghuavy/protocol-emulator-asic"
NAMES = ("cdr", "cpin", "crcsw", "idle", "fbuf")
F_CDR, F_CPIN, F_CRCSW, F_IDLE, F_FBUF = 1, 2, 4, 8, 16

# (capability, features it needs, the test that shows it)
CAPS = [
    ("USB receive at -5..+4% bit rate error (probe: +-0.25%)", F_CDR, "test_usb_cdr_tolerance"),
    ("CAN receive at +-5% bit rate error (probe: +-0.4%)", F_CDR, "test_can_cdr_tolerance"),
    ("10BASE-T TD- as the complement of TD+ on every clock (probe P2b)", F_CPIN | F_IDLE, "test_10base_t_cpin_idle"),
    ("10BASE-T TP_IDL right after the last bit (probe P2c)", F_CPIN | F_IDLE, "test_10base_t_cpin_idle"),
    ("USB host TX on one SM, D+ and D- from one OUT (frees an SM)", F_CPIN, "test_usb_tx_one_sm"),
    ("Frames past the 32 byte TX FIFO from the 128 byte buffer (probe P2e: 64 bytes)", F_FBUF, "test_10base_t_cpin_idle"),
    ("CAN arbitration retry from the buffer with no host refill", F_FBUF, "test_can_fbuf_retry"),
    ("Two CRCs (USB CRC5 and CRC16) in one pass, switched by the program", F_CRCSW, "test_crcsw_two_banks"),
]


def label(n):
    return "+".join(NAMES[i] for i in range(5) if n >> i & 1) or "v2 (no options)"


def gh(path, raw=False):
    cmd = ["gh", "api", path]
    if raw:
        cmd += ["-H", "Accept: application/vnd.github.raw"]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        return None
    return r.stdout if raw else json.loads(r.stdout)


def latest_runs(branch):
    d = gh("repos/%s/actions/runs?branch=%s&per_page=20" % (REPO, branch)) or {"workflow_runs": []}
    runs = {}
    for w in d["workflow_runs"]:
        if w["name"] not in runs:                      # newest first
            runs[w["name"]] = w
    return runs


def jobs(run):
    d = gh("repos/%s/actions/runs/%d/jobs" % (REPO, run["id"])) or {"jobs": []}
    return {j["name"]: j for j in d["jobs"]}


def metrics(branch):
    raw = gh("repos/%s/contents/pg_metrics.json?ref=res/%s" % (REPO, branch), raw=True)
    if not raw:
        return {}
    try:
        return json.loads(raw)
    except ValueError:
        return {}


def mget(m, key):
    """A metric by exact name, else the worst value over its corner variants."""
    if key in m:
        return m[key]
    vals = [v for k, v in m.items() if k.startswith(key + "__") and isinstance(v, (int, float))]
    if not vals:
        return None
    return min(vals) if key.endswith("__ws") else max(vals)


def collect():
    rows = []
    for n in range(32):
        br = "combo/c%02d" % n
        runs = latest_runs(br)
        row = {"n": n, "branch": br, "label": label(n), "jobs": {}}
        for wf in ("test", "gds"):
            if wf in runs:
                row["jobs"].update({k: (j["status"], j["conclusion"]) for k, j in jobs(runs[wf]).items()})
        met = metrics(br)
        m = met.get("metrics", {})
        row["metrics"] = {k: mget(m, k) for k in ("design__instance__area", "design__instance__utilization",
                                                  "timing__setup__ws", "timing__hold__ws",
                                                  "timing__setup_vio__count", "timing__hold_vio__count")}
        row["build"] = met.get("build")
        rows.append(row)
    return rows


def judge(row):
    j = row["jobs"]
    need = ("test", "gds", "precheck", "gl_test")
    states = [j.get(k, (None, None)) for k in need]
    if any(s[0] != "completed" for s in states):
        row["verdict"] = "running" if j else "not started"
        return row
    m = row["metrics"]
    fails = [k for k, s in zip(need, states) if s[1] != "success"]
    sv, hv = m.get("timing__setup_vio__count"), m.get("timing__hold_vio__count")
    if sv:
        fails.append("%s setup violations" % sv)
    if hv:
        fails.append("%s hold violations" % hv)
    row["verdict"] = "pass" if not fails else "fail: " + ", ".join(fails)
    row["caps"] = [c for c, f, _t in CAPS if row["n"] & f == f]
    return row


def rank(rows):
    ok = [r for r in rows if r["verdict"] == "pass"]
    return sorted(ok, key=lambda r: (-len(r["caps"]),
                                     r["metrics"].get("design__instance__area") or 1e12,
                                     -(r["metrics"].get("timing__setup__ws") or -1e9)))


def main():
    rows = [judge(r) for r in collect()]
    for r in rows:
        m = r["metrics"]
        print("c%02d %-26s %-40s area %-10s setup ws %-8s hold ws %s"
              % (r["n"], r["label"], r["verdict"][:40], m.get("design__instance__area"),
                 m.get("timing__setup__ws"), m.get("timing__hold__ws")))
    best = rank(rows)
    print()
    for k, r in enumerate(best[:10]):
        print("%2d. c%02d %-26s %d of %d capabilities, area %s, setup ws %s"
              % (k + 1, r["n"], r["label"], len(r["caps"]), len(CAPS),
                 r["metrics"].get("design__instance__area"), r["metrics"].get("timing__setup__ws")))
    if "--json" in sys.argv:
        json.dump(rows, open(sys.argv[sys.argv.index("--json") + 1], "w"), indent=1)


if __name__ == "__main__":
    main()
