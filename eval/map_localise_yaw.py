#!/usr/bin/env python3
"""Post hoc: can the sonar-to-CAD match recover a heading error itself?

The pre-registered runs showed that a heading error the search does not know
about becomes a position error (range x angle). Here the search also tries
heading corrections, with a 10 degree error injected. Every 10th window of the
24 missions. See docs/experiments/PREREG_map_localisation_20261225.md.

    python3 eval/map_localise_yaw.py
"""
import json
import os
import sys
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import map_localise as ml                     # re-execs under the venv if needed
import numpy as np

ERROR, EVERY = 10.0, 10
OUT = os.path.join(ml.HERE, "figures", "map_localise_yaw.json")
_MAPS = {}


def best(fields, q, corrections):
    """(score, position, correction) with the highest score."""
    out = []
    for c in corrections:
        s, p, _ = ml.localise(fields, ml.rotate(q, ERROR + c))
        out.append((s, p, float(c)))
    return max(out, key=lambda r: r[0])


def one(bag):
    name = os.path.basename(bag)
    scn = "bluerov2_turbine_sym_l5" if "_stkL5_" in name else "bluerov2_turbine"
    if scn not in _MAPS:
        _MAPS[scn] = ml.build_map(scn, np.random.default_rng(0))
    rows = []
    for k, (t, q, xy) in enumerate(ml.windows(bag, 30.0, np.random.default_rng(0))):
        if k % EVERY:
            continue
        coarse = best(_MAPS[scn], q, np.arange(-20.0, 20.1, 2.5))[2]
        s, p, c = best(_MAPS[scn], q, coarse + np.arange(-2.0, 2.1, 0.5))
        rows.append(dict(t=t, scenario=scn, err=float(np.hypot(*(p - xy))),
                         heading_left=ERROR + c))
    return name, rows


if __name__ == "__main__":
    res = {}
    with Pool(5) as pool:
        for name, rows in pool.imap_unordered(one, ml.missions()):
            res[name] = rows
            json.dump(res, open(OUT, "w"))
    R = [r for v in res.values() for r in v]
    for lab, sel in (("stock", "bluerov2_turbine"), ("L5", "bluerov2_turbine_sym_l5")):
        rr = [r for r in R if r["scenario"] == sel]
        e = np.array([r["err"] for r in rr])
        h = np.abs([r["heading_left"] for r in rr])
        print("%-5s %3d windows: within 1 m %5.1f%% (median %.2f m), heading left %.1f deg median, %.1f p95"
              % (lab, len(rr), 100 * np.mean(e < 1), np.median(e), np.median(h), np.percentile(h, 95)))
