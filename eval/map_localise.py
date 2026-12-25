#!/usr/bin/env python3
"""Localise the vehicle against the jacket's CAD model, with no position prior.

Pre-registered in docs/experiments/PREREG_map_localisation_20261225.md.

  map      likelihood field on a voxel grid: how close is a point to the CAD?
  query    the sonar returns of a time window, placed relative to the window's
           start with dead reckoning (motion, heading) and the depth sensor
  search   every (x, y) within 35 m of the jacket's axis, then refine the peaks

Ground truth is read only to score the answer (and to say which face it was).

    python3 eval/map_localise.py            all 24 missions (the primary run)
    python3 eval/map_localise.py BAG ...    some of them
    python3 eval/map_localise.py --width 10 --known-only --out FILE      secondary
"""
import argparse
import glob
import json
import os
import sys
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sonar_recon as sr                    # re-execs under the venv if needed
import structure_symmetry as ss
import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation as Rot

AXIS = np.array([ss.TURBINE_X, ss.TURBINE_Y])   # jacket axis, NED x, y
VOX = 0.125
LO = np.array([AXIS[0] - 20.0, AXIS[1] - 20.0, -1.0])
HI = np.array([AXIS[0] + 20.0, AXIS[1] + 20.0, 26.0])
SEARCH_R, COARSE, FINE = 35.0, 0.5, 0.125
SIG_COARSE, SIG_FINE = 0.5, 0.2
MAX_PTS, MIN_PTS = 700, 150
OUT = os.path.join(HERE, "figures", "map_localise.json")


# ------------------------------------------------------------------- map
def build_map(scn, rng, symmetric=False):
    """Two likelihood fields (coarse, fine) for one scenario's structure.

    symmetric=True drops every part that has no counterpart under a quarter
    turn about the axis: a drawing that leaves out the fittings (post hoc).
    """
    tris = []
    for e in ss.parse_scenario(os.path.join(ss.WS, "scenarios", scn + ".scn")):
        n = e["name"]
        if not (n == "Turbine2_base" or n == "Anode" or n.startswith("Face")):
            continue
        V, F = ss.load_obj(e["mesh"])
        V = V * e["scale"]
        V = V @ ss.rpy_matrix(*e["origin_rpy"]).T + e["origin_xyz"]
        V = V @ ss.rpy_matrix(*e["world_rpy"]).T + e["world_xyz"]
        tris.append(V[F])
    T = np.concatenate(tris)
    a, b, c = T[:, 0], T[:, 1], T[:, 2]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    pick = rng.choice(len(T), size=8_000_000, p=area / area.sum())
    u, v = rng.random(len(pick)), rng.random(len(pick))
    over = u + v > 1
    u[over], v[over] = 1 - u[over], 1 - v[over]
    S = a[pick] + u[:, None] * (b[pick] - a[pick]) + v[:, None] * (c[pick] - a[pick])
    shape = np.ceil((HI - LO) / VOX).astype(int)
    idx = np.floor((S - LO) / VOX).astype(int)
    idx = idx[np.all((idx >= 0) & (idx < shape), axis=1)]
    occ = np.zeros(shape, bool)
    occ[idx[:, 0], idx[:, 1], idx[:, 2]] = True
    d = distance_transform_edt(~occ).astype(np.float32) * VOX
    if symmetric:
        cells = np.argwhere(occ)
        rel = LO + (cells + 0.5) * VOX - np.array([AXIS[0], AXIS[1], 0.0])
        keep = np.ones(len(cells), bool)
        for deg in (90, 180, 270):
            turned = rotate(rel, deg) + np.array([AXIS[0], AXIS[1], 0.0])
            j = np.clip(((turned - LO) / VOX).astype(int), 0, shape - 1)
            keep &= d[j[:, 0], j[:, 1], j[:, 2]] <= 0.3
        occ[:] = False
        occ[tuple(cells[keep].T)] = True
        d = distance_transform_edt(~occ).astype(np.float32) * VOX
    fields = []
    for sig in (SIG_COARSE, SIG_FINE):
        L = np.exp(-0.5 * (d / sig) ** 2).astype(np.float32)
        # a zero shell, so that clipped (out-of-grid) indices score nothing
        L[0], L[-1], L[:, 0], L[:, -1], L[:, :, 0], L[:, :, -1] = 0, 0, 0, 0, 0, 0
        fields.append(L)
    return fields


def score(L, q, cand):
    """Mean likelihood of the points q shifted by each candidate (x, y)."""
    nx, ny, nz = L.shape
    iz = np.clip(((q[:, 2] - LO[2]) / VOX).astype(np.int32), 0, nz - 1)
    qx = (q[:, 0] - LO[0]).astype(np.float32)
    qy = (q[:, 1] - LO[1]).astype(np.float32)
    out = np.empty(len(cand), np.float32)
    for s in range(0, len(cand), 2000):
        cd = cand[s:s + 2000].astype(np.float32)
        ix = np.clip(((qx[None, :] + cd[:, :1]) / VOX).astype(np.int32), 0, nx - 1)
        iy = np.clip(((qy[None, :] + cd[:, 1:]) / VOX).astype(np.int32), 0, ny - 1)
        out[s:s + 2000] = L[ix, iy, iz[None, :]].mean(axis=1)
    return out


def coarse_grid():
    g = np.arange(-SEARCH_R, SEARCH_R + 1e-9, COARSE)
    X, Y = np.meshgrid(g, g, indexing="ij")
    keep = X ** 2 + Y ** 2 <= SEARCH_R ** 2
    return np.column_stack([X[keep], Y[keep]]) + AXIS


CAND = coarse_grid()


def localise(fields, q, n_peaks=8):
    """Best position for query q: coarse search everywhere, refine the peaks.

    Returns (score, position, runner-up score at least 3 m away).
    """
    sc = score(fields[0], q, CAND)
    peaks = []
    for i in np.argsort(sc)[::-1]:
        if all(np.hypot(*(CAND[i] - p)) >= 3.0 for p in peaks):
            peaks.append(CAND[i])
            if len(peaks) == n_peaks:
                break
    g = np.arange(-0.5, 0.5 + 1e-9, FINE)
    off = np.array([(a, b) for a in g for b in g])
    refined = []
    for p in peaks:
        c = p + off
        s = score(fields[1], q, c)
        k = int(np.argmax(s))
        refined.append((float(s[k]), c[k]))
    refined.sort(key=lambda r: -r[0])
    best_s, best_p = refined[0]
    second = next((s for s, p in refined[1:] if np.hypot(*(p - best_p)) >= 3.0), 0.0)
    return best_s, best_p, second


# ----------------------------------------------------------------- queries
def voxel_thin(q, rng, size=0.25):
    """One return per 25 cm cell, so a hovering vehicle does not count twice."""
    _, first = np.unique(np.floor(q / size).astype(np.int64), axis=0, return_index=True)
    q = q[first]
    if len(q) > MAX_PTS:
        q = q[rng.choice(len(q), MAX_PTS, replace=False)]
    return q


def windows(bag, width, rng):
    """(query points relative to the start position, true start position)."""
    tracks, _, scans = sr.read_bag(bag)
    truth, dr = tracks["truth"], tracks["dr"]
    tmin = max(truth.t[0], dr.t[0])
    tmax = min(truth.t[-1], dr.t[-1])
    pb, tt = sr.sonar_points(scans, tmin, tmax)
    for t0 in np.arange(tmin, tmax - width, width):
        m = (tt >= t0) & (tt < t0 + width)
        if m.sum() < MIN_PTS:
            continue
        pw = sr.project(dr, pb[m], tt[m])          # DR x, y; depth-sensor z
        anchor = dr.at(np.array([t0]))[0][0]
        q = pw - np.array([anchor[0], anchor[1], 0.0])
        q = voxel_thin(q, rng)
        if len(q) < MIN_PTS:
            continue
        yield float(t0 - truth.t[0]), q, truth.at(np.array([t0]))[0][0][:2]


def rotate(q, deg):
    return Rot.from_euler("z", deg, degrees=True).apply(q)


def run_bag(bag, fields, width, turns, rng, heading_error=0.0):
    rows = []
    for t, q, true_xy in windows(bag, width, rng):
        hyp = {}
        for turn in turns:
            a = turn + heading_error
            s, p, second = localise(fields, rotate(q, a) if a else q)
            hyp[turn] = dict(score=s, err=float(np.hypot(*(p - true_xy))),
                             second=second, xy=[float(p[0]), float(p[1])])
        rows.append(dict(t=t, n=len(q), hyp=hyp))
    return rows


def summarise(rows):
    """Success with heading; success and chosen face without it."""
    if not rows:
        return None
    known = [r["hyp"][0]["err"] < 1.0 for r in rows]
    out = dict(windows=len(rows), known_success=float(np.mean(known)),
               known_median_err=float(np.median([r["hyp"][0]["err"] for r in rows])))
    if len(rows[0]["hyp"]) > 1:
        win = [max(r["hyp"], key=lambda k: r["hyp"][k]["score"]) for r in rows]
        out["unknown_true_face"] = float(np.mean([w == 0 for w in win]))
        out["unknown_success"] = float(np.mean(
            [r["hyp"][w]["err"] < 1.0 for r, w in zip(rows, win)]))
    return out


def missions():
    """The 24 scored missions: the later flight where a unit was re-flown."""
    pick = {}
    for b in sorted(glob.glob(os.path.join(HERE, "..", "bags", "a50_*L[05]_seed*_2026*"))):
        parts = os.path.basename(b).split("_")
        if parts[1] in ("stkL0", "vetoL0", "stkL5"):
            pick[(parts[1], parts[2])] = b
    return [pick[k] for k in sorted(pick)]


_MAPS = {}


def one(job):
    """One mission; runs in a worker process, which keeps its maps."""
    bag, width, turns, heading_error, symmetric = job
    name = os.path.basename(os.path.normpath(bag))
    scn = "bluerov2_turbine_sym_l5" if "_stkL5_" in name else "bluerov2_turbine"
    if scn not in _MAPS:
        _MAPS[scn] = build_map(scn, np.random.default_rng(0), symmetric)
    rows = run_bag(bag, _MAPS[scn], width, turns, np.random.default_rng(0), heading_error)
    return name, dict(scenario=scn, summary=summarise(rows), rows=rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bags", nargs="*")
    ap.add_argument("--width", type=float, default=30.0, help="window, seconds")
    ap.add_argument("--known-only", action="store_true", help="skip the four turns")
    ap.add_argument("--heading-error", type=float, default=0.0,
                    help="degrees of heading error the search does not know about")
    ap.add_argument("--symmetric-map", action="store_true",
                    help="drop the fittings from the map (post hoc)")
    ap.add_argument("--jobs", type=int, default=5)
    ap.add_argument("--out", default=OUT)
    a = ap.parse_args()
    turns = (0,) if a.known_only else (0, 90, 180, 270)
    jobs = [(b, a.width, turns, a.heading_error, a.symmetric_map)
            for b in (a.bags or missions())]
    res = {}
    with Pool(a.jobs) as pool:
        for name, r in pool.imap_unordered(one, jobs):
            res[name] = r
            json.dump(res, open(a.out, "w"))
            s = r["summary"]
            line = "%-36s n=%3d  heading known %5.1f%%" % (name, s["windows"],
                                                          100 * s["known_success"])
            if not a.known_only:
                line += "  unknown: true face %5.1f%%, success %5.1f%%" % (
                    100 * s["unknown_true_face"], 100 * s["unknown_success"])
            print(line, flush=True)
    print("wrote", os.path.relpath(a.out), len(res), "missions")


if __name__ == "__main__":
    main()
