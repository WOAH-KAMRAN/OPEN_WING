#!/usr/bin/env python3
"""Monte Carlo runner for the OpenWing SITL.

Runs every scenario over many seeds and optional "variants" (extra `set` lines that make the
world less ideal), then reports pass rates and flight/estimation metrics per scenario.

    python3 tools/montecarlo.py                       # nominal, 20 seeds
    python3 tools/montecarlo.py --seeds 50 --variants nominal gps1hz trim vibration
    python3 tools/montecarlo.py --only 03 13 --json out/mc.json

A single scenario run is deterministic per seed, so any failing (scenario, variant, seed) can be
replayed with:  ./build/openwing_sim -s <seed> <scenario>  (after applying the variant's lines).
"""
import argparse
import concurrent.futures as cf
import csv
import json
import math
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(HERE)
BIN = os.path.join(SIM, "build", "openwing_sim")

# Extra scenario lines per variant. Applied after the scenario's own `set` lines (later wins).
VARIANTS = {
    "nominal": [],
    # What the current firmware really gets: it never configures the GPS, u-blox default is 1 Hz.
    "gps1hz": ["set gps_rate 1"],
    # Out-of-trim airframe: the attitude loops have no integrator, so trim errors show up.
    "trim": ["set servo_trim ele 40", "set servo_trim ail 30", "set cg_shift 0.02"],
    # Poorly isolated flight controller: 3x the default vibration.
    "vibration": ["set vibration 1.0"],
    # Gyro with large turn-on bias (cheap clone): tests the boot calibration.
    "gyrobias": ["set gyro_bias 4"],
}

# Scenarios that do not fly (ground / logic checks): only run nominal.
GROUND_ONLY = ("06_", "07_", "10_")


def apply_variant(path, lines, seed):
    with open(path) as f:
        src = f.read().split("\n")
    out, inserted = [], False
    for l in src:
        if l.startswith("seed "):
            l = f"seed {seed}"
        out.append(l)
        if not inserted and (l.startswith("set ") or l.startswith("seed ")):
            pass
    # insert variant lines right before the first timed action
    for i, l in enumerate(out):
        if l.startswith("at ") or l.startswith("when "):
            out[i:i] = lines
            inserted = True
            break
    if not inserted:
        out += lines
    return "\n".join(out)


def fnum(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float("nan")


def metrics(outdir):
    m = {}
    try:
        with open(os.path.join(outdir, "log.csv")) as f:
            rows = list(csv.DictReader(f))
    except OSError:
        return m
    fly = [r for r in rows if fnum(r.get("armed")) == 1 and fnum(r.get("alt")) > 3]
    if fly:
        er = [fnum(r["est_roll"]) - fnum(r["roll"]) for r in fly]
        ep = [fnum(r["est_pitch"]) - fnum(r["pitch"]) for r in fly]
        ea = [fnum(r["est_alt"]) - fnum(r["alt"]) for r in fly]
        er = [((e + 180) % 360) - 180 for e in er]
        rms = lambda v: math.sqrt(sum(x * x for x in v) / len(v))
        m["roll_err_rms"] = rms(er)
        m["roll_err_max"] = max(abs(x) for x in er)
        m["pitch_err_rms"] = rms(ep)
        m["pitch_err_max"] = max(abs(x) for x in ep)
        m["alt_err_max"] = max(abs(x) for x in ea)
        m["max_bank"] = max(abs(fnum(r["roll"])) for r in fly)
        m["min_airspeed"] = min(fnum(r["airspeed"]) for r in fly if fnum(r["alt"]) > 10) if any(
            fnum(r["alt"]) > 10 for r in fly) else float("nan")
        m["flight_time"] = fnum(fly[-1]["t"]) - fnum(fly[0]["t"])
        # mean |surface| in level stabilised flight: a trim indicator (no integrator)
        lvl = [r for r in fly if fnum(r["mode"]) in (1, 2) and abs(fnum(r["roll"])) < 5]
        if lvl:
            m["ele_mean_level"] = sum(fnum(r["out_ele"]) for r in lvl) / len(lvl)
            m["pitch_mean_level"] = sum(fnum(r["pitch"]) for r in lvl) / len(lvl)
    # landing: where did the aircraft stop
    last = rows[-1] if rows else None
    if last:
        m["end_dist_home"] = math.hypot(fnum(last["north"]), fnum(last["east"]))
        m["end_alt"] = fnum(last["alt"])
        m["end_armed"] = fnum(last["armed"])
    return m


def run_one(job):
    scn, variant, seed, workdir = job
    name = os.path.basename(scn)[:-4]
    tag = f"{name}__{variant}__{seed}"
    path = os.path.join(workdir, tag + ".scn")
    with open(path, "w") as f:
        f.write(apply_variant(scn, VARIANTS[variant], seed))
    outdir = os.path.join(workdir, tag)
    p = subprocess.run([BIN, "-q", "--no-report", "-o", outdir, path], capture_output=True, text=True)
    verdict = (p.stdout.strip().split("\n") or ["?"])[-1].split(" ")[0]
    res = {"scenario": name, "variant": variant, "seed": seed, "code": p.returncode, "verdict": verdict}
    try:
        with open(os.path.join(outdir, "summary.json")) as f:
            s = json.load(f)
        res["crashed"] = s.get("crashed", False)
        res["crash_reason"] = s.get("crash_reason", "")
        res["failed_asserts"] = [a["source"] + " | " + a.get("detail", "") for a in s.get("asserts", []) if not a.get("passed")]
    except (OSError, ValueError):
        res["failed_asserts"] = ["no summary"]
    res.update(metrics(outdir))
    if res["verdict"] in ("PASS", "XPASS"):  # keep failures for inspection, save disk otherwise
        for f in ("log.csv", "console.log", "events.log"):
            try:
                os.remove(os.path.join(outdir, f))
            except OSError:
                pass
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--variants", nargs="+", default=["nominal"], choices=list(VARIANTS))
    ap.add_argument("--only", nargs="*", help="scenario name substrings")
    ap.add_argument("--jobs", type=int, default=os.cpu_count())
    ap.add_argument("--json", help="write all results here")
    a = ap.parse_args()

    if subprocess.run(["make", "-s", "-C", SIM, "build/openwing_sim"]).returncode:
        sys.exit("build failed")
    scns = sorted(os.path.join(SIM, "scenarios", f) for f in os.listdir(os.path.join(SIM, "scenarios")) if f.endswith(".scn"))
    if a.only:
        scns = [s for s in scns if any(o in os.path.basename(s) for o in a.only)]

    work = tempfile.mkdtemp(prefix="owmc_")
    jobs = []
    for s in scns:
        for v in a.variants:
            if v != "nominal" and os.path.basename(s).startswith(GROUND_ONLY):
                continue
            for seed in range(1, a.seeds + 1):
                jobs.append((s, v, seed, work))
    print(f"{len(jobs)} runs on {a.jobs} workers ...", file=sys.stderr)
    results = []
    with cf.ProcessPoolExecutor(a.jobs) as ex:
        for i, r in enumerate(ex.map(run_one, jobs)):
            results.append(r)
            if (i + 1) % 50 == 0:
                print(f"  {i + 1}/{len(jobs)}", file=sys.stderr)

    # table
    def agg(rs, k, f=max):
        v = [r[k] for r in rs if k in r and not math.isnan(r[k])]
        return f(v) if v else float("nan")
    mean = lambda v: sum(v) / len(v)
    print(f"\n{'scenario':34s} {'variant':10s} {'pass':>7s} {'crash':>6s} {'rollRMS':>8s} {'rollMax':>8s} {'pitchMax':>8s} {'altErrMax':>9s}")
    keys = sorted({(r["scenario"], r["variant"]) for r in results}, key=lambda k: (k[0], list(VARIANTS).index(k[1])))
    for sc, v in keys:
        rs = [r for r in results if r["scenario"] == sc and r["variant"] == v]
        ok = sum(r["code"] in (0, 3) and r["verdict"] in ("PASS", "XPASS") for r in rs)
        cr = sum(bool(r.get("crashed")) for r in rs)
        print(f"{sc[:34]:34s} {v:10s} {ok:3d}/{len(rs):<3d} {cr:6d} {agg(rs, 'roll_err_rms', mean):8.2f} "
              f"{agg(rs, 'roll_err_max'):8.1f} {agg(rs, 'pitch_err_max'):8.1f} {agg(rs, 'alt_err_max'):9.1f}")
    if a.json:
        with open(a.json, "w") as f:
            json.dump(results, f, indent=1)
        print(f"\nresults: {a.json}", file=sys.stderr)
    print(f"run directories: {work}", file=sys.stderr)


if __name__ == "__main__":
    main()
