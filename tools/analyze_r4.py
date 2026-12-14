"""R4 tracking analysis: leader command vs Isaac Sim joint states from tools/record_joints.py.
usage: python3 tools/analyze_r4.py <joints.csv> [skip_s=1] [--leader <tap.csv>]
Prints command rate, per-joint ranges, the delay that best aligns state to command, and per-joint RMS after alignment.
With --leader (tools/udp_tap.py log): leader packet stats (rate, seq gaps, inter-arrival jitter, read->tap transport) and
the end-to-end chain leader -> teleop command -> sim state (delays by best alignment, RMS per joint).
"""
import bisect
import csv
import math
import os
import statistics
import sys
import xml.etree.ElementTree as ET

J = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
args = sys.argv[1:]
leader_csv = None
if "--leader" in args:
    i = args.index("--leader")
    leader_csv = args[i + 1]
    del args[i:i + 2]
rows = list(csv.DictReader(open(args[0])))
skip = float(args[1]) if len(args) > 1 else 1.0
MAX_LAG_MS = 1500
cmd = [(float(r["wall"]), [float(r[j]) for j in J]) for r in rows if r["kind"] == "cmd"]
st = [(float(r["wall"]), [float(r[j]) for j in J]) for r in rows if r["kind"] == "state"]
print("modes seen:", sorted({r["mode"] for r in rows if r["kind"] == "mode"}))
t0 = cmd[0][0]
print("command %.1f Hz over %.1f s, state %.1f Hz" % (len(cmd) / (cmd[-1][0] - t0), cmd[-1][0] - t0,
                                                    len(st) / (st[-1][0] - st[0][0])))


def sampler(series):
    ts = [t for t, _ in series]

    def at(t, k):
        i = bisect.bisect_left(ts, t)
        if i <= 0:
            return series[0][1][k]
        if i >= len(ts):
            return series[-1][1][k]
        (t1, a), (t2, b) = series[i - 1], series[i]
        return a[k] + (b[k] - a[k]) * (t - t1) / (t2 - t1)
    return at, ts[0], ts[-1]


def errs(ref, out, lag, ks):
    at, a, b = ref
    return [v[k] - at(t - lag, k) for t, v in out if t - lag >= a + skip and t <= b for k in ks]


def best_lag(ref, out):
    ms = min(range(0, MAX_LAG_MS + 1, 10), key=lambda m: sum(e * e for e in errs(ref, out, m / 1000, range(5))))
    return ms, (" (AT SEARCH LIMIT: real delay may be larger)" if ms >= MAX_LAG_MS else "")


def report(name, ref, out, series_for_range):
    ms, note = best_lag(ref, out)
    print(f"{name}: delay {ms} ms (best alignment){note}")
    for k, j in enumerate(J):
        c = [v[k] for _, v in series_for_range]
        e = errs(ref, out, ms / 1000, [k])
        rms = math.degrees(math.sqrt(sum(x * x for x in e) / len(e))) if e else float("nan")
        mx = math.degrees(max(abs(x) for x in e)) if e else float("nan")
        span = math.degrees(max(c) - min(c))
        flag = "" if span >= 10 else "   (moved < 10 deg: RMS not meaningful)"
        print(f"  {j:14s} {math.degrees(min(c)):7.1f} .. {math.degrees(max(c)):6.1f} deg   "
              f"RMS {rms:.2f}  max {mx:.2f} deg{flag}")
    return ms


cmd_ref = sampler(cmd)
lag_cs = report("teleop command -> sim state", cmd_ref, st, cmd)

if leader_csv:
    root = os.environ.get("ROBOTICS_FINAL_ROOT", os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
    lim = {}
    for jn in ET.parse(os.path.join(root, "third_party/SO-ARM100/Simulation/SO101/so101_new_calib.urdf")).getroot():
        if jn.tag == "joint" and jn.get("name") in J:
            e = jn.find("limit")
            lim[jn.get("name")] = (float(e.get("lower")), float(e.get("upper")))
    lrows = list(csv.DictReader(open(leader_csv)))
    # same mapping as so101_teleop defaults (signs +1, offsets 0, gripper -10..100 deg), clamped to the URDF limits
    def to_rad(r):
        q = [math.radians(float(r[j])) for j in J[:5]] + [math.radians(-10 + 110 * float(r["gripper"]) / 100)]
        return [min(lim[j][1], max(lim[j][0], v)) for j, v in zip(J, q)]
    led_all = [(float(r["wall"]), to_rad(r)) for r in lrows]
    # joint ranges and errors only over the window the joint recorder covered (+1 s before it for the delay search)
    w0, w1 = cmd[0][0] - MAX_LAG_MS / 1000 - 1, cmd[-1][0]
    led = [x for x in led_all if w0 <= x[0] <= w1]
    moved_out = [x for x in led_all if not w0 <= x[0] <= w1 and
                 any(abs(a - b) > math.radians(10) for a, b in zip(x[1], led_all[0][1]))]
    if moved_out:
        print("WARNING: the leader moved > 10 deg outside the joint recording window: that motion is not analyzed")
    walls = [t for t, _ in led_all]
    seqs = [int(r["seq"]) for r in lrows]
    gaps = [b - a for a, b in zip(walls, walls[1:])]
    lost = sum(max(0, b - a - 1) for a, b in zip(seqs, seqs[1:]))
    transport = [(float(r["wall"]) - float(r["t"])) * 1000 for r in lrows]
    print()
    print("leader packets: %d over %.1f s = %.1f Hz, lost (seq gaps) %d (%.2f %%)" % (
        len(led_all), walls[-1] - walls[0], (len(led_all) - 1) / (walls[-1] - walls[0]), lost, 100 * lost / (seqs[-1] - seqs[0] + 1)))
    print("  inter-arrival ms: mean %.1f  sd %.1f  p99 %.1f  max %.1f   (> 300 ms teleop timeout: %d)" % (
        1000 * statistics.mean(gaps), 1000 * statistics.pstdev(gaps), 1000 * sorted(gaps)[int(0.99 * len(gaps))],
        1000 * max(gaps), sum(g > 0.3 for g in gaps)))
    print("  servo read -> UDP receive ms: mean %.1f  p99 %.1f  max %.1f  (includes the 6-servo read sweep)" % (
        statistics.mean(transport), sorted(transport)[int(0.99 * len(transport))], max(transport)))
    led_ref = sampler(led)
    print()
    lag_lc = report("leader -> teleop command", led_ref, cmd, led)
    print()
    lag_ls = report("leader -> sim state (end to end)", led_ref, st, led)
    print()
    print(f"chain: leader -> command {lag_lc} ms, command -> state {lag_cs} ms, leader -> state {lag_ls} ms")
