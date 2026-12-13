"""Print one line per trial result: results/<id>.json"""
import json, sys, os
root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results")
for tid in sys.argv[1:]:
    r = json.load(open(os.path.join(root, tid + ".json")))
    sp = r.get("stop_pose") or {}
    st = [e["value"] for e in r["events"] if e["key"] == "line_status"]
    ms = [e["value"] for e in r["events"] if e["key"] == "mission_state"]
    print(tid, "start", r.get("start"), "TIMEOUT" if r["timed_out"] else "", "dev_m", r["max_line_deviation_m"],
          "stop_err(along,lat,yaw)", sp.get("err_along_m"), sp.get("err_lateral_m"), sp.get("err_yaw_deg"),
          "cube_in_bin", r.get("cube_in_bin"), "line:", ">".join(st), ("mission: " + ">".join(ms)) if ms else "", r.get("phase_times_s") or "")
