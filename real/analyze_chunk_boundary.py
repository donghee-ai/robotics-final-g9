# 행동 묶음 경계 분석 (100k, chunk 100 = 25 Hz에서 4 s). 입력: backup/ 의 본평가 rollout 데이터셋 18회
# 출력: 묶음경계.json (보고서 build.py 가 읽음)
#  - 경계(프레임 % 100 == 0)와 묶음 안의 관절 목표 변화량 |Δa| 비교 (팔 관절 5개, 도, 프레임당)
#  - 회차별 첫 파지 시작 시각(그리퍼 상태 기준)과 12 s 경계의 |Δa|
import glob, json, os, numpy as np, pyarrow.parquet as pq

HERE = os.path.dirname(os.path.abspath(__file__))
B = os.path.join(HERE, "backup", "rollout_final_g9_")
# 평가기록.md 의 회차 대응 (run → [(회차, 위치, 첫 파지 성공)])
FIRST_OK = {"3", "4", "5", "6", "9", "10", "11", "12"}
RUNS = {"main_p1r": [("1", "①"), ("2", "①")],
        "main_rest2": [(str(i + 3), p) for i, p in enumerate("②②③③④④⑤⑤⑥⑥ⓐⓑⓑ")],
        "main_new3": [("16", "ⓐ"), ("17", "ⓑ")],
        "main_a3": [("18", "ⓐ")]}
OPEN = 25.0  # gripper.pos: 이보다 크면 열림


def load(run):
    d = glob.glob(B + run + "_ck100000_*")[0]
    t = pq.read_table(glob.glob(d + "/data/*/*.parquet")[0]).to_pydict()
    ep = np.array(t["episode_index"]); a = np.array(t["action"]); s = np.array(t["observation.state"])
    return {e: (a[ep == e], s[ep == e], np.array(t["frame_index"])[ep == e]) for e in np.unique(ep)}


jb, ji, trials, traces = [], [], [], {}
for run, lst in RUNS.items():
    eps = load(run)
    for e, (no, pos) in enumerate(lst):
        a, s, fi = eps[e]
        assert (np.diff(fi) == 1).all(), "프레임 누락"
        da = np.linalg.norm(np.diff(a[:, :5], axis=0), axis=1)  # da[k-1] = |a[k] - a[k-1]|
        k = np.arange(1, len(a))
        jb += da[k % 100 == 0].tolist(); ji += da[k % 100 != 0].tolist()
        g = s[:, 5]; i0 = int(np.argmax(g > OPEN)); i1 = i0 + int(np.argmax(g[i0:] < 20))
        assert 200 <= i1 < 300, f"{no}: 첫 파지가 8~12 s 묶음 밖"
        trials.append({"no": no, "pos": pos, "first_ok": no in FIRST_OK, "close_s": round(i1 / 25, 2),
                       "jump12": round(float(da[299]), 1)})
        if no in ("11", "15"):
            traces[no] = [round(float(v), 2) for v in da]

jb, ji = np.array(jb), np.array(ji)
ok = [t["jump12"] for t in trials if t["first_ok"]]; ng = [t["jump12"] for t in trials if not t["first_ok"]]
assert len(trials) == 18 and len(ok) == 8 and max(ok) < min(ng)
out = {"boundary": {"n": len(jb), "mean": round(float(jb.mean()), 2), "median": round(float(np.median(jb)), 2)},
       "inside": {"n": len(ji), "mean": round(float(ji.mean()), 2), "median": round(float(np.median(ji)), 2),
                  "p99": round(float(np.percentile(ji, 99)), 2)},
       "over_p99": int((jb > np.percentile(ji, 99)).sum()),
       "trials": trials, "traces": traces}
json.dump(out, open(os.path.join(HERE, "묶음경계.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
print({k: v for k, v in out.items() if k not in ("trials", "traces")})
print("첫 파지 성공 12 s 경계", sorted(ok), "실패", sorted(ng))
