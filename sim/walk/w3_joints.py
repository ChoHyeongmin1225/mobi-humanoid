"""W3 덧붙임: 조합 정책을 속도 스윕과 같은 방법(판정 모델, 무작위화 없음)으로 다시 걸려, 다리 관절마다 서보를 얼마나 쓰는지 남긴다.
스윕 결과에는 '가장 오래 포화한 관절 하나'만 남아 있어(팔이 걸린다) 고관절 피치·무릎이 실제로 한계에 걸리는지 볼 수 없다 — 가설 H4의 앞 절반이 서 있는 자리.
관절 토크 RMS는 단계 3 토크 게이트의 연속 한도(기준 전압 스톨 × actuation.continuous_frac — sim.stage3.servo.cont_limit)로 나눈 비도 같이 적는다.
명령은 학습 범위 안(0.25·0.30·0.35·0.45)과 밖(0.50·0.55·0.60 — 참고)을 같이 돈다(스스로 정한 것 107). 0.25는 실제 0.30 m/s 자리를 아래에서 받치는 점이다
(명령 0.30에 이미 0.30 m/s를 넘게 내는 정책이 있다).
평가 코드는 그대로 쓴다(Runner · metrics.analyze — 읽기만). 결과는 out/reports/walk_w3_joints.json.

    python -m sim.walk.w3_joints [--jobs 8] [--match 정규식]     # 정책 42개 × 명령 7개, 2분쯤
    python -m sim.walk.w3_joints table                          # 요인 수준마다의 표만 다시
"""
import json
import multiprocessing as mp
import re
import sys
import time
from pathlib import Path

from cad import ROOT

REP = ROOT / "out" / "reports"
NAME = r"B5_(flat|rocker|toe|sole[a-z]|plate)(66)?_(R3|W1|W2)_s(\d+)"          # sole[a-z] = 실제 발판에 맞춘 굴림 발바닥 후보(params rl.soles), plate = 설계 발판
LEG = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")


def job(args) -> dict:
    name, vx, seconds = args
    import numpy as np
    from sim import walk
    from sim.stage3.servo import cont_limit, servo_params
    from sim.walk import metrics, w2
    from sim.walk.policy import Runner
    sp = w2.spec_of(name)
    P = walk.robot_params()
    opt = P.stage3.options[sp["option"]]
    kind = {j: dict(opt.servos).get(j, opt.default) for j in LEG}
    r = Runner(w2.RL / name, xml_path=w2.judge_xml(sp["foot"]))
    ok, lg = r.run(vx, seconds=seconds, phone=False)
    row = {"run": name, "vx": vx, "fell": not ok}
    if not ok:
        return row
    m = metrics.analyze(lg, walk.cfg()["metrics"])
    row["speed"] = round(float(m.get("speed") or 0.0), 4)
    n = max(len(r.sim.log_t), 1)
    clip = {j: float(c) / n for j, c in zip(r.sim.joints, r.sim.clip_steps)}
    sv = m.get("servo") or {}
    out = {}
    for j in LEG:
        e = {}
        for side in ("l", "r"):
            v = sv.get(f"{side}_{j}")
            if not v:
                continue
            for k in ("speed_ratio_max", "use_max", "load_max", "sat_ratio", "margin", "torque_rms", "torque_max"):
                if v.get(k) is not None:
                    e.setdefault(k, []).append(float(v[k]))
            for ph in ("stance", "swing"):
                if v.get(ph):
                    e.setdefault(f"{ph}_sat", []).append(float(v[ph]["sat_ratio"]))
                    e.setdefault(f"{ph}_speed", []).append(float(v[ph]["speed_ratio_max"]))
            e.setdefault("clip", []).append(clip.get(f"{side}_{j}", 0.0))
        out[j] = {k: round(float(np.mean(x)), 4) for k, x in e.items()}             # 좌우 평균
        if "torque_rms" in out[j]:
            out[j]["kind"] = kind[j]
            out[j]["rms_ratio"] = round(out[j]["torque_rms"] / cont_limit(P, kind[j]), 4)          # 단계 3 게이트: RMS ≤ 연속 한도
            out[j]["peak_ratio"] = round(out[j]["torque_max"] / float(servo_params(P, kind[j])["peak_lim"]), 4)
    row["joints"] = out
    row["arm_clip"] = round(float(np.mean([clip.get(f"{s}_shoulder_pitch", 0.0) for s in ("l", "r")])), 4)
    return row


def main():
    arg = lambda k, d: sys.argv[sys.argv.index(k) + 1] if k in sys.argv else d
    jobs = int(arg("--jobs", 4))
    speeds = [float(x) for x in arg("--speeds", "0.25,0.30,0.35,0.45,0.50,0.55,0.60").split(",")]
    match = arg("--match", NAME)
    out = Path(arg("--out", REP / "walk_w3_joints.json"))
    from sim import walk
    from sim.walk import w2
    names = sorted(p.parent.name for p in w2.RL.glob("B5_*/policy.json") if re.fullmatch(NAME, p.parent.name) and re.fullmatch(match, p.parent.name))
    for f in sorted({w2.spec_of(n)["foot"] for n in names}):
        w2.judge_xml(f)
    secs = float(walk.cfg()["w2"]["sweep_seconds"])
    tasks = [(n, v, secs) for n in names for v in speeds]
    t0 = time.time()
    with mp.get_context("spawn").Pool(jobs) as pool:
        rows = pool.map(job, tasks, chunksize=1)
    out.write_text(json.dumps({"rows": rows, "speeds": speeds, "seconds": secs}, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[joints] {len(rows)}번 {time.time() - t0:.0f}s → {out}")
    return out


def table(path=None):
    """서보 구성마다(조합 평균): 다리 관절의 토크 포화 시간(%)·속도 비 최대(|ω| ÷ 무부하 속도)."""
    d = json.loads(Path(path or REP / "walk_w3_joints.json").read_text(encoding="utf-8"))
    rows = [r for r in d["rows"] if not r.get("fell")]
    for vx in d["speeds"]:
        print(f"\n== 명령 {vx:.2f} m/s — 좌우 평균, 조합 평균(조합마다 씨앗 평균 → 같은 무게)")
        for fac, idx, lvs in (("서보 구성", 3, ("R3", "W1", "W2")), ("발", 1, ("flat", "rocker", "toe")), ("발 간격", 2, (None, "66"))):
            for lv in lvs:
                cells = {}
                for r in rows:
                    m = re.fullmatch(NAME, r["run"])
                    if abs(r["vx"] - vx) > 1e-6 or m.group(idx) != lv:
                        continue
                    cells.setdefault((m.group(3), m.group(1), m.group(2)), []).append(r)
                if not cells:
                    continue
                avg = lambda f: sum(sum(f(r) for r in rs) / len(rs) for rs in cells.values()) / len(cells)
                txt = " · ".join(f"{j} 포화 {100 * avg(lambda r, j=j: r['joints'][j].get('clip', 0.0)):.0f}% RMS비 {avg(lambda r, j=j: r['joints'][j].get('rms_ratio', 0.0)):.2f}"
                                 for j in ("hip_pitch", "knee", "ankle_pitch", "hip_roll"))
                print(f"  {fac} {lv or '83'} (조합 {len(cells)}) 실제 {avg(lambda r: r['speed']):.3f} m/s | {txt} | 팔 포화 {100 * avg(lambda r: r['arm_clip']):.0f}%")


if __name__ == "__main__":
    if "table" in sys.argv:
        table(sys.argv[sys.argv.index("--out") + 1] if "--out" in sys.argv else None)
    else:
        table(main())
