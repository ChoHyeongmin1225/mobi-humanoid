"""단계 3.7 영상 4개(SPEC v1.15 11장 3.7 ⑧) — 판정 모델(부품끼리 닿음, 관절 정지턱 = 스프링·구속, 1호기 어림 폰)로 찍는다.

① 끄기 자세에서 토크 끔(밀기 없음)  ② 끄기 자세에서 토크 끔 + 앞으로 밀기  ③ 서 있다 전원이 끊김(밀기 없음)
④ 앞으로 넘어짐 + 목 반사(params safety.fall — 기울기 45°에서 목 반사).

    python -m sim.stage3.video37 all            # 약 5분 → out/videos/37_*.mp4(커밋 안 함), docs/reports/stage37_videos/*.png(장면 4장),
                                                #   out/reports/stage37_videos.json
    python -m sim.stage3.video37 one 이름

그리기·기록은 단계 3.6 영상(sim/stage3/video36.py)의 것을 그대로 쓴다. 무너짐 장면에는 정지턱·가드 기록(stage37.StopWatch·LimitWatch)을 같이 붙여
서보끼리 닿음·발과 발목 묶음이 롤 서보에 닿음·가드에 서보 몸체가 닿음(판정 ②)과 발 ↔ 롤 서보 가장 가까운 거리를 영상 정보에 적는다.
"""
from __future__ import annotations

import argparse
import json
import math
import time
from concurrent.futures import ProcessPoolExecutor

from cad import ROOT
from cad.params import load
from sim.stage3 import video36 as v36

SHEETS = ROOT / "docs" / "reports" / "stage37_videos"
OUT = ROOT / "out" / "reports" / "stage37_videos.json"
MODEL = "stage37_video_judge_xmc_case"
AFTER_OFF_S = 4.0
SCENES = {
    "collapse_shutdown": ("① 끄기 자세에서 토크 끔 — 밀기 없음", "shutdown", "none"),
    "collapse_shutdown_front": ("② 끄기 자세에서 토크 끔 — 앞으로 밀기", "shutdown", "front"),
    "collapse_stand": ("③ 서 있다 전원이 끊김 — 밀기 없음", "stand", "none"),
    "fall_front_reflex": ("④ 앞으로 넘어짐 + 목 반사", None, None),
}


def prepare(P) -> str:
    """그림 모델(video36)과 판정 모델(1호기 어림 폰)을 한 번 만든다. 판정 모델 경로."""
    from sim.stage3 import judge as J
    phys = v36.prepare(P)
    return J.write(P, phys, MODEL, "judge")


def _collapse(P, xml: str, start: str, push: str):
    """stage37.collapse_job과 같은 순서(서기 → 3초에 자세로 → 1초 버팀 → 토크 끔 + 밀기)를 기록하며 돌린다."""
    from sim.stage3 import scenarios as sc
    from sim.stage3 import stage37 as s37
    cls = v36._video_sim_class(P)
    sim = cls("xmc", P, None, xml_path=xml, **v36._kw(P))
    st = sc.stand_pose(P)
    pose = dict(st)
    if start == "shutdown":
        sp = P.safety.shutdown_pose
        for s in ("l", "r"):
            pose.update({f"{s}_hip_pitch": float(sp.hip_pitch), f"{s}_knee": float(sp.knee), f"{s}_ankle_pitch": float(sp.ankle_pitch),
                         f"{s}_shoulder_roll": float(sp.shoulder_roll) * (1 if s == "l" else -1)})
    watch = s37.StopWatch(sim)
    lw = s37.LimitWatch(sim, s37.guard_geoms(P, sim.m), foot_gap=True)
    rec = sim.on_step
    sim.on_step = lambda s_: (rec(s_), watch(s_), lw(s_))
    sim.set_pose(st)
    w = sc.Walker(sim, P, knee=P.stance.stand_knee_deg)
    sc.settle(sim, P, 1.0)
    hz = P.stage3.policy_hz
    for k in range(int(4.0 * hz)):
        tg = sc._blend(st, pose, sc._cos(min(1.0, (k + 1) / (3.0 * hz))))
        w.feedback(tg)
        sim.command(tg)
        sim.step_policy(True)
    d = sim.d
    t_off = float(d.time)
    watch.t0 = t_off
    lw.on = True
    sim.pwm_frac[:] = 0.0                                          # 토크 끔(관절 마찰만)
    d.qvel[0] += s37.PUSHES[push][0]
    d.qvel[1] += s37.PUSHES[push][1]
    for k in range(int(AFTER_OFF_S * hz)):
        sim.command(pose)
        sim.step_policy(True)
    rows = [{"pair": list(k), **v} for k, v in sorted(watch.hits.items())]
    L = s37.overshoot_gaps(P, lw.summary(float(sim.m.opt.timestep)))
    res = {"torque_off_t": round(t_off, 2),
           "servo_servo": [r["pair"] for r in rows if r["kinds"] == "servo-servo"],
           "foot_roll_servo": [r["pair"] for r in rows if r["kinds"] == "print-servo" and any("hip_roll_servo" in x for x in r["pair"])
                               and any(("_foot" in x or "_ankle_link" in x) for x in r["pair"])],
           "guard_servo": L.get("guard_servo"), "foot_roll_servo_gap": L.get("foot_roll_servo_gap"),
           "stops_avg10_nm": {k: v["avg10_nm"] for k, v in sorted(L["stops"].items(), key=lambda kv: -kv[1]["avg10_nm"])[:6]}}
    return sim, res


def make(name, P=None):
    from sim.stage3 import servo as sv
    P = P or load()
    xml = str(v36.SIM_DIR / f"{MODEL}.xml")
    sv.MODEL_OVERRIDE["xmc"] = xml
    title, start, push = SCENES[name]
    info = {"name": name, "title": title, "phone": list(P.phone.render_outline), "phone_mass_g": float(P.phone.mass_max), "model": "판정 모델(스프링)"}
    segs = []
    if start is not None:
        sim, res = _collapse(P, xml, start, push)
        sp = P.safety.shutdown_pose
        info["command"] = ((f"끄기 자세(고관절 {abs(sp.hip_pitch):g}°·무릎 {sp.knee:g}°·발목 {sp.ankle_pitch:g}°)로 3초 → 1초 → 토크 끔" if start == "shutdown"
                            else "서 있는 자세로 4초 → 전원이 끊김(토크 0)") + ("" if push == "none" else " + 앞으로 0.3 m/s 밀기"))
        info.update(res)
        segs.append((sim, None))
    else:
        from sim.stage3 import head36 as h36
        case = next(c for c in h36.fall_cases(P) if c["dir"] == "front" and c["i"] == 1)
        cls = v36._video_sim_class(P)
        r, sim = h36.fall_run(P, case, True, sim_cls=cls, xml=xml, record=True, limits=True)
        sf = P.safety.fall
        info["command"] = (f"몸통을 앞으로 밀어 넘어뜨림 → 기울기 {sf.get('neck_reflex_tilt', sf.detect_deg):g}°에서 목 반사, {sf.detect_deg:g}°에서 몸 Goal PWM")
        info["fall"] = {"screen_first": r["screen_first"], "screen_first_spec": r.get("screen_first_spec"), "phone_hits": r["phone_hits"][:3],
                        "stops_avg10_nm": {k: v["avg10_nm"] for k, v in sorted(r["loads"]["stops"].items(), key=lambda kv: -kv[1]["avg10_nm"])[:6]},
                        "guard_servo": r["loads"].get("guard_servo")}
        segs.append((sim, "화면이 먼저 닿음" if r["screen_first"] else "화면이 먼저 닿지 않음"))
    frames, metrics, t0 = [], [], 0.0
    for sim, lab in segs:
        fr = sim.recorder.frames
        if not fr:
            continue
        base_t = fr[0]["t"]
        for f in fr:
            frames.append(dict(f, t=f["t"] - base_t + t0, seg=lab))
        t0 = frames[-1]["t"] + 1.0 / v36.FPS
        metrics.append(sim.recorder.summary())
    info["ok"] = True
    info["fallen"] = any(f["fallen"] for f in frames)
    info["duration_s"] = round(len(frames) / v36.FPS, 2)
    j = max(frames, key=lambda f: f["ratio"]) if frames else None
    info["max_ratio"] = {"joint": j["joint"], "ratio": round(j["ratio"], 3), "t": round(j["t"], 2)} if j else None
    info["monitor_blocked"] = max((f["blocked"] for f in frames), default=0)
    info["metrics"] = metrics
    return frames, info


def one(name, P=None):
    P = P or load()
    frames, info = make(name, P)
    vis = v36.VIS.read_text(encoding="utf-8")
    idx = list(SCENES).index(name) + 1
    path = v36.VID / f"37_{idx:02d}_{name}.mp4"
    SHEETS.mkdir(parents=True, exist_ok=True)
    shots = v36.render_video(frames, info, vis, path)
    v36.contact_sheet(shots, info, SHEETS / f"{idx:02d}_{name}.png")
    info["file"] = str(path.relative_to(ROOT))
    info["size_mb"] = round(path.stat().st_size / 1e6, 2)
    info["sheet"] = str((SHEETS / f"{idx:02d}_{name}.png").relative_to(ROOT))
    return info


def _one_job(name):
    t0 = time.time()
    info = one(name)
    info["wall_s"] = round(time.time() - t0, 1)
    return info


def all_videos(jobs=4, names=None, log=print):
    import multiprocessing as mp
    P = load()
    prepare(P)
    names = names or list(SCENES)
    res = {}
    with ProcessPoolExecutor(jobs, mp_context=mp.get_context("spawn")) as ex:
        for info in ex.map(_one_job, names):
            res[info["name"]] = info
            log(f"{info['name']}: {info.get('duration_s')} s, 넘어짐 {info.get('fallen')}, {info.get('size_mb')} MB, {info.get('wall_s')} s, "
                f"서보끼리 {len(info.get('servo_servo') or [])}·롤 서보 {len(info.get('foot_roll_servo') or [])}·가드 ↔ 서보 {len(info.get('guard_servo') or [])}")
    old = json.loads(OUT.read_text(encoding="utf-8")) if OUT.exists() else {}
    old.update(res)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps({k: old[k] for k in SCENES if k in old}, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("all", "one"))
    ap.add_argument("names", nargs="*")
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args()
    all_videos(a.jobs, a.names or None)


if __name__ == "__main__":
    main()
