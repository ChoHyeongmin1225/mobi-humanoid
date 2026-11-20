"""넘어짐 머리 반사 시험 묶음을 펌웨어 코드로 다시 돌린다(SPEC 11장 4-1 완료 기준) — sim/stage3/head36.py fall_run과 같은 모델·같은 밀기·같은 관찰
(FloorWatch)이고, 판단(기울기 → 목 반사·넘어짐 판정)과 서보 명령만 펌웨어(firmware/core)가 한다: IMU 원시값 → 기울기 필터 → 45°에서 목 반사,
50°에서 몸 관절 Goal PWM 100.

    python -m sim.sil.falls                # 네 묶음(앞·뒤·옆 40 + 다른 씨앗 160 + 고개 정면 48 + 정면 근처 숙인 고개 96) → out/reports/stage41_falls.json
    python -m sim.sil.falls --quick        # 첫 묶음 40번만
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp

import mujoco
import numpy as np

from cad import ROOT
from cad.params import load

OUT = ROOT / "out" / "reports" / "stage41_falls.json"


def fall_run_sil(P, case, after_s=None, lift=None):
    """한 번 넘어뜨리기(펌웨어가 판단). case = head36.fall_cases의 한 줄. → 결과 사전(head36.fall_run의 것 + 펌웨어 쪽 시각)."""
    from sim.sil.harness import Sil
    from sim.stage3 import gate31 as g31
    from sim.stage3 import head36 as h36
    from sim.stage3 import scenarios as sc
    from sim.walk.servo import WalkSim
    f, sf = P.stage3.head36.fall, P.safety.fall
    det = float(sf.detect_deg)
    opt = g31.resolve(P, h36.OPTION)
    sim = WalkSim(opt["variant"], P, None, volts=float(P.actuation.judge_voltage), kinds=opt["kinds"], xml_path=h36.fall_xml(P), servo_set="spec")
    sim.set_pose(sc.stand_pose(P))
    s = Sil(sim=sim)
    m, d = sim.m, sim.d
    watch = h36.FloorWatch(sim, P)
    b = m.body("base_link").id
    st = {"F": None, "t_end": 0.0, "t_det": None, "dir": None, "at_det": None, "fw_reflex": None, "fw_fallen": None, "fw_dir": None, "neck_at_reflex": None,
          "fw_relax": None, "sd_at_relax": None}

    neck_i = [sim.joints.index(j) for j in ("neck_pan", "neck_tilt")]
    neck_lim = np.array([float(sim.sp[i]["peak_lim"]) for i in neck_i])
    load = {"n": 0, "sum": np.zeros(2), "max": np.zeros(2)}             # 목 힘을 뺀 뒤 0.3초가 지난 다음의 목 서보 순간 비(|토크| ÷ 순간 한도)

    def on_step(sim_):
        d.xfrc_applied[b, :3] = st["F"] if (st["F"] is not None and d.time < st["t_end"]) else 0.0
        watch(sim_)
        if st["fw_relax"] is not None and d.time - st["fw_relax"] > 0.3:
            r_ = np.abs(d.ctrl[neck_i]) / neck_lim
            load["n"] += 1
            load["sum"] += r_
            load["max"] = np.maximum(load["max"], r_)
        if st["t_det"] is None:
            ang, dname = h36._tilt_dir(sim_)
            if ang > det:                                        # 참값 기준의 판정 순간(관찰의 시작 — head36과 같게)
                st.update(t_det=float(d.time), dir=dname, at_det=watch._neck(d))
                watch.t0 = float(d.time)
    s.plant.on_step = on_step

    def on_cycle(s_):
        if st["fw_reflex"] is None or st["fw_fallen"] is None:
            x = s_.state()
            if st["fw_reflex"] is None and x["reflex"]:
                st.update(fw_reflex=float(d.time), fw_dir=x["fall_dir"], neck_at_reflex=watch._neck(d), fw_goal=np.degrees(x["target"][:2]).round(1).tolist(),
                          rate=round(float(np.hypot(x["gyro"][0], x["gyro"][1])), 2), rate_peak=round(x["rate_peak"], 2), fmag=round(x["fmag"] / 9.81, 2))
            if st["fw_fallen"] is None and x["act"] == "FALLEN":
                st["fw_fallen"] = float(d.time)
        elif st["fw_relax"] is None and s_.state()["neck_relaxed"]:
            st.update(fw_relax=float(d.time), sd_at_relax=watch._screen_down(d))

    s.run(0.3)
    s.phone.set_mode("STAND")
    s.run(4.0, on_cycle=on_cycle)
    s.phone.gaze(case["pan"], case["tilt"])                       # 고개를 돌리고 선다
    s.run(float(f.settle_s) + 1.0, on_cycle=on_cycle)
    stood = s.state()["act"] == "HOLD" and st["t_det"] is None
    a = math.radians(case["angle_deg"])
    R0 = d.xmat[b].reshape(3, 3)
    st["F"] = R0 @ np.array([math.cos(a), math.sin(a), 0.0]) * case["impulse_ns"] / float(f.push_s)
    st["t_end"] = float(d.time) + float(f.push_s)
    t_push = float(d.time)
    after = float(f.after_s if after_s is None else after_s) + 2.0      # 목 힘을 뺀 뒤 가라앉은 모습까지 본다(3.6은 판정 뒤 2초)
    s.run(3.0 + after, on_cycle=on_cycle, until=lambda s_: st["t_det"] is not None and d.time - st["t_det"] >= after)
    hits = watch.phone_hits
    Rph = d.geom_xmat[watch.phone].reshape(3, 3)
    x = s.state()
    return {"case": case, "stood": bool(stood), "fell": st["t_det"] is not None, "detect_dir": st["dir"], "phone_hits": hits[:4], "phone_first": hits[0][1] if hits else None,
            "screen_first": bool(hits and hits[0][1] == "screen"), "screen_first_spec": bool(watch.spec_hits and watch.spec_hits[0][1]),
            "screen_any_spec": any(h for _, h, _ in watch.spec_hits), "screen_down_end": round(float(-Rph[2, 0]), 3),
            "first_bodies": sorted(watch.first_body.items(), key=lambda kv: kv[1])[:4], "at_first_contact": watch.at_first, "at_phone_contact": watch.at_phone,
            "neck_at_detect": st["at_det"], "neck_at_reflex": st["neck_at_reflex"], "reflex_goal": st.get("fw_goal"),
            "after_phone": ({k: round(v, 3) for k, v in watch.win.items()} | {"window_s": watch.win_s}) if watch.at_phone else None,
            "phone_pre_impact_n": round(float(watch.pre_impact), 3),
            # 펌웨어 쪽: 반사·판정 시각(참값 판정 순간 기준 s — 음수면 먼저), 방향, 사건
            "fw": {"reflex_dt": None if st["fw_reflex"] is None or st["t_det"] is None else round(st["fw_reflex"] - st["t_det"], 3),
                   "fallen_dt": None if st["fw_fallen"] is None or st["t_det"] is None else round(st["fw_fallen"] - st["t_det"], 3),
                   "reflex_after_push": None if st["fw_reflex"] is None else round(st["fw_reflex"] - t_push, 3),
                   "relax_after_reflex": None if st["fw_relax"] is None or st["fw_reflex"] is None else round(st["fw_relax"] - st["fw_reflex"], 3),
                   "screen_down_at_relax": st["sd_at_relax"],
                   "neck_ratio_after_relax": None if not load["n"] else {"mean": (load["sum"] / load["n"]).round(3).tolist(), "max": load["max"].round(3).tolist()},
                   "dir": st["fw_dir"], "act": x["act"], "rate": st.get("rate"), "rate_peak": st.get("rate_peak"), "fmag_g": st.get("fmag"), "events": s.phone.event_names(), "torque_on": x["torque_on"],
                   "body_pwm": float(np.max(s.plant.pwm[2:])), "neck_pwm": float(np.min(s.plant.pwm[:2]))}}


def lift_run_sil(axis="pitch+", rate_dps=60.0, mode="STAND", height=0.08, angle_deg=90.0):
    """들어 올림: 서 있는(또는 걷는) 로봇의 몸통을 손이 잡아 height만큼 들고(1초), axis 둘레로 rate_dps로 angle_deg까지 기울였다가(1초 버팀) 되돌려 내려놓는다.
    '손' = 몸통에 거는 자리·자세 되먹임 힘. 넘어짐 반사가 켜지지 않아야 한다(느리게 기운 것은 넘어짐이 아니다 — firmware/config.yaml fall.rate_min_rad_s).
    axis: pitch+(앞으로 숙임) · pitch−(뒤로) · roll+(오른쪽으로) · roll−. → 결과 사전."""
    from sim.sil.harness import Sil
    s = Sil()
    sim = s.sim
    m, d = sim.m, sim.d
    b = m.body("base_link").id
    mg = float(m.body_subtreemass[b]) * 9.81
    ax = {"pitch+": np.array([0.0, 1.0, 0.0]), "pitch-": np.array([0.0, -1.0, 0.0]), "roll+": np.array([1.0, 0.0, 0.0]), "roll-": np.array([-1.0, 0.0, 0.0])}[axis]
    st = {"on": False, "t0": 0.0, "p0": None, "q0": None, "tilt": 0.0}
    rate, ang = math.radians(rate_dps), math.radians(angle_deg)
    t_up, t_hold = 1.0, 1.0
    t_tilt = ang / rate

    def profile(t):
        """(든 높이, 기울인 각) — 들기 → 기울이기 → 버티기 → 되돌리기 → 내려놓기."""
        if t < t_up:
            return height * t / t_up, 0.0
        t -= t_up
        if t < t_tilt:
            return height, rate * t
        t -= t_tilt
        if t < t_hold:
            return height, ang
        t -= t_hold
        if t < t_tilt:
            return height, ang - rate * t
        t -= t_tilt
        return max(0.0, height * (1.0 - t / t_up)), 0.0

    def on_step(sim_):
        if not st["on"]:
            d.xfrc_applied[b, :] = 0.0
            return
        if st["p0"] is None:
            st.update(p0=d.xpos[b].copy(), q0=d.xquat[b].copy(), t0=float(d.time))
        h, th = profile(float(d.time) - st["t0"])
        st["tilt"] = th
        if h <= 0.0 and float(d.time) - st["t0"] > t_up:               # 내려놓았다 — 손을 뗀다
            d.xfrc_applied[b, :] = 0.0
            st["on"] = False
            return
        v, w = np.zeros(6), np.zeros(3)
        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, b, v, 0)
        qd, qe = np.zeros(4), np.zeros(4)
        mujoco.mju_axisAngle2Quat(qe, ax, th)
        mujoco.mju_mulQuat(qd, st["q0"], qe)                           # 처음 자세에서 몸통 축 둘레로 th
        mujoco.mju_subQuat(w, qd, d.xquat[b])                          # 지금 자세 → 바라는 자세(몸통 좌표의 회전 벡터)
        R = d.xmat[b].reshape(3, 3)
        d.xfrc_applied[b, :3] = np.array([0.0, 0.0, mg]) + 600.0 * (st["p0"] + np.array([0.0, 0.0, h]) - d.xpos[b]) - 40.0 * v[3:]
        d.xfrc_applied[b, 3:] = R @ (30.0 * w) - 1.5 * v[:3]
    s.plant.on_step = on_step
    log = {"reflex": False, "fallen": False, "tilt_max": 0.0, "rate_max": 0.0, "frozen": False, "acts": []}

    def cyc(s_):
        x = s_.state()
        log["reflex"] |= x["reflex"]
        log["fallen"] |= x["act"] == "FALLEN"
        log["frozen"] |= x["tilted_slow"]
        log["tilt_max"] = max(log["tilt_max"], math.degrees(math.acos(max(-1.0, min(1.0, x["cos_tilt"])))))
        log["rate_max"] = max(log["rate_max"], x["rate_peak"])
        if not log["acts"] or log["acts"][-1] != x["act"]:
            log["acts"].append(x["act"])
    s.run(0.3)
    s.phone.set_mode("STAND")
    s.run(4.0)
    if mode == "WALK":
        s.phone.set_mode("WALK")
        s.phone.walk(0.20)
        s.run(2.0)
    st["on"] = True
    s.run(2 * t_up + 2 * t_tilt + t_hold + 0.5, on_cycle=cyc)
    after_down = s.state()["act"]
    s.phone.walk(0.0)
    s.phone.set_mode("STAND")                                           # 내려놓은 뒤 다시 서기 명령
    s.run(5.0, on_cycle=cyc)
    x = s.state()
    return {"axis": axis, "rate_dps": rate_dps, "mode": mode, "reflex": log["reflex"], "fallen": log["fallen"], "held": log["frozen"], "tilt_max_deg": round(log["tilt_max"], 1),
            "rate_peak_max": round(log["rate_max"], 2), "acts": log["acts"], "after_down": after_down, "end": x["act"], "end_fallen_sim": bool(sim.fallen()),
            "events": s.phone.event_names(), "body_pwm_min": float(np.min(s.plant.pwm[2:])), "torque_on": x["torque_on"]}


def _lift_job(args):
    return lift_run_sil(*args)


def lifts(jobs=6, log=print) -> list:
    """들어 올림 묶음: 네 방향 × 30·60°/s × 서기·걷기, 그리고 빠르게 젖힘(200°/s — 넘어짐과 구분되지 않는 쪽, 참고)."""
    todo = [(ax, r, md) for md in ("STAND", "WALK") for ax in ("pitch+", "pitch-", "roll+", "roll-") for r in (30.0, 60.0)]
    todo += [(ax, 200.0, "STAND") for ax in ("pitch+", "roll+")]
    with mp.get_context("spawn").Pool(jobs, maxtasksperchild=20) as pool:
        rows = pool.map(_lift_job, todo, chunksize=1)
    for r in rows:
        log(f"{r['mode']:5s} {r['axis']:6s} {r['rate_dps']:5.0f}°/s 반사 {r['reflex']} 넘어짐 판정 {r['fallen']} 멈춤 {r['held']} 기울기 {r['tilt_max_deg']}° 각속도 최대 {r['rate_peak_max']} | {r['acts']} → 내려놓은 뒤 {r['after_down']} → {r['end']} {r['events']}")
    (OUT.parent / "stage41_lifts.json").write_text(json.dumps(rows, ensure_ascii=False, default=float), encoding="utf-8")
    return rows


def _job(args):
    name, case = args
    P = load()
    r = fall_run_sil(P, case)
    r["set"] = name
    return r


def cases(P, quick=False) -> list:
    """3.6 다시 확인의 네 묶음: 기본 40, 다른 씨앗 160, 고개 정면 48, 정면 근처 숙인 고개 96."""
    from sim.stage3 import head36 as h36
    from sim.stage3 import recheck36 as r36
    out = [("base", c) for c in h36.fall_cases(P)]
    if quick:
        return out
    rc = P.stage3.head36.recheck
    out += [("extra", c) for c in h36.fall_cases(P, n=int(rc.extra_n), seed=int(rc.extra_seed))]      # 다른 씨앗으로 방향마다 extra_n번(recheck36 reflex_verify와 같은 것)
    out += [("zero", c) for c in r36.center_cases(P, zero=True)]
    out += [("center", c) for c in r36.center_cases(P)]
    return out


def table(rows) -> dict:
    by = {}
    for r in rows:
        b = by.setdefault(r["set"], {"n": 0, "fell": 0, "screen_first": 0, "screen_first_spec": 0, "reflex": 0, "fallen": 0, "dir_same": 0, "late": 0})
        b["n"] += 1
        b["fell"] += r["fell"]
        b["screen_first"] += r["screen_first"]
        b["screen_first_spec"] += r["screen_first_spec"]
        b["reflex"] += r["fw"]["reflex_dt"] is not None
        b["fallen"] += r["fw"]["fallen_dt"] is not None
        b["dir_same"] += r["fell"] and r["fw"]["dir"] == r["detect_dir"]
        b["late"] += r["fell"] and (r["fw"]["reflex_dt"] is None or r["fw"]["reflex_dt"] > 0.0)      # 목 반사가 참값 50° 순간보다 늦었다(45°에서 먼저여야 한다)
    tot = {k: sum(v[k] for v in by.values()) for k in next(iter(by.values()))}
    return {"by_set": by, "total": tot}


def run(quick=False, jobs=6, log=print) -> dict:
    P = load()
    todo = cases(P, quick)
    with mp.get_context("spawn").Pool(jobs, maxtasksperchild=20) as pool:
        rows = pool.map(_job, todo, chunksize=1)
    T = table(rows)
    out = {"n": len(rows), "table": T, "rows": rows}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, ensure_ascii=False, default=float), encoding="utf-8")
    for k, v in T["by_set"].items():
        log(f"{k:8s} {v}")
    log(f"모두     {T['total']}")
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--lifts", action="store_true")
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    if a.lifts:
        lifts(a.jobs)
    else:
        run(a.quick, a.jobs)
