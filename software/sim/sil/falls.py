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


def fall_run_sil(P, case, after_s=None, lift=None, gesture=None):
    """한 번 넘어뜨리기(펌웨어가 판단). case = head36.fall_cases의 한 줄. → 결과 사전(head36.fall_run의 것 + 펌웨어 쪽 시각).
    gesture = (이름, side, 속도 %, 몸짓을 시작하고 밀 때까지의 시간 s): 몸짓 도중에 민다(단계 4-3)."""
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
    gest_at = None
    if gesture is not None:
        s.phone.gesture(gesture[0], gesture[1], gesture[2])
        s.run(float(gesture[3]), on_cycle=on_cycle)
        xg = s.state()
        gest_at = {"id": xg["gesture"], "key": xg["gesture_key"], "lean_deg": round(math.degrees(xg["gesture_lean"]), 1), "tilt_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, xg["cos_tilt"])))), 1)}
    a = math.radians(case["angle_deg"])
    R0 = d.xmat[b].reshape(3, 3)
    push_s = float(case.get("push_s", f.push_s))                        # 기본 0.1초에 몰아서. 길게 주면 약한 힘으로 천천히 민다(단계 4-3 — 숙인 채 천천히 넘어감)
    if gesture is None:
        st["F"] = R0 @ np.array([math.cos(a), math.sin(a), 0.0]) * case["impulse_ns"] / push_s      # 몸통 좌표의 방향(3.6·4-1 묶음과 같게)
    else:
        yaw = math.atan2(R0[1, 0], R0[0, 0])                            # 몸짓 도중에는 수평으로 민다(인사로 숙이고 있으면 몸통 앞이 바닥을 향한다)
        st["F"] = np.array([math.cos(yaw + a), math.sin(yaw + a), 0.0]) * case["impulse_ns"] / push_s
    st["t_end"] = float(d.time) + push_s
    t_push = float(d.time)
    after = float(f.after_s if after_s is None else after_s) + 2.0      # 목 힘을 뺀 뒤 가라앉은 모습까지 본다(3.6은 판정 뒤 2초)
    s.run(3.0 + push_s + after, on_cycle=on_cycle, until=lambda s_: st["t_det"] is not None and d.time - st["t_det"] >= after)
    hits = watch.phone_hits
    Rph = d.geom_xmat[watch.phone].reshape(3, 3)
    x = s.state()
    return {"case": case, "gesture": None if gesture is None else list(gesture), "gesture_at_push": gest_at, "gesture_results": [g[2] for g in s.phone.gesture_results()],
            "stood": bool(stood), "fell": st["t_det"] is not None, "detect_dir": st["dir"], "phone_hits": hits[:4], "phone_first": hits[0][1] if hits else None,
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
            "rate_peak_max": round(log["rate_max"], 2), "acts": log["acts"], "after_down": after_down, "end": x["act"], "end_fallen_sim": bool(sim.fallen()), "reflex_end": bool(x["reflex"]),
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


class Impact:
    """물리 걸음마다: 발 밖의 몸이 바닥에서 받는 힘의 합(N) — 1 ms 꼭대기와 10 ms 평균의 최대, 몸체별 꼭대기, 폰이 닿았는가."""

    def __init__(self, sim):
        from sim.stage3 import head36 as h36
        m = sim.m
        self.floor = m.geom("floor").id
        self.phone = m.geom(h36.PHONE_GEOM).id
        self.foot = {m.body(f"{sd}_foot").id for sd in ("l", "r")}
        self.f6 = np.zeros(6)
        self.buf, self.peak, self.avg10, self.by, self.phone_peak, self.on = [], 0.0, 0.0, {}, 0.0, False

    def __call__(self, sim):
        if not self.on:
            return
        m, d = sim.m, sim.d
        tot = 0.0
        for i in range(d.ncon):
            c = d.contact[i]
            if self.floor not in (c.geom1, c.geom2):
                continue
            g = c.geom2 if c.geom1 == self.floor else c.geom1
            b = int(m.geom_bodyid[g])
            if b in self.foot:
                continue
            mujoco.mj_contactForce(m, d, i, self.f6)
            f = float(self.f6[0])
            tot += f
            self.by[m.body(b).name] = max(self.by.get(m.body(b).name, 0.0), f)
            if g == self.phone:
                self.phone_peak = max(self.phone_peak, f)
        self.peak = max(self.peak, tot)
        self.buf.append(tot)
        if len(self.buf) > 10:
            self.buf.pop(0)
        self.avg10 = max(self.avg10, sum(self.buf) / 10.0)

    def summary(self) -> dict:
        return {"peak_n": round(self.peak, 1), "avg10_n": round(self.avg10, 1), "phone_n": round(self.phone_peak, 1),
                "bodies": [(k, round(v, 1)) for k, v in sorted(self.by.items(), key=lambda kv: -kv[1])[:4]]}


def shutdown_run_sil(kind="lie", case=None) -> dict:
    """끄기 동작의 바닥 충격(SPEC 11장 4-1: '끄기 동작에서 바닥에 닿는 충격이 토크 끈 무너짐보다 작음'). 모델은 넘어짐 시험과 같다(모든 부품 상자가 바닥과 닿는다).
    kind: lie = 펌웨어의 끄기 순서(앉기 → 눕는 동작 → 토크 끔), collapse = 앉은 자세에서 바로 토크 끔(3.6의 끄기 자세 무너짐), collapse_push = 거기에 뒤로 0.3 m/s.
    case: 3단계 게이트의 무작위 벌(없으면 이름값)."""
    from sim.sil.harness import Sil
    from sim.stage3 import gate31 as g31
    from sim.stage3 import head36 as h36
    from sim.stage3 import scenarios as sc
    from sim.walk.servo import WalkSim
    P = load()
    rand = None
    if case is not None:
        rand = dict(case)
        rand["com_mm"] = np.array(case["com_mm"])
    opt = g31.resolve(P, h36.OPTION)
    sim = WalkSim(opt["variant"], P, rand, volts=float(P.actuation.judge_voltage), kinds=opt["kinds"], xml_path=h36.fall_xml(P), servo_set="spec")
    sim.set_pose(sc.stand_pose(P))
    s = Sil(sim=sim)
    imp = Impact(sim)
    s.plant.on_step = imp
    s.run(0.3)
    s.phone.set_mode("SIT" if kind != "lie" else "STAND")
    s.run(3.0)
    s.plant.record = kind == "lie"                             # 끄기 동작의 토크 게이트(단계 4-3)용 — 서기 2초를 기준으로
    t_a = float(sim.d.time)
    s.run(2.0)
    t_b = float(sim.d.time)
    ok0 = s.state()["act"] == "HOLD" and not sim.fallen()
    imp.on = True
    seen = {"reflex": False, "fallen": False, "t_off": None}

    def cyc(s_):
        x = s_.state()
        seen["reflex"] |= x["reflex"]
        seen["fallen"] |= x["act"] == "FALLEN"
        if seen["t_off"] is None and x["torque_on"] == 0:
            seen["t_off"] = float(sim.d.time)
    gate = None
    if kind == "lie":
        s.phone.set_mode("OFF")
        sm = P.safety.shutdown_motion
        s.run(3.5 + sum(float(k[5]) for k in sm["keys"]) + float(sm.settle_s) + 3.0, on_cycle=cyc)      # 앉기 3초 + 자세 열쇠(v0.20: 16.5초) + 0.5초 + 토크 끈 뒤 3초
        if seen["t_off"] is not None:
            from sim.sil.gestures import short_gate
            g = short_gate(sim, (t_a, t_b), (t_b, seen["t_off"]), float(P.stage3.motions32.short_window_s))
            top = sorted(g["joints"].items(), key=lambda kv: -max(kv[1]["peak_ratio"], kv[1]["rms_ratio"]))[:3]
            gate = {"worst": g["worst"], "worst_joint": g["worst_joint"], "worst_kind": g["worst_kind"], "pass": g["pass"], "seconds": g["duration_s"],
                    "top": [(k, v["peak_ratio"], v["rms_ratio"]) for k, v in top]}
    else:
        s.plant.release()
        for j in range(20):                                    # 전원이 끊긴 것처럼: 토크 없음
            s.plant.torque[j] = False
            s.plant._drive(j)
        if kind == "collapse_push":
            sim.d.qvel[0] -= 0.3
        s.plant.advance_to(s.bus.t + 3.0)
    x = s.state()
    R = sim.d.xmat[sim.m.body("base_link").id].reshape(3, 3)
    return {"kind": kind, "ready": bool(ok0), **imp.summary(), "up_z": round(float(R[2, 2]), 2), "act": x["act"], "torque_on": x["torque_on"], "off_pin": bool(s.board.off_log),
            "flag": s.board.flag, "reflex": seen["reflex"], "fallen_event": seen["fallen"], "mon_blocked": x["mon_blocked"], "events": sorted(set(s.phone.event_names())), "gate": gate}


def _shutdown_job(args):
    return shutdown_run_sil(*args)


def shutdowns(n=24, jobs=6, log=print) -> dict:
    """끄기 동작과 무너짐 둘을 이름값 + 무작위 n벌에서."""
    from sim.stage3.gate import random_cases
    P = load()
    cases = [None] + random_cases(P, n, int(P.stage3.random.seed))
    todo = [(k, c) for c in cases for k in ("lie", "collapse", "collapse_push")]
    with mp.get_context("spawn").Pool(jobs, maxtasksperchild=6) as pool:
        rows = pool.map(_shutdown_job, todo, chunksize=1)
    by = {k: [r for r in rows if r["kind"] == k] for k in ("lie", "collapse", "collapse_push")}
    out = {"n": len(cases)}
    for k in by:
        pk, av = np.array([r["peak_n"] for r in by[k]]), np.array([r["avg10_n"] for r in by[k]])
        out[k] = {"peak_median": round(float(np.median(pk)), 1), "peak_max": round(float(pk.max()), 1), "avg10_median": round(float(np.median(av)), 1), "avg10_max": round(float(av.max()), 1),
                  "phone_touch": sum(r["phone_n"] > 0 for r in by[k]), "lying": sum(r["up_z"] < 0.2 for r in by[k])}
    out["lie_not_smaller"] = sum(a["peak_n"] >= min(b["peak_n"], c["peak_n"]) for a, b, c in zip(by["lie"], by["collapse"], by["collapse_push"]))
    out["lie_avg10_not_smaller"] = sum(a["avg10_n"] >= min(b["avg10_n"], c["avg10_n"]) for a, b, c in zip(by["lie"], by["collapse"], by["collapse_push"]))
    out["lie_reflex"] = sum(r["reflex"] or r["fallen_event"] for r in by["lie"])
    out["lie_done"] = sum(r["act"] == "IDLE" and r["torque_on"] == 0 and r["off_pin"] and r["flag"] == 1 for r in by["lie"])
    out["lie_mon_blocked_max"] = max(r["mon_blocked"] for r in by["lie"])
    gs = [r["gate"] for r in by["lie"] if r.get("gate")]
    if gs:                                                     # 끄기 동작의 토크: 순간 최대 ÷ 순간 한도, 그 동작 한 번 + 서기로 채운 1분 창 RMS ÷ 연속 한도(짧은 동작 게이트와 같은 계산)
        w = np.array([g["worst"] for g in gs])
        out["lie_gate"] = {"n": len(gs), "pass": sum(bool(g["pass"]) for g in gs), "worst_nominal": gs[0]["worst"], "worst_joint_nominal": gs[0]["worst_joint"], "worst_kind_nominal": gs[0]["worst_kind"],
                           "worst_median": round(float(np.median(w)), 3), "worst_max": round(float(w.max()), 3), "top_nominal": gs[0]["top"]}
    out["rows"] = rows
    (OUT.parent / "stage41_shutdown.json").write_text(json.dumps(out, ensure_ascii=False, default=float), encoding="utf-8")
    log({k: v for k, v in out.items() if k != "rows"})
    return out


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
    ap.add_argument("--shutdown", action="store_true")
    ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    if a.shutdown:
        shutdowns(jobs=a.jobs)
    elif a.lifts:
        lifts(a.jobs)
    else:
        run(a.quick, a.jobs)
