"""몸짓(SPEC 11장 4-3)을 펌웨어로 돌려 확인한다 — 완료 기준 '몸짓마다 감시 막음 0 · 짧은 동작 게이트 통과'.

    python -m sim.sil.gestures                 # 모두(약 10분) → out/reports/stage43_gestures.json
    python -m sim.sil.gestures --quick         # 길(감시·틈·속도)과 이름값 실행만(약 1분)
    python -m sim.sil.gestures falls           # 몸짓 도중 넘어짐 묶음(약 5분) → out/reports/stage43_gesture_falls.json
    python -m sim.sil.gestures one bow 0 150   # 하나만 돌려 찍어 본다(이름 side 속도%)

확인하는 것
- 길(시뮬 없이): 펌웨어 재생기와 같은 계산(values)으로 낸 목표 자세를 펌웨어의 자기 충돌 감시에 — 몸짓의 모든 순간 × 모든 고개 자세(시선은 몸짓과 따로 움직인다),
  그리고 어느 순간에 그만둬도 서기 자세로 돌아가는 길까지. 실제 형상으로 잰 가장 가까운 틈(팔 ↔ 몸·머리·다리), 관절 최고 속도 ÷ 서보 무부하 속도.
- 실행(펌웨어 SIL — 3단계 게이트의 모델·10.2 V·사양서 서보 값): 몸짓 × side × 속도(50·100·150%)를 이름값으로, 속도 100·150%를 무작위 64벌(3단계 게이트의 벌)로.
  끝났다는 알림, 감시가 버린 목표 수, 넘어짐·목 반사·'들려서 기움'이 켜졌는가, 몸통 기울기, 발바닥이 뜬 각, 짧은 동작 게이트(순간 < 스톨 80%,
  그 동작 한 번 + 서기로 채운 1분 창 RMS ≤ 연속 한도 — sim.stage3.gate32와 같은 계산), 폰 앞 방향 하중 × 3 < 10 N(SPEC 5장).
- 그만두기: 몸짓 도중의 멈춤·걷기·끄기·연결 끊김·폰 빠짐·자세 고정이 약속대로 되는가(tests/test_sil_gesture.py가 같은 함수를 쓴다).
- 넘어짐: 몸짓 도중에 밀려 넘어져도 화면이 먼저 닿지 않는가(sim.sil.falls의 묶음에 몸짓을 더해).
"""
from __future__ import annotations

import argparse
import functools
import json
import math
import multiprocessing as mp

import numpy as np

from cad import ROOT
from cad.params import load

OUT = ROOT / "out" / "reports" / "stage43_gestures.json"
SIDES = (0, 1, 2)
NECK_GRID = [(p, t) for p in range(-90, 91, 15) for t in (-50, -35, -20, -10, 0, 10, 20)]      # 시선이 갈 수 있는 고개 자세(관절 범위 안 고르게)
ARMS = ("shoulder_pitch", "shoulder_roll", "elbow")


@functools.lru_cache(maxsize=1)
def _P():
    return load()


@functools.lru_cache(maxsize=1)
def spec() -> dict:
    from sim.sil import gen
    return gen.gesture_spec(_P())


def _blend(a: float) -> float:
    return 0.5 - 0.5 * math.cos(math.pi * min(max(a, 0.0), 1.0))


def scale_of(speed: int) -> float:
    lo, hi = spec()["speed"]
    return 100.0 / (100.0 if not speed else min(max(float(speed), lo), hi))


def values(name: str, speed: int = 0, dt: float = 0.02, abort_at: float | None = None) -> list:
    """펌웨어 재생기(firmware/core/robot.cpp Gesture)와 같은 계산 → [(시각 s, 값 줄(deg, sim.sil.gen.GEST_VALUES 순서))]. abort_at(s)에서 그만두면 거기서 서기 자세로."""
    S = spec()
    mv = S["moves"][name]
    base = np.array(S["base"], float)
    sc_ = scale_of(speed)
    out, frm, cur, key, t, T_all, aborting = [], base.copy(), base.copy(), 0, 0.0, 0.0, False
    while True:
        if abort_at is not None and not aborting and T_all >= abort_at - 1e-9:
            aborting, frm, t = True, cur.copy(), 0.0
        to = base if aborting else np.array(mv["keys"][key], float)
        T = S["abort_s"] if aborting else mv["t"][key] * sc_
        t += dt
        T_all += dt
        cur = frm + _blend(t / T) * (to - frm)
        out.append((round(T_all, 6), cur.copy()))
        if t < T - 1e-4:
            continue
        if aborting or key + 1 >= len(mv["keys"]):
            return out
        frm, key, t = to.copy(), key + 1, 0.0


def targets(name: str, row, side: int = 0, gaze=(0.0, 0.0)) -> dict:
    """값 줄 하나 → 관절 목표(deg, 20개) — 펌웨어 Gesture::apply와 목(시선 + 더하는 값). IMU 발목 보정·앞뒤 추정은 뺀 것."""
    from sim.sil import gen
    S = spec()
    f = S["moves"][name]["flags"]
    q = dict(S["stand"])
    r, l = row[0:3], row[3:6]
    F = gen.GEST_FLAG
    if side == 2:
        if f & F["right"]:
            q.update(l_shoulder_pitch=r[0], l_shoulder_roll=-r[1], l_elbow=-r[2])
    else:
        if f & F["right"]:
            q.update(r_shoulder_pitch=r[0], r_shoulder_roll=r[1], r_elbow=r[2])
        if side == 0 and f & F["left"]:
            q.update(l_shoulder_pitch=l[0], l_shoulder_roll=l[1], l_elbow=l[2])
    if f & F["legs"]:
        ank = row[9 if side == 0 else 10]
        for s in ("l", "r"):
            q[f"{s}_hip_pitch"] -= row[8] + ank
            q[f"{s}_ankle_pitch"] += ank
    rg = _P().joint_ranges
    q["neck_pan"] = min(max(gaze[0] + (-row[6] if side == 2 else row[6]), rg.neck_pan[0]), rg.neck_pan[1])
    q["neck_tilt"] = min(max(gaze[1] + row[7], rg.neck_tilt[0]), rg.neck_tilt[1])
    return q


# ---------------------------------------------------------------- 길: 감시·틈·속도
@functools.lru_cache(maxsize=1)
def _core():
    from sim.sil.lib import Core
    return Core()


def monitor_ok(q: dict) -> int:
    """펌웨어의 자기 충돌 감시: −1 통과, −2 범위 밖, 아니면 막는 감시 쌍 번호."""
    c = _core()
    return c.monitor_check(np.array([math.radians(q[j]) for j in c.joints], np.float32))[0]


def _neck_checks(q: dict, off, neck) -> list:
    """목표 자세 q(목 빼고 정해진 것)에 고개 자세 격자를 넣어 감시에 → [(고개 자세, 막는 쌍)]. off = 몸짓이 시선에 더하는 (팬, 틸트)."""
    c = _core()
    a = np.array([math.radians(q[j]) for j in c.joints], np.float32)
    ip, it = c.joints.index("neck_pan"), c.joints.index("neck_tilt")
    rg = _P().joint_ranges
    bad = []
    for g in neck:
        a[ip] = math.radians(min(max(g[0] + off[0], rg.neck_pan[0]), rg.neck_pan[1]))
        a[it] = math.radians(min(max(g[1] + off[1], rg.neck_tilt[0]), rg.neck_tilt[1]))
        r = c.monitor_check(a)[0]
        if r != -1:
            bad.append((g, r))
    return bad


def path_check(name: str, side: int = 0, neck=NECK_GRID, abort_every: float = 0.2) -> dict:
    """몸짓의 모든 순간(20 ms) × 고개 자세 격자에서 감시가 막는 수, 그리고 abort_every(s)마다 그만뒀을 때 서기 자세로 돌아가는 길(40 ms)에서 막는 수.
    지나는 자세는 속도(%)와 상관없이 같다(시간만 늘고 준다) — 속도 100%로 한 번만 본다."""
    rows = values(name, 0)
    off = lambda row: (-row[6] if side == 2 else row[6], row[7])
    blocked, first = 0, None
    for t, row in rows:
        bad = _neck_checks(targets(name, row, side), off(row), neck)
        blocked += len(bad)
        if bad and first is None:
            first = {"t": t, "neck": bad[0][0], "pair": bad[0][1]}
    n_abort, ab_blocked, ab_first, ab_n = 0, 0, None, 0
    ta = abort_every
    while ta < rows[-1][0]:
        n_abort += 1
        for t, row in values(name, 0, dt=0.04, abort_at=ta):
            if t < ta:
                continue
            bad = _neck_checks(targets(name, row, side), off(row), neck[::3])
            ab_n += len(neck[::3])
            ab_blocked += len(bad)
            if bad and ab_first is None:
                ab_first = {"abort_at": round(ta, 2), "t": t, "neck": bad[0][0], "pair": bad[0][1]}
        ta += abort_every
    return {"name": name, "side": side, "samples": len(rows) * len(neck), "blocked": blocked, "first": first,
            "aborts": n_abort, "abort_samples": ab_n, "abort_blocked": ab_blocked, "abort_first": ab_first, "seconds": rows[-1][0]}


def clearance(name: str, side: int = 0) -> dict:
    """실제 형상(판정 모델의 상자들)으로 잰 가장 가까운 틈(mm): 움직이는 팔(위팔·아래팔) ↔ 머리(폰 포함)·몸통·다리·반대 팔. 머리와는 고개 자세 일곱 가지에서 잰다.
    감시는 5 mm 안으로 오면 막으므로, 막음 0이면 틈은 5 mm보다 크다 — 여기서는 얼마나 남는지를 본다."""
    import mujoco
    from sim.walk import w2
    m = mujoco.MjModel.from_xml_path(str(w2.judge_xml(w2.base_name())))
    d = mujoco.MjData(m)
    geoms = lambda bodies: np.array([g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name in bodies and not (m.geom(g).name or "").endswith("fasteners")
                                     and m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH], int)
    f = spec()["moves"][name]["flags"]
    use = [s for s in ("r", "l") if (side == 0) or (side == 1 and s == "r") or (side == 2 and s == "l")] if f & 3 else []
    legs = {f"{s}_{b}" for s in ("l", "r") for b in ("hip_yaw_link", "hip_roll_link", "thigh", "shin", "ankle_link", "foot")}
    groups = {"머리·폰": geoms({"head", "neck"}), "몸통": geoms({"base_link"}), "다리": geoms(legs)}
    out = {k: math.inf for k in list(groups) + ["반대 팔"]}
    where = {}
    ft = np.zeros(6)
    adr = {j: int(m.jnt_qposadr[m.joint(j).id]) for j in spec()["stand"]}
    rb = m.geom_rbound
    LIM = 0.05                                                 # 이보다 먼 것은 재지 않는다

    def nearest(A, B, best):
        """A의 형상 ↔ B의 형상 가장 가까운 거리(m). 둘러싼 공끼리 먼 쌍은 건너뛴다."""
        pa, pb = d.geom_xpos[A], d.geom_xpos[B]
        gap = np.linalg.norm(pa[:, None, :] - pb[None, :, :], axis=2) - rb[A][:, None] - rb[B][None, :]
        for i, j in zip(*np.nonzero(gap < min(best, LIM))):
            if gap[i, j] < best:
                best = min(best, mujoco.mj_geomDistance(m, d, int(A[i]), int(B[j]), LIM, ft))
        return best

    rows = values(name, 0, dt=0.06)
    for s in use:
        mine, fore = geoms({f"{s}_forearm", f"{s}_upper_arm"}), geoms({f"{s}_forearm"})
        o = "l" if s == "r" else "r"
        other = geoms({f"{o}_forearm", f"{o}_upper_arm"})
        for t, row in rows:
            for n, gz in enumerate(((0.0, 0.0), (90.0, 0.0), (-90.0, 0.0), (45.0, 20.0), (-45.0, 20.0), (0.0, 20.0), (0.0, -50.0))):
                q = targets(name, row, side, gz)
                for j, v in q.items():
                    d.qpos[adr[j]] = math.radians(v)
                mujoco.mj_kinematics(m, d)
                todo = [("머리·폰", mine, groups["머리·폰"])]
                if n == 0:                                     # 몸통·다리·반대 팔과의 틈은 고개와 상관없다
                    todo += [("몸통", fore, groups["몸통"]), ("다리", mine, groups["다리"]), ("반대 팔", mine, other)]      # 위팔은 어깨로 몸통에 붙어 있어 몸통과는 아래팔만
                for k, A, B in todo:
                    dm = nearest(A, B, out[k])
                    if dm < out[k]:
                        out[k], where[k] = dm, {"t": t, "gaze": list(gz)}
    return {"name": name, "side": side, "min_mm": {k: (None if not math.isfinite(v) or v >= LIM - 1e-4 else round(1000.0 * v, 1)) for k, v in out.items()}, "where": where}


def peak_rates(name: str, speed: int = 0) -> dict:
    """목표의 관절 최고 속도(°/s)와 서보 무부하 속도(10.2 V)에 대한 비 — 팔·다리·목. 목은 시선 상한(params neck.gaze)과도 견준다."""
    from sim.stage3 import gate31 as g31
    from sim.stage3.servo import servo_params
    P = _P()
    opt = g31.resolve(P, "R3")
    dt = 0.005
    rows = values(name, speed, dt=dt)
    Q = [targets(name, row, 0) for _t, row in rows]
    out = {}
    for j in Q[0]:
        x = np.array([q[j] for q in Q])
        if np.ptp(x) < 1e-6:
            continue
        v = np.abs(np.diff(x)) / dt
        a = np.abs(np.diff(x, 2)) / dt / dt
        kind = opt["kinds"].get(j) or str(P.actuation.default)
        w0 = math.degrees(servo_params(P, kind, volts=float(P.actuation.judge_voltage))["w0"])
        out[j] = {"v_dps": round(float(v.max()), 1), "a_dps2": round(float(a.max()), 0), "ratio_no_load": round(float(v.max()) / w0, 3)}
    return out


# ---------------------------------------------------------------- 실행(펌웨어 SIL)
def gate_sim(P, case=None, fall_model=False):
    """3단계 게이트와 같은 모델·전압·서보 값의 보행 시뮬(sim.sil.gate.stand_job과 같게). case = sim.stage3.gate.random_cases의 한 벌. → (sim, Sil에 줄 IMU 설정)"""
    from sim.stage3 import gate31 as g31
    from sim.stage3 import head36 as h36
    from sim.stage3 import scenarios as sc
    from sim.walk.servo import WalkSim
    opt = g31.resolve(P, "R3")
    rand = None
    if case is not None:
        rand = dict(case)
        rand["com_mm"] = np.array(case["com_mm"])
    ws = WalkSim(opt["variant"], P, rand, volts=float(P.actuation.judge_voltage), kinds=opt["kinds"], servo_set="spec", xml_path=h36.fall_xml(P) if fall_model else None)
    ws.set_pose(sc.stand_pose(P))
    imu = {}
    if case is not None:
        imu = {"imu_noise_deg": float(case["imu_noise_deg"]), "seed": int(case["seed"]), "servo_delay_s": max(0.0, float(case["latency_s"]) - 0.0043)}
    return ws, imu


class Watch:
    """펌웨어 주기마다: 넘어짐·반사·'들려서 기움', 몸통 기울기, 기우는 각속도, 감시. 물리 걸음마다: 발바닥이 뜬 각, 폰 하중."""

    def __init__(self, s, P):
        from sim.stage3 import head36 as h36
        self.s = s
        m = s.sim.m
        self.feet = [m.body(f"{k}_foot").id for k in ("l", "r")]
        self.probe = h36.PhoneProbe(s.sim, P)
        self.on = False
        self.tilt = self.rate = self.foot = self.lean = 0.0
        self.reflex = self.slow = self.fallen = False
        self.keys = set()
        self.track = 0.0
        self.arm_i = [s.core.joints.index(f"{k}_{a}") for k in ("l", "r") for a in ARMS]
        self.arm_sim = [s.sim.joints.index(f"{k}_{a}") for k in ("l", "r") for a in ARMS]
        prev = s.plant.on_step

        def on_step(sim_):
            if prev is not None:
                prev(sim_)
            if not self.on:
                return
            d = sim_.d
            for f in self.feet:
                self.foot = max(self.foot, abs(math.degrees(math.asin(max(-1.0, min(1.0, -float(d.xmat[f].reshape(3, 3)[2, 0])))))))
            self.probe(sim_)
        s.plant.on_step = on_step

    def cycle(self, s_):
        if not self.on:
            return
        x = s_.state()
        self.tilt = max(self.tilt, math.degrees(math.acos(max(-1.0, min(1.0, x["cos_tilt"])))))
        self.rate = max(self.rate, x["rate_peak"])
        self.lean = max(self.lean, math.degrees(x["gesture_lean"]))
        self.reflex |= x["reflex"]
        self.slow |= x["tilted_slow"]
        self.fallen |= x["act"] == "FALLEN"
        if x["gesture"]:
            self.keys.add(x["gesture_key"])
        q = s_.sim.joint_angles()
        self.track = max(self.track, float(np.max(np.abs(np.degrees(x["target"][self.arm_i]) - np.degrees(q[self.arm_sim])))))


def _stats(sim, t0, t1):
    """기록한 서보 토크에서 [t0, t1) 구간의 관절마다 순간 최대, Σ τ² dt, 길이."""
    t, tau, _q = sim.torques()
    k = (t >= t0) & (t < t1)
    x = tau[k].astype(float)
    dt = float(sim.dt)
    return np.abs(x).max(axis=0), (x * x).sum(axis=0) * dt, float(k.sum()) * dt


def short_gate(sim, stand_win, move_win, window_s: float) -> dict:
    """짧은 동작 게이트(sim.stage3.gate32.short_judge와 같은 계산): 관절마다 순간 최대 ÷ 순간 한도, (그 동작 한 번 + 나머지를 서기 RMS로 채운 창의 RMS) ÷ 연속 한도."""
    from sim.stage3.gate32 import fill_rms
    _pk, ss0, d0 = _stats(sim, *stand_win)
    pk, ss, dur = _stats(sim, *move_win)
    stand_rms = np.sqrt(ss0 / max(d0, 1e-9))
    rows, worst = {}, (0.0, None, None)
    for i, j in enumerate(sim.joints):
        rms60 = fill_rms(float(ss[i]), dur, float(stand_rms[i]), window_s)
        pr, rr = float(pk[i]) / float(sim.sp[i]["peak_lim"]), rms60 / float(sim.sp[i]["rms_lim"])
        rows[j] = {"peak": round(float(pk[i]), 3), "peak_ratio": round(pr, 3), "rms60": round(rms60, 3), "rms_ratio": round(rr, 3), "stand_rms": round(float(stand_rms[i]), 3)}
        for v, kind in ((pr, "순간"), (rr, "1분 RMS")):
            if v > worst[0]:
                worst = (v, j, kind)
    return {"worst": round(worst[0], 3), "worst_joint": worst[1], "worst_kind": worst[2], "duration_s": round(dur, 2), "joints": rows,
            "pass": bool(all(r["peak_ratio"] < 1.0 and r["rms_ratio"] <= 1.0 for r in rows.values()))}


def run_one(name: str, side: int = 0, speed: int = 0, case=None, gaze=None, detail=False) -> dict:
    """서서(앞뒤 추정이 가라앉은 뒤) 몸짓 하나를 펌웨어로. gaze = (팬, 틸트, 몸짓과 같이 보낼 새 시선 팬·틸트 또는 None)."""
    from sim.sil.harness import Sil
    P = load()
    ws, imu = gate_sim(P, case)
    s = Sil(sim=ws, imu=imu)
    w = Watch(s, P)
    s.run(0.3)
    s.phone.set_mode("STAND")
    s.run(3.0 + float(P.stage3.com_x_est.pre_s))
    if gaze is not None:
        s.phone.gaze(gaze[0], gaze[1])
        s.run(1.5)
    s.plant.record = True
    ta = float(ws.d.time)
    s.run(3.0)                                                 # 서기 기준(1분 창을 채우는 값)
    tb = float(ws.d.time)
    x0 = s.state()
    ready = x0["act"] == "HOLD" and not ws.fallen()
    p0, yaw0 = ws.d.qpos[0:2].copy(), _yaw(ws.d.qpos)
    w.on = True
    s.phone.gesture(name, side, speed)
    if gaze is not None and len(gaze) > 2 and gaze[2] is not None:
        s.phone.gaze(gaze[2], gaze[3])                         # 몸짓과 같은 때에 시선도 움직인다(겹침)
    T = sum(spec()["moves"][name]["t"]) * scale_of(speed)
    s.run(T + 3.0, on_cycle=w.cycle, until=lambda s_: bool(s_.phone.gesture_results()) and not s_.state()["gesture"])
    tc = float(ws.d.time)
    s.run(1.0, on_cycle=w.cycle)                               # 끝난 뒤 가라앉는 것까지
    td = float(ws.d.time)
    x = s.state()
    res = s.phone.gesture_results()
    gate = short_gate(ws, (ta, tb), (tb, td), float(P.stage3.motions32.short_window_s))
    ph = w.probe.summary()
    out = {"name": name, "side": side, "speed": speed or 100, "case": None if case is None else int(case["seed"]), "ready": bool(ready),
           "result": res[-1][2] if res else None, "seconds": round(tc - tb, 2), "act": x["act"], "fell": bool(ws.fallen()), "fallen_event": bool(w.fallen),
           "reflex": bool(w.reflex), "tilted_slow": bool(w.slow), "mon_blocked": int(x["mon_blocked"] - x0["mon_blocked"]),
           "tilt_max_deg": round(w.tilt, 1), "rate_peak": round(w.rate, 2), "foot_lift_deg": round(w.foot, 2), "arm_track_deg": round(w.track, 1),
           "drift_mm": round(float(np.hypot(*(ws.d.qpos[0:2] - p0))) * 1000.0, 1), "yaw_deg": round(math.degrees(_wrap(_yaw(ws.d.qpos) - yaw0)), 1),
           "keys": len(w.keys), "gate": {k: v for k, v in gate.items() if detail or k != "joints"}, "phone_n": ph["worst_n"], "phone_x3": round(3.0 * ph["worst_n"], 2),
           "events": [e for e in s.phone.event_names() if e != "GESTURE_DONE"]}
    out["ok"] = bool(ready and out["result"] == "done" and x["act"] == "HOLD" and not out["fell"] and not w.fallen and not w.reflex and not w.slow and out["mon_blocked"] == 0)
    return out


# ---------------------------------------------------------------- 몸짓 도중 넘어짐
PUSH_AT = {"wave": 2.6, "point": 2.0, "hug": 3.0, "bow": 1.6, "nod": 0.35, "talk": 1.3}      # 몸짓을 시작하고 밀 때까지(s, 속도 100%) — 가장 뻗은 때


def _fall_job(args):
    from sim.sil.falls import fall_run_sil
    tag, gest, case = args
    r = fall_run_sil(_P(), case, gesture=gest)
    r["set"] = tag
    return r


def fall_cases() -> list:
    """몸짓마다: 3.6의 기본 묶음(앞·뒤·옆 40번)을 몸짓 도중에. 인사는 거기에 약하게 민 것(충격량 0.6배 — 겨우 넘어가는 쪽)과
    천천히 민 것(앞으로 2.6~4.4 N을 4초 동안 — 각속도가 거의 없이 넘어간다)을 더한다."""
    from sim.stage3 import head36 as h36
    P = _P()
    base = h36.fall_cases(P)
    out = []
    for nm in names():
        for sd in variants(nm)[:2]:
            out += [(f"{nm}:{sd}", (nm, sd, 0, PUSH_AT[nm]), c) for c in base]
    out += [("bow:weak", ("bow", 0, 0, PUSH_AT["bow"]), dict(c, impulse_ns=0.6 * c["impulse_ns"])) for c in base]
    slow = [dict(base[i % 10], angle_deg=ang, impulse_ns=f * 4.0, push_s=4.0, pan=pan, tilt=0.0) for i, (ang, f, pan) in enumerate(
        (a_, f_, p_) for a_ in (0.0, 15.0, -15.0) for f_ in (2.6, 3.2, 3.8, 4.4) for p_ in (0.0, 40.0))]
    out += [("bow:slow", ("bow", 0, 50, 3.4), c) for c in slow]       # 속도 50%: 숙여 버티는 시간이 1.6초 — 그 사이에 넘어가게
    return out


def falls(jobs=12, log=print) -> dict:
    todo = fall_cases()
    with mp.get_context("spawn").Pool(jobs, maxtasksperchild=20) as pool:
        rows = pool.map(_fall_job, todo, chunksize=1)
    by = {}
    for r in rows:
        b = by.setdefault(r["set"], {"n": 0, "fell": 0, "screen_first": 0, "screen_first_spec": 0, "screen_any_spec": 0, "reflex": 0, "fallen": 0, "no_reflex_fell": 0, "rate_min": None})
        b["n"] += 1
        b["fell"] += r["fell"]
        b["screen_first"] += r["screen_first"]
        b["screen_first_spec"] += r["screen_first_spec"]
        b["screen_any_spec"] += r["screen_any_spec"]
        b["reflex"] += r["fw"]["reflex_dt"] is not None
        b["fallen"] += r["fw"]["fallen_dt"] is not None
        b["no_reflex_fell"] += bool(r["fell"] and r["fw"]["reflex_dt"] is None)
        if r["fell"] and r["fw"]["rate_peak"] is not None:
            b["rate_min"] = r["fw"]["rate_peak"] if b["rate_min"] is None else min(b["rate_min"], r["fw"]["rate_peak"])
    out = {"n": len(rows), "by_set": by, "total": {k: sum(v[k] for v in by.values()) for k in ("n", "fell", "screen_first", "screen_first_spec", "screen_any_spec", "reflex", "no_reflex_fell")}, "rows": rows}
    (OUT.parent / "stage43_gesture_falls.json").write_text(json.dumps(out, ensure_ascii=False, default=float), encoding="utf-8")
    for k, v in by.items():
        log(f"{k:10s} {v}")
    log(f"모두       {out['total']}")
    return out


def _yaw(q) -> float:
    w, x, y, z = q[3:7]
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _job(args):
    kw = dict(args)
    try:
        return run_one(**kw)
    except Exception as e:                                     # 한 벌이 죽어도 묶음은 끝까지
        return {"name": kw.get("name"), "side": kw.get("side"), "speed": kw.get("speed"), "case": None if kw.get("case") is None else int(kw["case"]["seed"]), "ok": False, "error": repr(e)[:200]}


def names() -> list:
    return list(spec()["moves"])


def variants(name: str) -> list:
    """그 몸짓에서 뜻이 있는 side(팔을 안 쓰는 몸짓은 0만)."""
    return list(SIDES) if spec()["moves"][name]["flags"] & 3 else [0]


def summarize(rows: list) -> dict:
    """몸짓 × side마다: 이름값(속도마다)과 무작위 벌."""
    out = {}
    for r in rows:
        k = f"{r['name']}:{r['side']}"
        e = out.setdefault(k, {"name": r["name"], "side": r["side"], "nominal": {}, "random": {}})
        if r.get("case") is None:
            e["nominal"][str(r["speed"])] = {kk: r.get(kk) for kk in ("ok", "result", "seconds", "mon_blocked", "tilt_max_deg", "rate_peak", "foot_lift_deg", "arm_track_deg", "drift_mm", "phone_x3")} | \
                {"worst": (r.get("gate") or {}).get("worst"), "worst_joint": (r.get("gate") or {}).get("worst_joint"), "worst_kind": (r.get("gate") or {}).get("worst_kind"), "gate_pass": (r.get("gate") or {}).get("pass")}
        else:
            e["random"].setdefault(str(r["speed"]), []).append(r)
    for e in out.values():
        for sp, rr in list(e["random"].items()):
            ok = [r for r in rr if r.get("ok")]
            g = [r["gate"]["worst"] for r in ok]
            e["random"][sp] = {"n": len(rr), "ok": len(ok), "fell": sum(bool(r.get("fell") or r.get("fallen_event")) for r in rr), "reflex": sum(bool(r.get("reflex")) for r in rr),
                               "mon_blocked": sum(int(r.get("mon_blocked") or 0) for r in rr), "gate_pass": sum(bool(r["gate"]["pass"]) for r in ok),
                               "worst_p50": round(float(np.percentile(g, 50)), 3) if g else None, "worst_p90": round(float(np.percentile(g, 90)), 3) if g else None, "worst_max": round(max(g), 3) if g else None,
                               "tilt_max": max((r["tilt_max_deg"] for r in ok), default=None), "foot_lift_max": max((r["foot_lift_deg"] for r in ok), default=None),
                               "phone_x3_max": max((r["phone_x3"] for r in ok), default=None), "errors": [r.get("error") for r in rr if r.get("error")][:3],
                               "bad": [r["case"] for r in rr if not r.get("ok")][:8]}
    return out


def bundle(quick=False, jobs=12, n_random=None, log=print) -> dict:
    from sim.stage3.gate import random_cases
    P = load()
    paths, clear, rates = [], [], {}
    for nm in names():
        for sd in variants(nm):
            paths.append(path_check(nm, sd))
            clear.append(clearance(nm, sd))
        rates[nm] = {str(sp): peak_rates(nm, sp) for sp in (100, 150)}
        mine = [p for p in paths if p["name"] == nm]
        log(f"길 {nm}: 감시 막음 {sum(p['blocked'] for p in mine)} / {sum(p['samples'] for p in mine)}, 그만두는 길 막음 {sum(p['abort_blocked'] for p in mine)} / {sum(p['abort_samples'] for p in mine)} "
            f"({sum(p['aborts'] for p in mine)}곳에서 그만둠) · 틈 {[c['min_mm'] for c in clear if c['name'] == nm]}", flush=True)
    todo = [{"name": nm, "side": sd, "speed": sp} for nm in names() for sd in variants(nm) for sp in (50, 100, 150)]
    if not quick:
        cases = random_cases(P, int(P.stage3.random.n) if n_random is None else n_random, int(P.stage3.random.seed))
        todo += [{"name": nm, "side": sd, "speed": sp, "case": c} for nm in names() for sd in variants(nm)[:2] for sp in (100, 150) for c in cases]
    with mp.get_context("spawn").Pool(jobs, maxtasksperchild=40) as pool:
        rows = pool.map(_job, todo, chunksize=1)
    S = summarize(rows)
    out = {"paths": paths, "clearance": clear, "rates": rates, "summary": S, "rows": rows}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, ensure_ascii=False, default=float), encoding="utf-8")
    for k, e in S.items():
        n = e["nominal"]
        log(f"{k:8s} 이름값 " + " · ".join(f"{sp}% {'통과' if v['ok'] and v['gate_pass'] else '미달'} 비 {v['worst']}({v['worst_joint']} {v['worst_kind']}) 기울기 {v['tilt_max_deg']}° 폰×3 {v['phone_x3']} N" for sp, v in n.items()))
        for sp, v in e["random"].items():
            log(f"         무작위 {sp}%: {v['ok']}/{v['n']} 넘어짐 {v['fell']} 반사 {v['reflex']} 감시 {v['mon_blocked']} 게이트 {v['gate_pass']} 비 가운데 {v['worst_p50']} · 90% {v['worst_p90']} · 최대 {v['worst_max']} 못 넘은 벌 {v['bad']}")
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", nargs="?", default="all")
    ap.add_argument("args", nargs="*")
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--jobs", type=int, default=12)
    ap.add_argument("--random", type=int, default=None)
    a = ap.parse_args()
    if a.cmd == "falls":
        falls(a.jobs)
    elif a.cmd == "one":
        r = run_one(a.args[0], int(a.args[1]) if len(a.args) > 1 else 0, int(a.args[2]) if len(a.args) > 2 else 0, detail=True)
        j = r["gate"].pop("joints")
        print(json.dumps(r, ensure_ascii=False, indent=1))
        for k, v in sorted(j.items(), key=lambda kv: -max(kv[1]["peak_ratio"], kv[1]["rms_ratio"]))[:6]:
            print(f"  {k:18s} 순간 {v['peak']:.3f} N·m(비 {v['peak_ratio']:.2f}) · 1분 RMS {v['rms60']:.3f}(비 {v['rms_ratio']:.2f}) · 서기 RMS {v['stand_rms']:.3f}")
    else:
        bundle(a.quick, a.jobs, a.random)
