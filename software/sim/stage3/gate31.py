"""단계 3.1: 판정 조건 고침과 값싼 서보 안 비교(사용자 답 2026-11-10).

    python -m sim.stage3.gate31 search     # 안마다·보행마다 걸음새 찾기 → sim/stage3/best31.yaml (약 15분)
    python -m sim.stage3.gate31 gate       # 고른 걸음새로 게이트: 10.2·11.1 V 이름값 + 10.2 V 64벌 → out/reports/stage31.json

판정(사용자 답 1~4):
- 순간 최대 < 그 전압(10.2 V) 스톨의 80%, 10초 창 RMS ≤ 기준 전압 스톨의 20%(N·m 고정, Feetech는 임시). 감속 관절은 서보 축 토크로.
- 한 발 서기: 체중 이동·3초 유지·복귀·서기를 담은 10초 창 RMS. 넘을 때만 몸통 6° 기울임(한 발 서기에만).
- 보행 게이트: 0.10 m/s·10.2 V·20초, 64벌 중 61벌 이상 안 넘어짐. 옆걸음 게이트 한 걸음 40 mm, 60 mm는 되는 최대값 기록.
걸음새(무릎 굽힘·걸음 시간·두 발 비율·발 들기·옆 흔들림·몸통 옆 기울임)는 안마다 찾는다(search).
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import time
from concurrent.futures import ProcessPoolExecutor

import mujoco
import numpy as np
import yaml

from cad import ROOT
from cad.params import load
from sim.stage3 import scenarios as sc
from sim.stage3.gate import _Override, _clean, judge, random_cases
from sim.stage3.servo import option_kinds

OUT = ROOT / "out" / "reports" / "stage31.json"
BEST = ROOT / "software" / "sim" / "stage3" / "best31.yaml"
OPTIONS = ("A", "B", "C", "C2", "R1", "R2")
SEARCH_SCEN = ("fwd_10", "fwd_15", "side_40")
GAIT_KEYS = ("knee", "step_s", "double_ratio", "step_height", "sway", "lean")
BRANCHES = ("neck", "r_arm", "l_arm", "r_hip", "r_shin", "l_hip", "l_shin")


# ---------------------------------------------------------------- 안·걸음새
def resolve(P, option, override=None):
    o = P.stage3.options[option]
    kinds = option_kinds(P, option, list(P.joints), override)
    gear = None
    if "gear" in o:
        gear = {k: (list(v) if isinstance(v, tuple) else v) for k, v in dict(o.gear).items()}
    return {"variant": o.variant, "kinds": kinds, "gear": gear}


def servo_cost(P, kinds):
    return round(sum(P.actuators[k].price for k in kinds.values()), 2)


def gait_cfg(P, scen, gp=None):
    g = P.stage3.gait
    cfg = {k: g.get(k, 0.0) for k in GAIT_KEYS}
    cfg.update(gp or {})
    w = P.stage3.walks31[scen]
    T = cfg["step_s"]
    cfg["vx"] = float((gp or {}).get("vx", w.get("vx", 0.0)))     # 단계 3.2 무릎 찾기는 걸음새에 속도를 넣는다(0.08~0.10)
    cfg["wz"] = float(w.get("wz", 0.0))
    cfg["vy"] = float(w.get("side_mm", 0.0)) / 1000 / (2 * T)
    return cfg


class Probe31:
    """명령마다: 고관절 롤 최대(목표), 감시(FastMonitor) 막음. dist_every 명령마다 손–다리 최소 거리(실제 형상)."""

    def __init__(self, sim, monitor_every=0, dist_every=5):
        from sim.collision.monitor import FastMonitor
        m = sim.m
        self.sim, self.k = sim, 0
        self.monitor_every, self.dist_every = monitor_every, dist_every
        self.pairs = []
        for s in ("l", "r"):
            hand = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name == f"{s}_forearm"
                    and not m.geom(g).name.endswith("fasteners")]
            leg = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name in {f"{s}_hip_roll_link", f"{s}_thigh", f"{s}_shin"}
                   and not m.geom(g).name.endswith("fasteners")]
            self.pairs += [(a, b) for a in hand for b in leg]
        self.mon = FastMonitor() if monitor_every else None
        self.min_d, self.roll_out, self.roll_in = math.inf, 0.0, 0.0
        self.blocked, self.checked, self.blocked_pairs = 0, 0, {}
        self.ank_min = math.inf
        self.ft = np.zeros(6)

    def __call__(self, tg):
        self.k += 1
        for s, sg in (("l", 1), ("r", -1)):
            v = sg * tg[f"{s}_hip_roll"]
            self.roll_out, self.roll_in = max(self.roll_out, v), max(self.roll_in, -v)
            self.ank_min = min(self.ank_min, tg[f"{s}_ankle_pitch"])
        if self.mon is not None and self.k % self.monitor_every == 0:
            rg = self.mon.ranges
            cl = {j: min(max(v, rg[j][0]), rg[j][1]) if j in rg else v for j, v in tg.items()}
            self.checked += 1
            hit = self.mon.check_fast(cl)
            if hit:
                self.blocked += 1
                for i in hit:
                    a, b, _ = self.mon.pairs[i]
                    key = f"{self.mon.boxes[a]['link']}–{self.mon.boxes[b]['link']}"
                    self.blocked_pairs[key] = self.blocked_pairs.get(key, 0) + 1
        if self.dist_every and self.k % self.dist_every == 0:
            m, d = self.sim.m, self.sim.d
            self.min_d = min(self.min_d, min(mujoco.mj_geomDistance(m, d, a, b, 0.2, self.ft) for a, b in self.pairs) * 1000)

    def summary(self):
        return {"max_hip_roll_out_cmd": round(self.roll_out, 1), "max_hip_roll_in_cmd": round(self.roll_in, 1),
                "min_ankle_pitch_cmd": round(self.ank_min, 1),
                "min_hand_leg_mm": None if not math.isfinite(self.min_d) else round(self.min_d, 1),
                "monitor_blocked": self.blocked, "monitor_checked": self.checked, "monitor_pairs": self.blocked_pairs}


def walk31(P, option, scen, gp=None, rand=None, volts=None, seconds=None, monitor_every=0, dist_every=5, arm_fn=None,
           override=None, bias=None, keep_trace=False):
    """한 보행. 반환: 결과 사전(토크 판정·전류·이동·감시)과 (그림용) 기록."""
    opt = resolve(P, option, override)
    cfg = gait_cfg(P, scen, gp)
    seconds = float(P.stage3.walk_s if seconds is None else seconds)
    ov = {"step_height": cfg["step_height"], "double_ratio": cfg["double_ratio"]}
    if bias is not None:                       # False = 끔, dict = 적분 이득 덮어쓰기(예: {"ki_y": 0.3})
        b = dict(P.stage3.gait.bias)
        if isinstance(bias, dict):
            b.update(bias)
        elif not bias:
            b["ki_y"] = b["ki_x"] = 0.0
        ov["bias"] = b
    with _Override(P.stage3.gait, ov):
        sim = sc.Sim(opt["variant"], P, rand, volts=volts, kinds=opt["kinds"], gear=opt["gear"])
        try:
            w = sc.Walker(sim, P, knee=cfg["knee"])
        except ValueError as e:
            return {"ok": False, "error": str(e)[:60], "cfg": cfg}, None
        sc.settle(sim, P, knee=w.knee)
        w.pre_stand()                       # 단계 3.3 앞뒤 무게중심 추정을 켰을 때만: 걷기 전에 서서 수렴(기록 안 함)
        probe = Probe31(sim, monitor_every, dist_every)
        orig = sim.command

        def command(tg):
            probe(tg)
            orig(tg)
        sim.command = command
        T = cfg["step_s"]
        steps = sc.gait.plan(P, int(round(seconds / T)), vx=cfg["vx"], vy=cfg["vy"], wz_deg=cfg["wz"], step_s=T)
        tr = sc.gait.trajectory(P, steps, 1.0 / P.stage3.policy_hz, zc=w.zc, step_s=T, sway=cfg["sway"])
        fy = P.leg.hip_spacing / 2 / 1000
        lean = math.radians(cfg["lean"])

        def roll_fn(k, ph):
            if not lean:
                return 0.0
            fl, fr = tr["foot"]["l"][k], tr["foot"]["r"][k]
            mid = (fl[:2] + fr[:2]) / 2
            yw = 0.5 * (fl[3] + fr[3])
            d = float(np.dot(tr["com"][k] - mid, [-math.sin(yw), math.cos(yw)]))
            return -lean * float(np.clip(d / fy, -1.0, 1.0))     # 무게중심이 −y(오른발 디딤)면 머리를 −y로 = 롤 +
        try:
            ok = w.run_traj(tr, arm_fn=arm_fn, roll_fn=roll_fn)
        except ValueError as e:
            return {"ok": False, "error": str(e)[:60], "cfg": cfg}, None
    res = summarize(P, sim, w, tr, ok, probe, cfg, opt)
    return res, (sim, w, tr) if keep_trace else None


def summarize(P, sim, w, tr, ok, probe, cfg, opt):
    st, (t, tau, q) = judge(P, sim)
    worst = max(max(v["peak"] / v["peak_lim"], v["rms"] / v["rms_lim"]) for v in st.values())
    dt = sim.dt
    # 가지별 공급 전류(서보 3개 이하가 한 가지)
    I = sim.currents()
    br = {}
    for b in BRANCHES:
        cols = [i for i, j in enumerate(sim.joints) if P.joints[j].branch == b]
        x = I[:, cols].sum(axis=1)
        from sim.stage3.servo import window_rms
        br[b] = {"peak_a": round(float(x.max()), 2), "rms10_a": round(window_rms(x, dt, P.stage3.gate.rms_window_s), 2),
                 "mean_a": round(float(x.mean()), 2)}
    total = I.sum(axis=1)
    # 계획 관절 속도 ÷ 그 서보 무부하 속도(감속 관절은 × 비)
    qd = np.abs(np.gradient(np.radians(w.plan_Q), float(tr["t"][1] - tr["t"][0]), axis=0))
    vr = {}
    for i, j in enumerate(sim.joints):
        if any(x in j for x in ("hip", "knee", "ankle")):
            n = sim.gear[i][0] if i in sim.gear else 1.0
            vr[j] = round(float(qd[:, i].max() * n / sim.w0[i]), 2)
    plan_d = float(np.linalg.norm(tr["com"][-1] - tr["com"][0]))
    moved = sim.d.qpos[:2] - w.origin
    return {"ok": bool(ok), "fell_at": None if ok else round(sim.d.time, 2), "cfg": cfg, "joints": st,
            "worst": round(worst, 3), "moved_mm": round(float(np.linalg.norm(moved)) * 1000, 1), "plan_mm": round(plan_d * 1000, 1),
            "yaw_deg": round(math.degrees(2 * math.atan2(sim.d.qpos[6], sim.d.qpos[3])), 1),
            "plan_yaw_deg": round(math.degrees(tr["foot"]["l"][-1][3]), 1), "ik_miss": w.ik_miss, "plan_speed_ratio": vr,
            "branch": br, "total_peak_a": round(float(total.max()), 2), "total_mean_a": round(float(total.mean()), 2),
            "bias_mm": [round(float(x) * 1000, 2) for x in w.bias], "comx_b_mm": round(float(w.cx.b) * 1000, 2) if w.cx.on else None,
            "comx_events": w.cx.events if w.cx.on else None, "volts": sim.volts, "cost": servo_cost(P, opt["kinds"]),
            "kinds": opt["kinds"], **probe.summary()}


def score(r):
    """걸음새 고르기 점수(작을수록 좋음): 관절 최악 비 + 속도 포화·못 닿음·발목(감시)·덜 감 벌점. 넘어지면 무한."""
    if not r.get("ok"):
        return math.inf
    vsat = max(v["vsat_ms"] for v in r["joints"].values())
    s = r["worst"] + 0.005 * vsat + 0.5 * (r["ik_miss"] > 0)
    s += 0.5 * max(0.0, -40.0 - r["min_ankle_pitch_cmd"]) / 2         # 발목 피치 −40° 아래는 감시가 막는다(2.1 결정 4)
    if r["plan_mm"] > 50:
        s += max(0.0, 0.85 - r["moved_mm"] / r["plan_mm"])
    return round(s, 4)


# ---------------------------------------------------------------- 걸음새 찾기
def _run(args):
    option, scen, gp, rand, seconds, volts, mon = args
    P = load()
    r, _ = walk31(P, option, scen, gp, rand=rand, seconds=seconds, volts=volts, monitor_every=mon, dist_every=0)
    r["score"] = score(r)
    r["gp"] = gp
    return option, scen, r


def search(options=OPTIONS, scens=SEARCH_SCEN, jobs=8, log=print, out=None, stage="3.1"):
    """안·보행마다: 1단(무릎·걸음 시간·발 들기) → 2단(두 발 비율·옆 흔들림·몸통 기울임) → 3단(앞 12개 + 기본을 무작위 16벌로).
    out: 결과 파일(기본 best31.yaml — 단계 3.2는 best32.yaml에 R0만)."""
    out = BEST if out is None else out
    P = load()
    best = {}
    rcases = random_cases(P, 16, 101)
    with ProcessPoolExecutor(jobs) as ex:
        for option in options:
            for scen in scens:
                t0 = time.time()
                g1 = [{"knee": k, "step_s": T, "step_height": h, "double_ratio": 0.15, "sway": 1.0, "lean": 0.0}
                      for k, T, h in itertools.product((25, 30, 35, 40, 45, 50), (0.4, 0.5, 0.6, 0.7), (10, 15))]
                r1 = [r for _, _, r in ex.map(_run, [(option, scen, gp, None, 10.0, None, 0) for gp in g1])]
                top = sorted(r1, key=lambda r: r["score"])[:3]
                g2 = []
                for r in top:
                    for ds, sw, ln in itertools.product((0.1, 0.2, 0.3), (0.8, 1.0, 1.2), (0.0, 3.0, 6.0)):
                        gp = dict(r["gp"])
                        gp.update({"double_ratio": ds, "sway": sw, "lean": ln})
                        g2.append(gp)
                r2 = [r for _, _, r in ex.map(_run, [(option, scen, gp, None, 10.0, None, 0) for gp in g2])]
                pool = sorted([r for r in r1 + r2 if math.isfinite(r["score"])], key=lambda r: r["score"])[:12]
                dflt = {k: P.stage3.gait[k] for k in GAIT_KEYS}            # 기본 걸음새도 후보에(튼튼한 경우가 많다)
                if all(r["gp"] != dflt for r in pool):
                    _, _, rd = _run((option, scen, dflt, None, 10.0, None, 0))
                    if math.isfinite(rd["score"]):
                        pool.append(rd)
                cand = []
                jobs_ = [(option, scen, r["gp"], c, 10.0, None, 0) for r in pool for c in rcases]
                rr_all = [x for _, _, x in ex.map(_run, jobs_)]
                for n, r in enumerate(pool):
                    rr = rr_all[n * len(rcases):(n + 1) * len(rcases)]
                    surv = sum(x["ok"] for x in rr)
                    wr = max([x["worst"] for x in rr if x["ok"]], default=math.inf)
                    cand.append((surv, wr, r))
                # 게이트는 넘어지지 않는 것(95%)이 먼저: 16벌 중 15벌 이상인 것 가운데 무작위 최악 토크 비가 작은 것,
                # 없으면 가장 많이 버틴 것
                good = [c for c in cand if c[0] >= len(rcases) - 1]
                cand = sorted(good, key=lambda c: (c[1], c[2]["score"])) if good else sorted(cand, key=lambda c: (-c[0], c[1]))
                if cand:
                    surv, wr, r = cand[0]
                    best.setdefault(option, {})[scen] = {"gp": r["gp"], "score": r["score"], "worst": r["worst"],
                                                         "random16_survive": surv, "random16_worst": wr,
                                                         "candidates": [{"gp": c[2]["gp"], "survive": c[0], "worst_random": c[1],
                                                                         "worst": c[2]["worst"]} for c in cand[:5]]}
                    log(f"{option} {scen}: {r['gp']} 점수 {r['score']} (관절 최악 {r['worst']}), 무작위 16벌 {surv}/16 최악 {wr} "
                        f"({time.time() - t0:.0f} s)")
                else:
                    best.setdefault(option, {})[scen] = None
                    log(f"{option} {scen}: 되는 걸음새 없음")
                cmd = "gate" + stage.replace(".", "") + " search"
                out.write_text(f"# 자동 생성 — python -m sim.stage3.{cmd}. 안·보행마다 고른 걸음새(단계 {stage})\n"
                               + yaml.safe_dump(_clean(best), allow_unicode=True, sort_keys=False), encoding="utf-8")
    return best


# ---------------------------------------------------------------- 게이트
BIAS_ON = {"ki_y": 0.3, "source": "load"}      # 단계 3.1 답 6 비교용(기본은 끔 — 보고서)


def _gate_walk(args):
    option, scen, gp, volts, mon, rand, keep = args[:7]
    bias = args[7] if len(args) > 7 else None
    P = load()
    arm_fn = None
    if rand is not None:
        out_roll = P.arm.walk_shoulder_roll_out
        T = gp["step_s"]

        def arm_fn(t, r=rand):
            a = r["arm_amp_deg"] * math.sin(math.pi / T * t + r["arm_phase"])
            return {"l_shoulder_pitch": a, "r_shoulder_pitch": -a, "l_shoulder_roll": out_roll, "r_shoulder_roll": -out_roll}
        rr = dict(rand)
        rr["com_mm"] = np.array(rand["com_mm"])
        rand = rr
    r, tr = walk31(P, option, scen, gp, rand=rand, volts=volts, monitor_every=mon, dist_every=5, arm_fn=arm_fn,
                   keep_trace=keep, bias=bias)
    if bias:
        scen = scen + "_bias"
    trace = None
    if keep and tr is not None:
        sim, w, trj = tr
        t, tau, q = sim.torques()
        trace = (t.astype(np.float32), tau.astype(np.float32), sim.currents().astype(np.float32))
    return option, scen, volts, rand is not None, r, trace


def _gate_static(args):
    option, name, volts, lean_min, rand = args
    P = load()
    opt = resolve(P, option)
    kw = {"volts": volts, "kinds": opt["kinds"], "gear": opt["gear"]}
    if rand is not None:
        rr = dict(rand)
        rr["com_mm"] = np.array(rand["com_mm"])
        rand = rr
    if name.startswith("single"):
        L = P.stage3.single_leg31
        phases = [(L.shift, "shift"), (L.lift, "lift"), (L.hold, "hold"), (L.lower, "lower"), (L.back, "back"), (L.stand, "stand")]
        out = sc.single_leg(P, opt["variant"], name[-1], rand=rand, lean_min=lean_min, phases=phases, sim_kw=kw)
    elif name == "stand":
        out = sc.stand(P, opt["variant"], rand=rand, sim_kw=kw)
    elif name == "squat":
        out = sc.squat(P, opt["variant"], rand=rand, sim_kw=kw)
    else:
        out = sc.arms(P, opt["variant"], name, rand=rand, sim_kw=kw)
    sim, ok = out[0], out[1]
    st, (t, tau, q) = judge(P, sim)
    worst = max(max(v["peak"] / v["peak_lim"], v["rms"] / v["rms_lim"]) for v in st.values())
    res = {"ok": bool(ok), "fell_at": None if ok else round(sim.d.time, 2), "joints": st, "worst": round(worst, 3),
           "duration_s": round(float(t[-1] - t[0]), 2) if len(t) else 0.0, "volts": volts, "lean_min": lean_min,
           "cost": servo_cost(P, opt["kinds"])}
    if len(out) > 2:
        res["lean_deg"] = round(float(out[2]), 2)
    return option, name, volts, lean_min, rand is not None, res


def gate(options=OPTIONS, jobs=8, n_random=None, log=print):
    P = load()
    best = yaml.safe_load(BEST.read_text(encoding="utf-8"))
    n_random = P.stage3.random.n if n_random is None else n_random
    cases = random_cases(P, n_random, P.stage3.random.seed)
    V, Vn = float(P.actuation.judge_voltage), float(P.stage3.voltage.nominal)
    res = {o: {"walk": {}, "walk_nominal_v": {}, "random": {}, "static": {}, "static_nominal_v": {}} for o in options}
    traces = {}
    walk_jobs, rjobs, sjobs = [], [], []
    for o in options:
        B = best.get(o) or {}
        gaits = {"fwd_10": B.get("fwd_10"), "fwd_15": B.get("fwd_15"), "side_40": B.get("side_40")}
        gaits["side_60"] = gaits["side_40"]
        gaits["turn_12"] = gaits["fwd_10"]
        for scen, g in gaits.items():
            if not g:
                continue
            walk_jobs.append((o, scen, g["gp"], V, 1, None, scen == "fwd_10"))
            walk_jobs.append((o, scen, g["gp"], Vn, 0, None, False))
            if scen in SEARCH_SCEN:
                rjobs += [(o, scen, g["gp"], V, 5, c, False) for c in cases]
            if scen == "fwd_10" and o == "A":            # 답 6: 무게중심 쏠림 적분을 켠 것과 비교
                rjobs += [(o, scen, g["gp"], V, 5, c, False, BIAS_ON) for c in cases]
        for name in ("stand", "single_l", "single_r", "squat", "wave", "point", "hug"):
            sjobs.append((o, name, V, 0.0, None))
            sjobs.append((o, name, Vn, 0.0, None))
        sjobs += [(o, "single_r", V, 0.0, c) for c in cases]
    t0 = time.time()
    with ProcessPoolExecutor(jobs) as ex:
        for o, scen, v, rnd, r, trace in ex.map(_gate_walk, walk_jobs):
            res[o]["walk" if v == V else "walk_nominal_v"][scen] = r
            if trace is not None:
                traces[f"{o}__{scen}"] = trace
            log(f"[{time.time() - t0:6.0f}s] {o} {scen} {v} V: ok {r['ok']} 최악 {r.get('worst')}")
        for o, name, v, lm, rnd, r in ex.map(_gate_static, sjobs):
            if rnd:
                res[o]["random"].setdefault(name, []).append(r)
            else:
                res[o]["static" if v == V else "static_nominal_v"][name] = r
        log(f"[{time.time() - t0:6.0f}s] 정적 시나리오 끝")
        # 한 발 서기가 RMS를 넘는 안만 몸통 6°(사용자 답 2)
        lean_jobs = []
        for o in options:
            for name in ("single_l", "single_r"):
                r = res[o]["static"].get(name)
                if r and any(j.endswith("hip_roll") and not v["pass"] for j, v in r["joints"].items()):
                    lean_jobs.append((o, name, V, float(P.stage3.single_leg31.lean_if_fail), None))
        for o, name, v, lm, rnd, r in ex.map(_gate_static, lean_jobs):
            res[o]["static"][name + "_lean"] = r
        for o, scen, v, rnd, r, _ in ex.map(_gate_walk, rjobs):
            res[o]["random"].setdefault(scen, []).append(r)
        log(f"[{time.time() - t0:6.0f}s] 무작위 끝")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(_clean({"options": res, "best": best, "n_random": n_random,
                                      "volts": {"gate": V, "nominal": Vn}}), ensure_ascii=False), encoding="utf-8")
    flat = {}
    for k, (t, tau, I) in traces.items():
        flat[k + "__t"], flat[k + "__tau"], flat[k + "__i"] = t, tau, I
    from sim.stage3.servo import Sim
    order = Sim(P.stage3.options[options[0]].variant, P).joints      # 열 순서 = MJCF 관절 순서(params 순서와 다르다)
    np.savez_compressed(ROOT / "out" / "reports" / "stage31_traces.npz", joints=np.array(order), **flat)
    log(f"끝: {OUT.relative_to(ROOT)}")
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("search", "gate"))
    ap.add_argument("--options", default=",".join(OPTIONS))
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--n", type=int, default=None, help="무작위 벌 수(기본 params 64)")
    a = ap.parse_args()
    t0 = time.time()
    log = lambda s: print(f"[{time.time() - t0:7.1f}s] {s}", flush=True)
    opts = tuple(a.options.split(","))
    if a.what == "search":
        search(opts, jobs=a.jobs, log=log)
    else:
        gate(opts, jobs=a.jobs, n_random=a.n, log=log)


if __name__ == "__main__":
    main()
