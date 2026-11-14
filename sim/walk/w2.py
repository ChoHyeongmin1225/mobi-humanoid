"""보행 연구 W2 평가(설계 환경 — torch 없음): 학습한 정책(out/rl/<이름>/policy.npz)을 판정 모델에서 돌려 지표를 모은다.

    python -m sim.walk.w2 models                  # 판정 모델(평발·굴림 발) → out/sim/walk_judge_{flat,rocker}.xml (약 20초)
    python -m sim.walk.w2 sweep [--match 글자]     # 정책마다 속도마다 한 번(기준 값, 판정 모델) → out/reports/walk_w2_sweep.json
    python -m sim.walk.w2 robust [--n 1000]       # 조건마다 무작위 n회(속도 단계·밀림·무작위화) → out/reports/walk_w2_robust.json
    python -m sim.walk.w2 push                    # 밀림 회복(버티는 가장 큰 충격량, 앞·뒤·옆) → out/reports/walk_w2_push.json
    python -m sim.walk.w2 turn                    # 제자리 180° 돌기 시간 → out/reports/walk_w2_turn.json
    python -m sim.walk.w2 summary                 # → docs/reports/walk_w2/summary.json

정책 이름은 <조건>_<발>_<서보 구성>_s<씨앗>[_<변형>] (sim/walk/rl/train.py). 씨앗만 다른 것끼리 한 묶음(조건)으로 모은다.
문서 'MuJoCo RL 설계' 평가: 판정 모델에서 조건마다 1,000회(속도 단계·밀림 포함), 사람다움 지표 전부 기록.
판정 모델 = 단계 3.7의 것(부품끼리 접촉, 정지턱 스프링, 물리 1 ms). 굴림 발 후보는 아직 CAD가 없어 발바닥 접촉만 굴림 조각으로 바꾼다.
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import re
import time
from pathlib import Path

import mujoco
import numpy as np

from cad import ROOT
from sim import walk

RL = ROOT / "out" / "rl"
REP = ROOT / "out" / "reports"
SIDES = ("l", "r")
LIMIT_T = mujoco.mjtConstraint.mjCNSTR_LIMIT_TENDON
KEEP = ("speed", "froude", "step_time", "cadence_per_min", "step_length", "step_length_L", "step_width", "step_width_L", "double_support_ratio",
        "flight_ratio", "stance_ratio", "sway", "sway_L", "bob", "bob_L", "com_height", "midstance_knee_deg", "midstance_knee_deg_max",
        "heel_strike_ratio", "toe_off_ratio", "clearance_pass", "clearance_pass_min", "foot_lift_max", "mtc", "fall_ratio", "capture_err_x",
        "capture_err_y", "capture_err_x_L", "capture_err_y_L", "placement_r2_x", "placement_r2_y", "push_ratio", "push_lead_s", "speed_margin",
        "speed_margin_joint", "power_w", "cot", "power_act_w", "cot_act", "face_w_rms_dps", "face_w_max_dps", "face_a_rms", "face_a_max", "n_steps")


# ---------------------------------------------------------------- 판정 모델
def judge_xml(foot: str = "flat", rebuild: bool = False) -> str:
    """판정 모델 경로(out/sim). foot = 발 종류(flat·rocker·toe) + 발 간격('66'이면 발판을 옮긴 판) — sim/walk/rl_model.py와 같은 이름.
    평발 = 5-1 설계 그대로. 굴림 발·앞꿈치 굴림 = 그 모델에서 발바닥 접촉 상자만 굴림 조각(상자)으로 바꾼 것 — 발판 출력물은 바닥과 닿지 않게 한다
    (굴림 발은 발판을 새로 만드는 후보라 지금 발판 모양이 호 아래로 나온다)."""
    from sim.walk import rl_model
    P = walk.robot_params()
    kind, spacing = rl_model.split_variant(foot)
    src = rl_model.design_xml(spacing)
    tag = "flat" + (f"{spacing:.0f}" if spacing else "")
    flat = ROOT / "out" / "sim" / f"walk_judge_{tag}.xml"
    if rebuild or not flat.exists() or flat.stat().st_mtime < max(src.stat().st_mtime, (ROOT / "params" / "robot.yaml").stat().st_mtime):
        from sim.stage3 import judge
        txt = judge.build_xml(P, src)
        if spacing:                                          # 판정 모델이 params에서 더하는 발바닥 패드 형상도 같이 옮긴다
            txt = rl_model.shift_foot_y(txt, rl_model.foot_shift(spacing), pads_only=True)
        flat.parent.mkdir(parents=True, exist_ok=True)
        tmp = flat.with_suffix(f".{__import__('os').getpid()}.tmp")
        tmp.write_text(txt, encoding="utf-8")
        tmp.replace(flat)
    if kind == "flat":
        return str(flat)
    txt = flat.read_text(encoding="utf-8")
    m = mujoco.MjModel.from_xml_path(str(src))
    for s in SIDES:
        lines = []
        for name, gk, a in rl_model.foot_geoms(m, s, kind, shape="box"):
            attr = " ".join(f'{k}="{a[k]}"' for k in ("pos", "quat", "size") if k in a)
            lines.append(f'<geom name="{name}" type="{gk}" {attr} mass="0" contype="4" conaffinity="1" condim="4" friction="1 0.02 0.002" rgba="0.2 0.2 0.2 1"/>')
        for nm in ("sole", "sole_heel"):
            txt, n = re.subn(rf'[ \t]*<geom name="{s}_foot__{nm}" [^>]*?/>\n', "", txt, count=1)
            assert n == 1, f"{s}_foot__{nm}"
        txt, n = re.subn(rf'(<geom name="{s}_foot__\d+" [^>]*?)conaffinity="3"', r'\1conaffinity="2"', txt)
        assert n > 0
        anchor = f'<geom name="{s}_foot_pad__0"'
        assert anchor in txt
        txt = txt.replace(anchor, "\n".join(lines) + "\n" + anchor, 1)
    path = ROOT / "out" / "sim" / f"walk_judge_{foot}.xml"
    if not path.exists() or path.read_text(encoding="utf-8") != txt:
        path.write_text(txt, encoding="utf-8")
    return str(path)


class StopProbe:
    """판정 모델에서 걷는 동안 정지턱 하중: (관절, 방향)마다 최대 토크(N·m)와 닿은 물리 단계 수. 스프링 정지턱은 K × 넘은 각, 구속 정지턱은 구속력."""

    def __init__(self, sim, chain=None):
        from sim.stage3 import judge as J
        m = sim.m
        self.chain = chain
        self.tlim = J.limit_map(m)
        self.kspr = {(j, s): K for (j, s, K, _th) in J.spring_map(m).values()}
        self.ang = {}
        for (j, s), th in J.stop_angles(m).items():
            jid = m.joint(j).id
            self.ang[(j, s)] = (int(m.jnt_qposadr[jid]), float(th), 1.0 if s == "hi" else -1.0)
        self.max, self.steps, self.n = {}, {}, 0
        side = lambda b: (m.body(b).name or " ")[:2]
        self.leg = np.array([{"l_": 1, "r_": 2}.get(side(m.geom_bodyid[g]), 0) if any(k in m.body(m.geom_bodyid[g]).name for k in ("hip", "thigh", "shin", "ankle", "foot"))
                             else 0 for g in range(m.ngeom)])
        self.self_steps = 0                                  # 왼다리와 오른다리가 닿아 있은 물리 단계 수

    def __call__(self, sim):
        d = sim.d
        self.n += 1
        if d.ncon:
            a, b = self.leg[d.contact.geom1[:d.ncon]], self.leg[d.contact.geom2[:d.ncon]]
            if ((a * b) == 2).any():
                self.self_steps += 1
        for k, (qa, th, sg) in self.ang.items():
            ov = sg * (float(d.qpos[qa]) - th)
            if ov > 0.0 and k in self.kspr:
                self.max[k] = max(self.max.get(k, 0.0), self.kspr[k] * ov)
                self.steps[k] = self.steps.get(k, 0) + 1
        if self.tlim and d.nefc:
            ty = d.efc_type[:d.nefc]
            for i in np.nonzero(ty == LIMIT_T)[0]:
                k = self.tlim.get(int(d.efc_id[i]))
                f = abs(float(d.efc_force[i]))
                if k is not None and f > 0.0:
                    self.max[k] = max(self.max.get(k, 0.0), f)
                    self.steps[k] = self.steps.get(k, 0) + 1
        if self.chain is not None:
            self.chain(sim)

    def summary(self) -> dict:
        return {f"{j}:{s}": {"nm": round(v, 4), "time_ratio": round(self.steps.get((j, s), 0) / max(self.n, 1), 4)} for (j, s), v in sorted(self.max.items())}

    @property
    def self_contact_ratio(self) -> float:
        return round(self.self_steps / max(self.n, 1), 4)


# ---------------------------------------------------------------- 정책 목록
def runs(match: str | None = None, trials: bool = False) -> list:
    """내보낸 정책이 있는 실행 폴더 이름. 시험 실행(try·smoke)은 trials=True일 때만."""
    out = []
    for p in sorted(RL.glob("*/policy.json")):
        n = p.parent.name
        if not trials and re.search(r"_(try\d*\w*|smoke|arm0)$", n):      # arm0 = 팔 보상을 넣기 전의 첫 묶음(옮겨 둔 것)
            continue
        if match and match not in n:
            continue
        out.append(n)
    return out


def group(name: str) -> str:
    """씨앗만 다른 실행을 한 묶음으로: B3_flat_R3_s2_h5x06 → B3_flat_R3_h5x06."""
    return re.sub(r"_s\d+", "", name)


def spec_of(name: str) -> dict:
    return json.loads((RL / name / "policy.json").read_text(encoding="utf-8"))


# ---------------------------------------------------------------- 지표
def cut(lg, t0: float, t1: float):
    """기록의 [t0, t1) 구간만(시각은 기록 시작 기준)."""
    from dataclasses import replace
    t = lg.t - lg.t[0]
    k = (t >= t0) & (t < t1)
    A = lambda a: None if a is None else a[k]
    D = lambda d: None if d is None else {s: v[k] for s, v in d.items()}
    return replace(lg, t=lg.t[k], com=lg.com[k], com_vel=lg.com_vel[k], foot_pos=D(lg.foot_pos), foot_R=D(lg.foot_R), grf=D(lg.grf), cop=D(lg.cop),
                   q=A(lg.q), qd=A(lg.qd), tau=A(lg.tau), p_elec=A(lg.p_elec), head_w=A(lg.head_w), head_v=A(lg.head_v))


def measure(lg, trace=None) -> dict:
    """한 구간의 지표: sim.walk.metrics.analyze에서 고른 것 + 휘두르는 무릎 꼭대기·몸통 기울기(문서 H2 수정안·H5)."""
    from sim.walk import metrics
    c = walk.cfg()["metrics"]
    m = metrics.analyze(lg, c)
    out = {"ok": bool(m.get("ok"))}
    if not out["ok"]:
        return out
    for k in KEEP:
        v = m.get(k)
        out[k] = round(float(v), 5) if isinstance(v, (float, np.floating)) else v
    steps, _mask = metrics.find_steps(lg, c["contact_on"], c["contact_off"], c["min_gap_s"], c["min_run_s"])
    steps = steps[c["skip_first"]:len(steps) - c["skip_last"]]
    pk, sat = [], []
    for st in steps:
        if st.k_prev_to is None or st.k_ic - st.k_prev_to < 2:
            continue
        kn = lg.knee_angle(st.side)
        if kn is not None:
            pk.append(float(np.degrees(kn[st.k_prev_to:st.k_ic].max())))
    out["swing_knee_peak_deg"] = round(float(np.mean(pk)), 2) if pk else None
    if trace is not None and len(trace) > 10 and steps:
        tr = np.asarray(trace)
        t0, t1 = lg.t[steps[0].k_ic] - lg.meta.get("t0", 0.0), lg.t[steps[-1].k_ic] - lg.meta.get("t0", 0.0)
        k = (tr[:, 0] >= t0) & (tr[:, 0] <= t1)
        if k.sum() > 5:
            roll, pitch = np.degrees(tr[k, 4]), np.degrees(tr[k, 5])
            out["trunk_roll_amp_deg"] = round(float(0.5 * (np.percentile(roll, 97.5) - np.percentile(roll, 2.5))), 3)   # 몸통 좌우 기울기 진폭(뒤뚱 — H5)
            out["trunk_pitch_mean_deg"] = round(float(pitch.mean()), 3)
    return out


def _servo_stats(sim) -> dict:
    n = max(len(sim.log_t), 1)
    clip = sim.clip_steps / n
    i = int(np.argmax(clip))
    return {"sat_ratio_max": round(float(clip[i]), 4), "sat_joint": sim.joints[i], "sat_ratio_mean_leg": round(float(np.mean([clip[k] for k, j in enumerate(sim.joints)
            if any(x in j for x in ("hip", "knee", "ankle"))])), 4)}


# ---------------------------------------------------------------- 기준 값 스윕
def sweep_job(args) -> dict:
    """정책 하나를 속도 하나로 한 번(무작위화 없음). model: judge(판정 모델) · train(학습용 CPU 모델) · real(판정 모델 + 실물 서보 한계 —
    조건 B2의 정책을 B3와 같은 서보에서 돌려 본다. 묶음 이름에 '@real'이 붙는다)."""
    from sim.walk.policy import Runner
    name, vx, model, seconds = args
    sp = spec_of(name)
    xml = judge_xml(sp["foot"]) if model in ("judge", "real") else None
    r = Runner(RL / name, xml_path=xml, speed_limit=True if model == "real" else None)
    probe = {}

    def on_start(sim, _r):
        if model == "judge":
            probe["stop"] = StopProbe(sim, chain=sim.on_step)
            sim.on_step = probe["stop"]
    ok, lg = r.run(vx, seconds=seconds, phone=True, on_start=on_start)
    row = {"run": name, "group": group(name) + ("@real" if model == "real" else ""), "cond": sp["cond"], "foot": sp["foot"], "vx": vx, "model": model, "fell": not ok,
           "fell_at": None if ok else round(float(r.fell_at), 2)}
    row.update(measure(lg, r.trace) if ok else {"ok": False})
    row.update(_servo_stats(r.sim))
    row["phone_n"] = lg.meta.get("phone", {}).get("worst_n")
    if "stop" in probe:
        row["stops"] = probe["stop"].summary()
        row["self_contact_ratio"] = probe["stop"].self_contact_ratio
    return row


def sweep(match=None, model="judge", jobs=10, trials=False, seconds=None, out=None):
    C = walk.cfg()["w2"]
    names = runs(match, trials)
    for f in sorted({spec_of(n)["foot"] for n in names}):
        judge_xml(f)
    tasks = [(n, float(v), model, float(seconds or C["sweep_seconds"])) for n in names for v in C["speeds"]]
    if model == "judge":                                     # 조건 B2는 실물 서보 한계에서도 한 번 더(묶음 '…@real')
        tasks += [(n, float(v), "real", float(seconds or C["sweep_seconds"])) for n in names if spec_of(n)["cond"] == "B2" for v in C["speeds"]]
    t0 = time.time()
    with mp.get_context("spawn").Pool(jobs) as pool:
        rows = pool.map(sweep_job, tasks, chunksize=1)
    out = Path(out) if out else REP / f"walk_w2_sweep{'' if model == 'judge' else '_' + model}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"rows": rows, "speeds": C["speeds"], "seconds": tasks[0][3] if tasks else None}, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[w2] 스윕 {len(rows)}번 {time.time() - t0:.0f}s → {out}")
    return rows


def sweep_table(rows, keys=("speed", "step_length_L", "step_time", "midstance_knee_deg", "swing_knee_peak_deg", "heel_strike_ratio", "toe_off_ratio",
                            "sway", "fall_ratio", "cot", "face_w_rms_dps")) -> str:
    """묶음 × 속도마다 씨앗 평균(넘어지지 않은 것만)과 넘어진 수."""
    gs = sorted({r["group"] for r in rows})
    vs = sorted({r["vx"] for r in rows})
    lines = ["| 묶음 | 명령 m/s | 넘어짐 | " + " | ".join(keys) + " |", "| --- | --- | --- | " + " | ".join("---" for _ in keys) + " |"]
    for g in gs:
        for v in vs:
            rr = [r for r in rows if r["group"] == g and r["vx"] == v]
            ok = [r for r in rr if r.get("ok")]
            cells = []
            for k in keys:
                xs = [r[k] for r in ok if isinstance(r.get(k), (int, float))]
                cells.append("–" if not xs else f"{np.mean(xs):.3g}")
            lines.append(f"| {g} | {v:.2f} | {sum(1 for r in rr if r['fell'])}/{len(rr)} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


# ---------------------------------------------------------------- 조건 B0(지금 걸음)을 같은 판정 모델에서
def b0_job(args) -> dict:
    """지금 걸음(ZMP + LIPM 열린 루프)을 W0에서 속도마다 가장 나았던 걸음새로, 판정 모델에서 한 번."""
    from sim.stage3 import servo as sv
    from sim.walk import zmp
    vx, gp, servo_set, seconds = args
    P = walk.robot_params()
    variant = P.stage3.options[walk.cfg()["robot"]["option"]].variant
    sv.MODEL_OVERRIDE[variant] = judge_xml("flat")
    probe = {}

    def on_start(sim, _w):
        probe["stop"] = StopProbe(sim, chain=sim.on_step)
        sim.on_step = probe["stop"]
        probe["sim"] = sim
    info, lg = zmp.run(P, vx, gp, seconds=seconds, phone=True, on_start=on_start, servo_set=servo_set)
    row = {"run": f"B0_{servo_set}", "group": f"B0_flat_{servo_set}", "cond": "B0", "foot": "flat", "vx": vx, "model": "judge", "fell": not info.get("ok"),
           "fell_at": info.get("fell_at"), "gp": gp, "servo_set": servo_set}
    row.update(measure(lg) if lg is not None and info.get("ok") else {"ok": False})
    if "sim" in probe:
        row.update(_servo_stats(probe["sim"]))
        row["stops"] = probe["stop"].summary()
        row["self_contact_ratio"] = probe["stop"].self_contact_ratio
    row["phone_n"] = (lg.meta.get("phone", {}) if lg is not None else {}).get("worst_n")
    return row


def b0(jobs=10, seconds=None, out=None):
    C = walk.cfg()["w2"]
    w0 = json.loads((ROOT / "docs" / "reports" / "walk_w0" / "summary.json").read_text(encoding="utf-8"))
    judge_xml("flat")
    tasks = [(float(r["vx"]), r["gp"], ss, float(seconds or C["sweep_seconds"])) for r in w0["sweep"]["rows"] if r.get("gp") for ss in ("sysid", "spec")]
    with mp.get_context("spawn").Pool(jobs) as pool:
        rows = pool.map(b0_job, tasks, chunksize=1)
    out = Path(out) if out else REP / "walk_w2_b0.json"
    out.write_text(json.dumps({"rows": rows}, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[w2] B0 {len(rows)}번 → {out}")
    return rows


# ---------------------------------------------------------------- 무작위 평가(조건마다 n회)
def _rand(rng, Z: dict, joints) -> tuple:
    """한 번의 무작위화(문서 표): 마찰, 질량(머리), 무게중심, 서보 세기·속도, 전압, 지연, IMU 잡음, 회전자 관성·서보 마찰 배율."""
    u = lambda lo, hi: float(rng.uniform(lo, hi))
    st, sp_ = u(1 - Z["strength"], 1 + Z["strength"]), u(1 - Z["speed"], 1 + Z["speed"])
    rand = {"friction": u(*Z["friction"]), "strength": {j: st for j in joints}, "speed": {j: sp_ for j in joints},
            "latency_s": u(Z["latency_ms"][0], Z["latency_ms"][1]) / 1000.0, "imu_noise_deg": 0.5, "head_mass": u(-2 * Z["mass"], 2 * Z["mass"]),
            "com_mm": [u(-Z["com_mm"], Z["com_mm"]), u(-Z["com_mm"], Z["com_mm"]), 0.0], "seed": int(rng.integers(1 << 30)),
            "armature": u(*Z["armature_scale"]), "servo_friction": u(*Z["joint_friction_scale"])}
    return rand, u(*Z["volts"])


def robust_job(args) -> dict:
    """무작위 한 번: 속도 단계(구간마다 다른 명령) + 밀기 한 번 + 무작위화. 구간마다 지표."""
    from sim.walk.policy import Runner
    from sim.walk.push import Pusher
    name, seed = args
    C, Z = walk.cfg()["w2"], walk.cfg()["randomize"]
    R = C["robust"]
    rng = np.random.default_rng(seed)
    sp = spec_of(name)
    rand, volts = _rand(rng, Z, list(sp["default_pose"]))
    bl = float(rng.uniform(0.0, R["backlash_deg"]))
    r = Runner(RL / name, xml_path=judge_xml(sp["foot"]), rand=rand, volts=volts, backlash_deg=bl)
    seg, nseg = float(R["segment_s"]), int(R["segments"])
    speeds = [float(rng.choice(C["speeds"])) for _ in range(nseg)]
    wz = [float(rng.uniform(-R["wz"], R["wz"])) if rng.random() < R["turn_prob"] else 0.0 for _ in range(nseg)]
    t_push = float(rng.uniform(1.5, nseg * seg - 1.5))
    imp, deg = float(rng.uniform(0.0, R["impulse_max"])), float(rng.uniform(-180.0, 180.0))
    probe = {}

    def on_start(sim, _r):
        probe["stop"] = StopProbe(sim, chain=sim.on_step)
        sim.on_step = Pusher(sim, sim.d.time + t_push, imp, deg, walk.cfg()["push"]["push_s"], chain=probe["stop"])
    cmd = lambda t: (speeds[min(int(t // seg), nseg - 1)], 0.0, wz[min(int(t // seg), nseg - 1)])
    ok, lg = r.run(seconds=nseg * seg, phone=True, on_start=on_start, cmd_fn=cmd, ramp_s=1.0)
    row = {"run": name, "group": group(name), "seed": seed, "fell": not ok, "fell_at": None if ok else round(float(r.fell_at), 2),
           "speeds": speeds, "wz": [round(w, 2) for w in wz], "push": {"t": round(t_push, 2), "ns": round(imp, 3), "deg": round(deg, 1)},
           "rand": {"friction": round(rand["friction"], 2), "volts": round(volts, 2), "latency_ms": round(rand["latency_s"] * 1000, 1), "backlash_deg": round(bl, 2),
                    "strength": round(rand["strength"][next(iter(rand["strength"]))], 3)},
           "phone_n": lg.meta.get("phone", {}).get("worst_n"), "stops": probe["stop"].summary(), "self_contact_ratio": probe["stop"].self_contact_ratio}
    row.update(_servo_stats(r.sim))
    segs = []
    t_end = r.fell_at if not ok else nseg * seg
    for i in range(nseg):                                    # 구간마다(밀린 구간·넘어진 구간·돌기 구간은 표시만 하고 지표는 곧은 걸음 구간만)
        a, b = i * seg, (i + 1) * seg
        e = {"vx": speeds[i], "wz": round(wz[i], 2), "pushed": bool(a <= t_push < b), "done": bool(b <= t_end)}
        if e["done"] and not e["pushed"] and wz[i] == 0.0:
            e.update(measure(cut(lg, a + R["settle_s"], b), r.trace))
        segs.append(e)
    row["segments"] = segs
    return row


def robust(n=1000, match=None, jobs=10, trials=False, out=None):
    """묶음(조건)마다 n회 — 씨앗 정책에 고르게 나눈다."""
    names = runs(match, trials)
    for f in sorted({spec_of(x)["foot"] for x in names}):
        judge_xml(f)
    by = {}
    for x in names:
        by.setdefault(group(x), []).append(x)
    tasks = []
    for g, xs in sorted(by.items()):
        for k in range(n):
            tasks.append((xs[k % len(xs)], 100000 + k))
    t0 = time.time()
    with mp.get_context("spawn").Pool(jobs) as pool:
        rows = pool.map(robust_job, tasks, chunksize=4)
    out = Path(out) if out else REP / "walk_w2_robust.json"
    out.write_text(json.dumps({"rows": rows, "n": n}, ensure_ascii=False), encoding="utf-8")
    print(f"[w2] 무작위 평가 {len(rows)}번 {time.time() - t0:.0f}s → {out}")
    return rows


def robust_table(rows) -> dict:
    """묶음마다: 넘어짐 수·비율, 밀기 세기별 넘어짐, 구간 지표(속도별 평균), 정지턱 하중 최대, 폰 하중 최대."""
    out = {}
    for g in sorted({r["group"] for r in rows}):
        rr = [r for r in rows if r["group"] == g]
        fell = [r for r in rr if r["fell"]]
        e = {"n": len(rr), "fell": len(fell), "fell_ratio": round(len(fell) / len(rr), 4)}
        bins = [(0.0, 0.2), (0.2, 0.4), (0.4, 0.6), (0.6, 0.8), (0.8, 1.0), (1.0, 9.9)]
        e["fell_by_push_ns"] = {f"{a:.1f}~{b:.1f}": [sum(1 for r in rr if a <= r["push"]["ns"] < b and r["fell"]), sum(1 for r in rr if a <= r["push"]["ns"] < b)] for a, b in bins}
        seg = [s for r in rr for s in r["segments"] if s.get("ok")]
        by_v = {}
        for v in sorted({s["vx"] for s in seg}):
            ss = [s for s in seg if s["vx"] == v]
            by_v[f"{v:.2f}"] = {"n": len(ss), **{k: round(float(np.mean([s[k] for s in ss if isinstance(s.get(k), (int, float))])), 4)
                                               for k in ("speed", "step_length_L", "step_time", "midstance_knee_deg", "swing_knee_peak_deg", "heel_strike_ratio",
                                                         "toe_off_ratio", "sway", "bob", "fall_ratio", "capture_err_x", "cot", "face_w_rms_dps", "trunk_roll_amp_deg",
                                                         "clearance_pass", "step_width")
                                               if any(isinstance(s.get(k), (int, float)) for s in ss)}}
        e["by_speed"] = by_v
        stops = {}
        for r in rr:
            for k, v in (r.get("stops") or {}).items():
                s_ = stops.setdefault(k, {"nm_max": 0.0, "runs": 0})
                s_["nm_max"] = max(s_["nm_max"], v["nm"])
                s_["runs"] += 1
        e["stops"] = stops
        ph = [r["phone_n"] for r in rr if r.get("phone_n") is not None and not r["fell"]]
        e["phone_n_max"] = round(max(ph), 3) if ph else None
        e["phone_n_p99"] = round(float(np.percentile(ph, 99)), 3) if ph else None
        out[g] = e
    return out


# ---------------------------------------------------------------- 밀림 회복
def push_trial(args) -> bool:
    from sim.walk.policy import Runner
    from sim.walk.push import Pusher
    name, vx, seconds, t_push, impulse, deg = args
    C = walk.cfg()
    sp = spec_of(name)
    r = Runner(RL / name, xml_path=judge_xml(sp["foot"]))

    def on_start(sim, _r):
        sim.on_step = Pusher(sim, sim.d.time + t_push, impulse, deg, C["push"]["push_s"], chain=sim.on_step)
    ok, _lg = r.run(vx, seconds=seconds, on_start=on_start, every=1000)
    moved = float(np.hypot(r.sim.d.qpos[0], r.sim.d.qpos[1]))
    return bool(ok and moved >= C["push"]["moved_min"] * vx * (seconds - 1.0))


def push(match=None, jobs=10, trials=False, vx=None, out=None):
    """정책마다 W0와 같은 방법(방향 4 × 걸음 위상 n, 이분법)으로 버티는 가장 큰 충격량."""
    from sim.walk import push as P0
    from sim.walk.policy import step_time
    C = walk.cfg()
    vx = float(C["w2"]["push_vx"] if vx is None else vx)
    names = runs(match, trials)
    for f in sorted({spec_of(x)["foot"] for x in names}):
        judge_xml(f)
    res = {}
    for nme in names:
        sp = spec_of(nme)
        T = step_time(vx, sp["leg_m"], sp["human"])
        nph = C["push"]["phases"] if vx > 0 else 2           # 서 있을 때는 걸음 위상이 없다 — 두 때만
        tp = [C["push"]["after_s"] + 2 * T * i / nph for i in range(nph)]
        res[nme] = {"group": group(nme), "vx": vx, **P0.search(push_trial, (nme, vx, C["push"]["seconds"]), tp, jobs=jobs)}
        print(f"[w2] 밀림 {nme}: " + ", ".join(f"{d} {res[nme][d]['min']:.2f}" for d in P0.DIRS if d in res[nme]), flush=True)
    out = Path(out) if out else REP / ("walk_w2_push.json" if vx > 0 else "walk_w2_stand.json")
    out.write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    return res


def b0_push_trial(args) -> bool:
    """지금 걸음(B0)을 판정 모델에서 밀어 본다 — W0의 b0_trial과 같은 판정(끝까지 걷고 계획 거리의 moved_min 넘게)."""
    from sim.stage3 import servo as sv
    from sim.walk import zmp
    from sim.walk.push import Pusher
    vx, gp, seconds, servo_set, t_push, impulse, deg = args
    C = walk.cfg()
    P = walk.robot_params()
    sv.MODEL_OVERRIDE[P.stage3.options[C["robot"]["option"]].variant] = judge_xml("flat")

    def on_start(sim, _w):
        sim.on_step = Pusher(sim, sim.d.time + t_push, impulse, deg, C["push"]["push_s"], chain=sim.on_step)
    info, _lg = zmp.run(P, vx, gp, seconds=seconds, on_start=on_start, every=1000, servo_set=servo_set)
    return bool(info.get("ok") and info["moved_mm"] >= C["push"]["moved_min"] * info["plan_mm"])


def b0_push(jobs=10, out=None):
    """B0(게이트 걸음새 0.10 m/s)의 밀림 회복을 판정 모델에서 — 사양서 서보와 실물 값 서보 둘 다."""
    import yaml
    from sim.walk import push as P0
    C = walk.cfg()
    best = yaml.safe_load((ROOT / "sim" / "stage3" / "best33.yaml").read_text())["R3"]["fwd_10"]["gp"]
    T, n = float(best["step_s"]), int(C["push"]["phases"])
    tp = [float(C["push"]["after_s"] + 2 * T * i / n) for i in range(n)]
    judge_xml("flat")
    res = {}
    for ss in ("spec", "sysid"):
        res[f"B0_{ss}"] = {"group": f"B0_flat_{ss}", "vx": 0.10, "gp": best, **P0.search(b0_push_trial, (0.10, best, float(C["push"]["seconds"]), ss), tp, jobs=jobs)}
        print(f"[w2] B0 밀림({ss}): " + ", ".join(f"{d} {res[f'B0_{ss}'][d]['min']:.2f}" for d in P0.DIRS), flush=True)
    out = Path(out) if out else REP / "walk_w2_b0_push.json"
    out.write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    return res


# ---------------------------------------------------------------- 방향 전환
def turn_job(args) -> dict:
    """제자리에서 ωz 명령으로 180° 도는 데 걸린 시간(넘어지면 None)."""
    from sim.walk.policy import Runner
    name, wz, seconds = args
    sp = spec_of(name)
    r = Runner(RL / name, xml_path=judge_xml(sp["foot"]))
    ok, _lg = r.run(0.0, 0.0, wz, seconds=seconds, every=1000, ramp_s=0.3)
    tr = np.asarray(r.trace)
    yaw = np.unwrap(tr[:, 3])
    hit = np.nonzero(np.abs(yaw - yaw[0]) >= math.pi)[0]
    return {"run": name, "group": group(name), "wz": wz, "fell": not ok, "t_180": round(float(tr[hit[0], 0]), 2) if len(hit) else None,
            "yaw_rate": round(float((yaw[-1] - yaw[0]) / tr[-1, 0]), 3), "drift_m": round(float(np.hypot(tr[-1, 1] - tr[0, 1], tr[-1, 2] - tr[0, 2])), 3)}


def turn(match=None, jobs=10, trials=False, out=None):
    C = walk.cfg()["w2"]
    names = runs(match, trials)
    for f in sorted({spec_of(x)["foot"] for x in names}):
        judge_xml(f)
    tasks = [(n, float(w), float(C["turn_seconds"])) for n in names for w in C["turn_wz"]]
    with mp.get_context("spawn").Pool(jobs) as pool:
        rows = pool.map(turn_job, tasks, chunksize=1)
    out = Path(out) if out else REP / "walk_w2_turn.json"
    out.write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[w2] 방향 전환 {len(rows)}번 → {out}")
    return rows


# ---------------------------------------------------------------- 요철 바닥
def bumps_job(args) -> dict:
    """요철 바닥(±floor_mm, 학습 환경과 같은 꼴)에서 한 번 — 학습용 CPU 모델(공 발바닥: 높이장과 접촉이 정확하다). 넘어짐·속도·발 여유."""
    from sim.walk import rl_model
    from sim.walk.policy import Runner
    name, vx, seed, seconds = args
    sp = spec_of(name)
    r = Runner(RL / name, xml_path=rl_model.bumps_xml(sp["foot"], seed))

    def on_start(sim, _r):
        sim.d.qpos[2] += 0.004                               # 요철 위에서 놓는다(학습 환경처럼)
    ok, lg = r.run(vx, seconds=seconds, on_start=on_start)
    row = {"run": name, "group": group(name), "cond": sp["cond"], "foot": sp["foot"], "vx": vx, "seed": seed, "fell": not ok,
           "fell_at": None if ok else round(float(r.fell_at), 2)}
    row.update(measure(lg, r.trace) if ok else {"ok": False})
    return row


def bumps(match=None, jobs=10, trials=False, seeds=(1, 2, 3), out=None):
    from sim.walk import rl_model
    C = walk.cfg()["w2"]
    names = runs(match, trials)
    for f in sorted({spec_of(n)["foot"] for n in names}):
        for sd in seeds:
            rl_model.bumps_xml(f, sd)
    tasks = [(n, float(v), sd, float(C["sweep_seconds"])) for n in names for v in C["speeds"] for sd in seeds]
    with mp.get_context("spawn").Pool(jobs) as pool:
        rows = pool.map(bumps_job, tasks, chunksize=1)
    out = Path(out) if out else REP / "walk_w2_bumps.json"
    out.write_text(json.dumps({"rows": rows}, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[w2] 요철 바닥 {len(rows)}번 → {out}")
    return rows


# ---------------------------------------------------------------- 정리
SUM_KEYS = ("speed", "step_length_L", "step_time", "step_width", "double_support_ratio", "sway", "bob", "midstance_knee_deg", "swing_knee_peak_deg",
            "heel_strike_ratio", "toe_off_ratio", "clearance_pass", "fall_ratio", "capture_err_x", "capture_err_y", "placement_r2_x", "placement_r2_y",
            "push_ratio", "speed_margin", "cot", "cot_act", "face_w_rms_dps", "face_a_max", "trunk_roll_amp_deg", "trunk_pitch_mean_deg", "phone_n",
            "sat_ratio_max", "self_contact_ratio")


def _agg(rows, keys=SUM_KEYS) -> dict:
    """씨앗들의 평균·표준편차(넘어지지 않고 지표가 나온 것만), 넘어진 수."""
    ok = [r for r in rows if r.get("ok")]
    out = {"n": len(rows), "fell": sum(1 for r in rows if r.get("fell")), "n_ok": len(ok)}
    for k in keys:
        xs = [float(r[k]) for r in ok if isinstance(r.get(k), (int, float))]
        if xs:
            out[k] = [round(float(np.mean(xs)), 5), round(float(np.std(xs)), 5)]
    return out


def summary(tag: str = "", dst=None) -> dict:
    """평가 결과 파일들(out/reports/walk_w2_*{tag}.json)을 묶음 × 속도 표로 모아 docs/reports/walk_w2/summary.json에 쓴다.
    tag(시험용): 다른 이름으로 낸 결과(…_try14.json)를 모아 dst에 쓴다."""
    C = walk.cfg()
    out = {"walk_version": C.get("version"), "speeds": C["w2"]["speeds"], "groups": {}}
    load = lambda n: json.loads((REP / n).read_text(encoding="utf-8")) if (REP / n).exists() else None
    sw, rb, pu, tu = (load(f"walk_w2_{k}{tag}.json") for k in ("sweep", "robust", "push", "turn"))
    b0r = load("walk_w2_b0.json")
    bu = load(f"walk_w2_bumps{tag}.json")
    if bu:
        out["bumps"] = {}
        for g in sorted({r["group"] for r in bu["rows"]}):
            rr = [r for r in bu["rows"] if r["group"] == g]
            out["bumps"][g] = {f"{v:.2f}": _agg([r for r in rr if r["vx"] == v], keys=("speed", "clearance_pass", "step_length_L", "midstance_knee_deg"))
                               for v in sorted({r["vx"] for r in rr})}
    rows = (sw or {}).get("rows", []) + (b0r or {}).get("rows", [])
    for g in sorted({r["group"] for r in rows}):
        rr = [r for r in rows if r["group"] == g]
        e = {"cond": rr[0]["cond"], "foot": rr[0]["foot"], "runs": sorted({r["run"] for r in rr}), "by_speed": {}}
        for v in sorted({r["vx"] for r in rr}):
            e["by_speed"][f"{v:.2f}"] = _agg([r for r in rr if r["vx"] == v])
        # 가장 빠른 걸음: 모든 씨앗이 넘어지지 않고 속도가 명령의 90% 넘는 가장 큰 명령
        good = [float(v) for v, a in e["by_speed"].items() if a["fell"] == 0 and a["n_ok"] == a["n"] and a.get("speed") and a["speed"][0] >= 0.9 * float(v)]
        e["top_speed"] = max(good) if good else None
        st = {}
        for r in rr:
            for k, x in (r.get("stops") or {}).items():
                st[k] = max(st.get(k, 0.0), x["nm"])
        e["stops_nm_max"] = st
        out["groups"][g] = e
    if rb:
        out["robust"] = robust_table(rb["rows"])
    bp = load("walk_w2_b0_push.json")
    if pu and bp:
        pu = {**pu, **bp}
    for key, data in (("push", pu), ("stand", load(f"walk_w2_stand{tag}.json"))):
        if not data:
            continue
        by = {}
        for name, r in data.items():
            by.setdefault(r["group"], []).append(r)
        out[key] = {g: {d: [round(float(np.mean([r[d]["min"] for r in rs])), 3), round(float(np.mean([r[d]["median"] for r in rs])), 3)]
                        for d in ("front", "back", "left", "right") if all(d in r for r in rs)} | {"vx": rs[0]["vx"], "n": len(rs)} for g, rs in sorted(by.items())}
    if tu:
        by = {}
        for r in tu:
            by.setdefault((r["group"], r["wz"]), []).append(r)
        out["turn"] = {f"{g}@{w}": {"fell": sum(1 for r in rs if r["fell"]), "n": len(rs),
                                    "t_180": round(float(np.mean([r["t_180"] for r in rs if r["t_180"] is not None])), 2) if any(r["t_180"] is not None for r in rs) else None,
                                    "yaw_rate": round(float(np.mean([abs(r["yaw_rate"]) for r in rs])), 3)} for (g, w), rs in sorted(by.items())}
    dst = Path(dst) if dst else ROOT / "docs" / "reports" / "walk_w2" / "summary.json"
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[w2] 정리 → {dst} (묶음 {len(out['groups'])})")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("models", "sweep", "robust", "push", "turn", "table", "b0", "b0push", "bumps", "summary"))
    ap.add_argument("--match", default=None)
    ap.add_argument("--trials", action="store_true")
    ap.add_argument("--model", default="judge", choices=("judge", "train", "real"))
    ap.add_argument("--jobs", type=int, default=10)
    ap.add_argument("--n", type=int, default=1000)
    ap.add_argument("--out", default=None)
    ap.add_argument("--tag", default="")
    ap.add_argument("--vx", type=float, default=None)
    a = ap.parse_args()
    if a.cmd == "models":
        from sim.walk import rl_model
        for f in rl_model.VARIANTS:
            print(judge_xml(f, rebuild=rl_model.split_variant(f)[0] == "flat"))
    elif a.cmd == "sweep":
        print(sweep_table(sweep(a.match, a.model, a.jobs, a.trials, out=a.out)))
    elif a.cmd == "robust":
        t = robust_table(robust(a.n, a.match, a.jobs, a.trials, out=a.out))
        print(json.dumps({g: {k: v for k, v in e.items() if k in ("n", "fell", "fell_ratio", "fell_by_push_ns", "phone_n_max")} for g, e in t.items()}, ensure_ascii=False, indent=1))
    elif a.cmd == "push":                                    # --vx 0이면 서 있을 때의 밀림 회복(→ walk_w2_stand.json)
        push(a.match, a.jobs, a.trials, vx=a.vx, out=a.out)
    elif a.cmd == "turn":
        for r in turn(a.match, a.jobs, a.trials, out=a.out):
            print(r)
    elif a.cmd == "bumps":
        print(sweep_table(bumps(a.match, a.jobs, a.trials, out=a.out), keys=("speed", "step_length_L", "clearance_pass", "midstance_knee_deg")))
    elif a.cmd == "summary":
        summary(a.tag, a.out)
    elif a.cmd == "b0push":
        b0_push(a.jobs, out=a.out)
    elif a.cmd == "b0":
        print(sweep_table(b0(a.jobs, out=a.out)))
    elif a.cmd == "table":
        p = Path(a.out) if a.out else REP / "walk_w2_sweep.json"
        print(sweep_table(json.loads(p.read_text(encoding="utf-8"))["rows"]))


if __name__ == "__main__":
    main()
