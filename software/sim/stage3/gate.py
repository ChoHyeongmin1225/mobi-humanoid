"""단계 3 토크 게이트(SPEC 10장) — 고관절 롤·무릎 4개가 XL430 / XM430 / XC430인 세 경우.

    python -m sim.stage3.gate            # out/reports/stage3.json, out/reports/stage3_traces.npz (그림은 sim.stage3.figures)
    python -m sim.stage3.gate --quick    # 무작위화 없이
    python -m sim.stage3.gate --gait-poses   # sim/collision/gait_poses.npz(감시 모델의 꼭 써야 하는 보행) — 그다음 sim.collision.build

관절마다 순간 최대 < 스톨의 80%, 10초 창 RMS ≤ 스톨의 20%(서보 종류별 스톨, params stage3.gate는 XL430 기준 값).
넘어진 시나리오는 '넘어짐'으로 적고 그 토크는 판정에 쓰지 않는다.
보행류는 쓰인 고관절 롤 최대각(목표·실제), 손–다리 최소 거리(실제 형상, mj_geomDistance), 자기 충돌 감시
(sim/collision/obb.yaml)가 막는 목표 수, 계획의 관절 최대 속도 ÷ 무부하 속도도 낸다.
"""
from __future__ import annotations

import argparse
import json
import math
import time
from concurrent.futures import ProcessPoolExecutor

import mujoco
import numpy as np

from cad import ROOT
from cad.params import load
from sim.stage3 import scenarios as sc
from sim.stage3.servo import gate_stats

OUT = ROOT / "out" / "reports" / "stage3.json"
TRACES = ROOT / "out" / "reports" / "stage3_traces.npz"
GAIT_POSES = ROOT / "software" / "sim" / "collision" / "gait_poses.npz"    # 감시 모델의 '꼭 써야 하는 동작'(sim.collision.build가 읽음)
VARIANTS = ("xl", "xm", "xc")
STATICS = ("stand", "single_r", "single_l", "squat", "wave", "point", "hug")
RANDOM_SCENARIOS = ("fwd_10", "fwd_15", "side_50", "turn_12", "single_r")   # 무작위화(SPEC 10장)를 돌리는 시나리오
GAIT_KEYS = ("step_height", "double_ratio")


class _Override:
    """params는 읽기 전용이라 보행 설정 몇 개를 잠시 바꿔 쓴다(시나리오마다 다른 값)."""

    def __init__(self, node, values):
        self.node, self.values, self.old = node, values, {}

    def __enter__(self):
        for k, v in self.values.items():
            self.old[k] = self.node[k]
            dict.__setitem__(self.node, k, v)

    def __exit__(self, *a):
        for k, v in self.old.items():
            dict.__setitem__(self.node, k, v)


def walk_cfg(P, name):
    g, w = P.stage3.gait, P.stage3.walks[name]
    cfg = {"vx": 0.0, "vy": 0.0, "wz": 0.0, "step_s": g.step_s, "knee": g.knee, "step_height": g.step_height,
           "double_ratio": g.double_ratio}
    cfg.update(dict(w))
    return cfg


class Probe:
    """명령마다: 고관절 롤 최대각(목표), 자기 충돌 감시가 막는 목표 수. every 명령마다: 손–다리 최소 거리(실제 형상)."""

    LEG_BODIES = ("hip_roll_link", "thigh", "shin")

    def __init__(self, sim, monitor_every=1, dist_every=5, record=False):
        from sim.collision.monitor import Monitor
        m = sim.m
        self.sim, self.k = sim, 0
        self.monitor_every, self.dist_every = monitor_every, dist_every
        self.pairs = []
        for s in ("l", "r"):
            hand = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name == f"{s}_forearm"
                    and not m.geom(g).name.endswith("fasteners")]
            leg = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name in {f"{s}_{b}" for b in self.LEG_BODIES}
                   and not m.geom(g).name.endswith("fasteners")]
            self.pairs += [(a, b) for a in hand for b in leg]
        self.mon = Monitor()
        self.min_d, self.min_d_t, self.min_d_qpos = math.inf, None, None
        self.blocked, self.checked, self.blocked_pairs, self.clamped = 0, 0, {}, 0
        self.roll_out = self.roll_in = 0.0           # 목표 고관절 롤(바깥 +, 안 +)
        self.act_out = self.act_in = 0.0             # 실제
        self.ft = np.zeros(6)
        self.cmds = [] if record else None

    def __call__(self, tg):
        self.k += 1
        sim = self.sim
        if self.cmds is not None:
            rg = self.mon.ranges
            self.cmds.append({j: min(max(v, rg[j][0]), rg[j][1]) if j in rg else v for j, v in tg.items()})
        for s, sg in (("l", 1), ("r", -1)):
            v = sg * tg[f"{s}_hip_roll"]
            self.roll_out, self.roll_in = max(self.roll_out, v), max(self.roll_in, -v)
            a = sg * math.degrees(sim.d.qpos[sim.qadr[sim.joints.index(f"{s}_hip_roll")]])
            self.act_out, self.act_in = max(self.act_out, a), max(self.act_in, -a)
        if self.monitor_every and self.k % self.monitor_every == 0:
            # 펌웨어 순서: 범위로 자른 뒤(관절 범위 고정) 감시. 자른 횟수는 따로 센다
            rg = self.mon.ranges
            cl = {j: min(max(v, rg[j][0]), rg[j][1]) if j in rg else v for j, v in tg.items()}
            self.clamped += any(abs(cl[j] - tg[j]) > 1e-9 for j in tg)
            self.checked += 1
            hit = self.mon.check(cl)
            if hit:
                self.blocked += 1
                for i in hit:
                    a, b, _ = self.mon.pairs[i]
                    key = f"{self.mon.boxes[a]['link']}–{self.mon.boxes[b]['link']}"
                    self.blocked_pairs[key] = self.blocked_pairs.get(key, 0) + 1
        if self.k % self.dist_every == 0:
            m, d = sim.m, sim.d
            dm = min(mujoco.mj_geomDistance(m, d, a, b, 0.2, self.ft) for a, b in self.pairs) * 1000
            if dm < self.min_d:
                self.min_d, self.min_d_t, self.min_d_qpos = dm, float(d.time), d.qpos.copy()

    def summary(self):
        return {"max_hip_roll_out_cmd": round(self.roll_out, 1), "max_hip_roll_in_cmd": round(self.roll_in, 1),
                "max_hip_roll_out_act": round(self.act_out, 1), "max_hip_roll_in_act": round(self.act_in, 1),
                "min_hand_leg_mm": round(self.min_d, 1), "min_hand_leg_t": self.min_d_t,
                "min_hand_leg_qpos": None if self.min_d_qpos is None else [round(float(x), 6) for x in self.min_d_qpos],
                "monitor_blocked": self.blocked, "monitor_checked": self.checked, "monitor_pairs": self.blocked_pairs,
                "range_clamped": self.clamped}


def run_walk(P, variant, name, rand=None, arm_fn=None, monitor_every=1, seconds=10.0, record=False):
    """시나리오 하나 걷기. 반환: sim, walker, ok, probe, tr, cfg."""
    cfg = walk_cfg(P, name)
    with _Override(P.stage3.gait, {k: cfg[k] for k in GAIT_KEYS}):
        sim = sc.Sim(variant, P, rand)
        w = sc.Walker(sim, P, knee=cfg["knee"])
        sc.settle(sim, P, knee=w.knee)
        probe = Probe(sim, monitor_every=monitor_every, record=record)
        orig = sim.command

        def command(tg):
            probe(tg)
            orig(tg)
        sim.command = command
        T = cfg["step_s"]
        steps = sc.gait.plan(P, int(round(seconds / T)), vx=cfg["vx"], vy=cfg["vy"], wz_deg=cfg["wz"], step_s=T)
        tr = sc.gait.trajectory(P, steps, 1.0 / P.stage3.policy_hz, zc=w.zc, step_s=T)
        ok = w.run_traj(tr, arm_fn=arm_fn)
    return sim, w, ok, probe, tr, cfg


def judge(P, sim):
    """관절별 순간 최대·10초 RMS와 한도(서보 종류별 스톨의 80%·20%)."""
    t, tau, q = sim.torques()
    st = gate_stats(t, tau, P.stage3.gate.rms_window_s, sim.joints, sim.sp)
    for v in st.values():                     # 한도: 순간 = 그 전압 스톨 × 0.8, RMS = 기준 전압 스톨 × 0.2(N·m 고정)
        v["pass"] = bool(v["peak"] < v["peak_lim"] and v["rms"] <= v["rms_lim"])
        v["peak"], v["rms"] = round(v["peak"], 3), round(v["rms"], 3)
        v["peak_lim"], v["rms_lim"] = round(v["peak_lim"], 3), round(v["rms_lim"], 3)
    for i, j in enumerate(sim.joints):
        st[j]["stop_ms"] = round(float(sim.stop_steps[i] * sim.dt * 1000), 1)    # 기구 정지턱(범위 + 5°)에 얹힌 시간
        st[j]["clip_ms"] = round(float(sim.clip_steps[i] * sim.dt * 1000), 1)    # 토크가 한계에 잘린 시간
        st[j]["vsat_ms"] = round(float(sim.vsat_steps[i] * sim.dt * 1000), 1)    # 그중 속도 때문(쓸 수 있는 토크 < 스톨 절반)
    return st, (t, tau, q)


POSE_T = {"single_r": 6.5, "single_l": 6.5, "squat": 5.5, "fwd_15": None}   # 그림용 자세 시각(s): 버티기 가운데


def _pose_at(sim, t):
    if t is None or not sim.log_pose:
        return None
    k = min(range(len(sim.log_pose)), key=lambda i: abs(sim.log_pose[i][0] - t))
    return [round(float(x), 6) for x in sim.log_pose[k][1]]


def _swing_mid(sim, tr):
    """흔드는 다리가 가장 높이 든 순간(한 발 지지 가운데, 6~7 s 사이)."""
    ph = tr["phase"]
    ks = [k for k in range(1, len(ph) - 1) if ph[k].startswith("ss_") and 6.0 <= tr["t"][k] + sim.log_pose[0][0] <= 7.5]
    if not ks:
        return None
    # 한 발 지지 구간의 가운데 표본
    runs, cur = [], [ks[0]]
    for a, b in zip(ks, ks[1:]):
        if b == a + 1:
            cur.append(b)
        else:
            runs.append(cur)
            cur = [b]
    runs.append(cur)
    k = runs[0][len(runs[0]) // 2]
    return [round(float(x), 6) for x in sim.log_pose[min(k, len(sim.log_pose) - 1)][1]]


def _plan_speed(sim, w, dt):
    """계획(역운동학 각)의 관절 최대 속도 ÷ 그 서보 무부하 속도."""
    qd = np.abs(np.gradient(np.radians(w.plan_Q), dt, axis=0))
    out = {}
    for i, j in enumerate(sim.joints):
        if any(x in j for x in ("hip", "knee", "ankle")):
            out[j] = round(float(qd[:, i].max() / sim.w0[i]), 2)
    return out


def _clean(o):
    if isinstance(o, dict):
        return {str(k): _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    if isinstance(o, np.floating):
        return float(o)
    if isinstance(o, np.integer):
        return int(o)
    if isinstance(o, np.bool_):
        return bool(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, float) and not math.isfinite(o):
        return None
    return o


def one_static(args):
    variant, name = args
    P = load()
    fn = {"stand": lambda: sc.stand(P, variant), "single_r": lambda: sc.single_leg(P, variant, "r"),
          "single_l": lambda: sc.single_leg(P, variant, "l"), "squat": lambda: sc.squat(P, variant),
          "wave": lambda: sc.arms(P, variant, "wave"), "point": lambda: sc.arms(P, variant, "point"),
          "hug": lambda: sc.arms(P, variant, "hug")}[name]
    out = fn()
    sim, ok = out[0], out[1]
    st, tr = judge(P, sim)
    res = {"ok": bool(ok), "fell_at": None if ok else round(sim.d.time, 2), "joints": st, "duration_s": round(float(tr[0][-1]), 2)}
    if len(out) > 2:
        res["lean_deg"] = round(float(out[2]), 2)
    res["pose_qpos"] = _pose_at(sim, POSE_T.get(name))
    return variant, name, res, tr


def one_walk(args):
    variant, name = args
    P = load()
    sim, w, ok, probe, tr, cfg = run_walk(P, variant, name)
    st, trace = judge(P, sim)
    plan_d = float(np.linalg.norm(tr["com"][-1] - tr["com"][0]))
    moved = sim.d.qpos[:2] - w.origin
    yaw = math.degrees(2 * math.atan2(sim.d.qpos[6], sim.d.qpos[3]))
    res = {"ok": bool(ok), "fell_at": None if ok else round(sim.d.time, 2), "cfg": cfg, "joints": st,
           "duration_s": round(float(trace[0][-1]), 2),
           "moved_mm": [round(float(x) * 1000, 1) for x in moved], "plan_mm": round(plan_d * 1000, 1),
           "yaw_deg": round(yaw, 1), "plan_yaw_deg": round(math.degrees(tr["foot"]["l"][-1][3]), 1),
           "plan_speed_ratio": _plan_speed(sim, w, float(tr["t"][1] - tr["t"][0])), "ik_miss": w.ik_miss,
           "swing_qpos": _swing_mid(sim, tr) if ok else None, **probe.summary()}
    return variant, name, res, trace


def random_cases(P, n, seed):
    """SPEC 10장 무작위화 n벌(같은 씨앗이면 같은 값). 걷는 중 팔 동작은 어깨 피치 흔들기(크기·위상 무작위)."""
    rr = P.stage3.random
    rng = np.random.default_rng(seed)
    joints = [f"{s}_{j}" for s in ("l", "r") for j in sc.LEG] + \
             [f"{s}_{j}" for s in ("l", "r") for j in ("shoulder_pitch", "shoulder_roll", "elbow")] + ["neck_pan", "neck_tilt"]
    out = []
    for i in range(n):
        out.append({"head_mass": float(rng.uniform(-rr.head_mass, rr.head_mass)),
                    "com_mm": [float(x) for x in rng.uniform(-rr.com_mm, rr.com_mm, 2)] + [0.0],
                    "friction": float(rng.uniform(*rr.friction)),
                    "strength": {j: float(1 + rng.uniform(-rr.strength, rr.strength)) for j in joints},
                    "kp": {j: float(1 + rng.uniform(-rr.kp, rr.kp)) for j in joints},
                    "latency_s": float(rng.uniform(*rr.latency_ms) / 1000), "imu_noise_deg": float(rr.imu_noise_deg),
                    "seed": int(rng.integers(1_000_000_000)),
                    "arm_amp_deg": float(rng.uniform(5, 20)), "arm_phase": float(rng.uniform(0, 2 * math.pi))})
    return out


def one_random(args):
    variant, name, i, r = args
    P = load()
    out_roll = P.arm.walk_shoulder_roll_out
    T = walk_cfg(P, name)["step_s"] if name in P.stage3.walks else P.stage3.gait.step_s

    def arm_fn(t):
        a = r["arm_amp_deg"] * math.sin(math.pi / T * t + r["arm_phase"])        # 걸음 두 번에 한 번 흔들기
        return {"l_shoulder_pitch": a, "r_shoulder_pitch": -a, "l_shoulder_roll": out_roll, "r_shoulder_roll": -out_roll}
    rand = dict(r)
    rand["com_mm"] = np.array(r["com_mm"])
    if name.startswith("single"):                     # 한 발 서기(팔 동작 없이)
        sim, ok, _ = sc.single_leg(P, variant, name[-1], rand=rand)
        st, _ = judge(P, sim)
        return variant, name, i, {"ok": bool(ok), "fell_at": None if ok else round(sim.d.time, 2), "joints": st,
                                  "rand": _rand_summary(r), "min_hand_leg_mm": None, "monitor_blocked": 0,
                                  "monitor_checked": 0}
    sim, w, ok, probe, tr, cfg = run_walk(P, variant, name, rand=rand, arm_fn=arm_fn, monitor_every=5)
    st, _ = judge(P, sim)
    return variant, name, i, {"ok": bool(ok), "fell_at": None if ok else round(sim.d.time, 2), "joints": st,
                              "rand": _rand_summary(r), **probe.summary()}


def _rand_summary(r):
    return {"head_mass": round(r["head_mass"], 3), "com_mm": [round(x, 1) for x in r["com_mm"][:2]],
            "friction": round(r["friction"], 2), "latency_ms": round(r["latency_s"] * 1000, 1),
            "arm_amp_deg": round(r["arm_amp_deg"], 1),
            "strength_min": round(min(r["strength"].values()), 3), "kp_min": round(min(r["kp"].values()), 3)}


def one_gait_poses(args):
    variant, name = args
    P = load()
    sim, w, ok, probe, tr, cfg = run_walk(P, variant, name, monitor_every=0, record=True)
    return variant, name, bool(ok), probe.cmds


def write_gait_poses(jobs=8, log=print):
    """이름값 보행(세 서보 경우, 넘어지지 않은 시나리오)의 명령 목표를 정책 주기마다 모아 sim/collision/gait_poses.npz로.
    펌웨어처럼 범위로 자른 값이다. 감시 모델(sim.collision.build)이 5 mm 기본 여유로 막는 것을 '꼭 써야 하는 자세'에 넣는다."""
    P = load()
    J = list(sc.Sim("xl", P).joints)
    rows, labels = [], []
    with ProcessPoolExecutor(jobs) as ex:
        for v, n, ok, cmds in ex.map(one_gait_poses, [(v, n) for v in VARIANTS for n in P.stage3.walks]):
            log(f"{v} {n}: ok {ok}, 명령 {len(cmds)}개" + ("" if ok else " — 넘어져서 넣지 않음"))
            if not ok:
                continue
            for i, c in enumerate(cmds):
                rows.append([int(round(c.get(j, 0.0) * 100)) for j in J])
                labels.append(f"{v}_{n}_{i:04d}")
    GAIT_POSES.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(GAIT_POSES, joints=np.array(J), poses=np.array(rows, dtype=np.int16), labels=np.array(labels))
    log(f"{GAIT_POSES.relative_to(ROOT)}: {len(rows)}자세(0.01° 정수)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true", help="무작위화 없이")
    ap.add_argument("--gait-poses", action="store_true", help="감시 모델용 보행 명령만 써서 끝낸다")
    ap.add_argument("--jobs", type=int, default=8)
    a = ap.parse_args()
    t0 = time.time()
    log = lambda s: print(f"[{time.time() - t0:7.1f}s] {s}", flush=True)
    if a.gait_poses:
        write_gait_poses(a.jobs, log)
        return
    P = load()
    res = {v: {} for v in VARIANTS}
    traces = {}
    jobs = [(v, n) for v in VARIANTS for n in STATICS]
    wjobs = [(v, n) for v in VARIANTS for n in P.stage3.walks]
    with ProcessPoolExecutor(a.jobs) as ex:
        for v, n, r, tr in ex.map(one_walk, wjobs):
            res[v][n] = r
            traces[f"{v}__{n}"] = tr
            log(f"{v} {n}: ok {r['ok']} 이동 {r['moved_mm']} / 계획 {r['plan_mm']} mm, 요 {r['yaw_deg']}°, "
                f"손–다리 {r['min_hand_leg_mm']} mm, 감시 막음 {r['monitor_blocked']}/{r['monitor_checked']}")
        for v, n, r, tr in ex.map(one_static, jobs):
            res[v][n] = r
            traces[f"{v}__{n}"] = tr
            log(f"{v} {n}: ok {r['ok']}")
        rnd = {}
        if not a.quick:
            cases = random_cases(P, P.stage3.random.n, P.stage3.random.seed)
            rjobs = [(v, n, i, c) for v in VARIANTS for n in RANDOM_SCENARIOS for i, c in enumerate(cases)]
            for v, n, i, r in ex.map(one_random, rjobs):
                rnd.setdefault(v, {}).setdefault(n, []).append(r)
                log(f"무작위 {v} {n} {i}: ok {r['ok']}")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(_clean({"gate": res, "random": rnd, "params": {"gait": dict(P.stage3.gait),
                                                                             "walks": {k: dict(v) for k, v in P.stage3.walks.items()},
                                                                             "p_gain": P.actuators.p_gain}}),
                              ensure_ascii=False, indent=1), encoding="utf-8")
    flat = {}
    for k, (t, tau, q) in traces.items():
        flat[k + "__t"], flat[k + "__tau"], flat[k + "__q"] = t.astype(np.float32), tau.astype(np.float32), q.astype(np.float32)
    np.savez_compressed(TRACES, joints=np.array(sc.Sim("xl", P).joints), **flat)
    log(f"끝: {OUT.relative_to(ROOT)}, {TRACES.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
