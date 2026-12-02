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

import collections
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
def base_name(spacing: float | None = None) -> str:
    """설계 그대로의 판정 모델을 가리키는 발 이름: 평발 설계면 'flat', 굴림 발판 설계(params foot_parts.rocker)면 'plate'. 발판을 옮긴 판은 뒤에 간격(예: 'flat66')."""
    from sim.walk import rl_model
    return rl_model.own_kind() + (f"{spacing:.0f}" if spacing else "")


def judge_xml(foot: str = "flat", rebuild: bool = False) -> str:
    """판정 모델 경로(out/sim). foot = 발 종류(flat·rocker·toe·rl.soles의 후보·plate) + 발 간격('66'이면 발판을 옮긴 판) — sim/walk/rl_model.py와 같은 이름.
    설계 그대로의 발(평발 설계면 flat, 굴림 발판 설계면 plate) = 5-1 판정 모델 그대로. 그 밖 = 그 모델에서 발바닥 접촉 상자만 그 종류의 조각(상자)으로
    바꾼 것 — 발판 출력물은 바닥과 닿지 않게 한다(후보의 접촉면이 지금 발판 모양과 달라, 발판 상자가 그 아래로 나오기도 한다)."""
    from sim.walk import rl_model
    P = walk.robot_params()
    kind, spacing = rl_model.split_variant(foot)
    src = rl_model.design_xml(spacing)
    own = rl_model.own_kind()
    flat = ROOT / "out" / "sim" / f"walk_judge_{base_name(spacing)}.xml"       # 설계 그대로
    if rebuild or not flat.exists() or flat.stat().st_mtime < max(src.stat().st_mtime, (ROOT / "params" / "robot.yaml").stat().st_mtime):
        from sim.stage3 import judge
        txt = judge.build_xml(P, src)
        if spacing:                                          # 판정 모델이 params에서 더하는 발바닥 패드 형상도 같이 옮긴다
            txt = rl_model.shift_foot_y(txt, rl_model.foot_shift(spacing), pads_only=True)
        flat.parent.mkdir(parents=True, exist_ok=True)
        tmp = flat.with_suffix(f".{__import__('os').getpid()}.tmp")
        tmp.write_text(txt, encoding="utf-8")
        tmp.replace(flat)
    if kind == own:
        return str(flat)
    txt = flat.read_text(encoding="utf-8")
    m = mujoco.MjModel.from_xml_path(str(src))
    for s in SIDES:
        lines = []
        for name, gk, a in rl_model.foot_geoms(m, s, kind, shape="box"):
            attr = " ".join(f'{k}="{a[k]}"' for k in ("pos", "quat", "size") if k in a)
            lines.append(f'<geom name="{name}" type="{gk}" {attr} mass="0" contype="4" conaffinity="1" condim="4" friction="1 0.02 0.002" rgba="0.2 0.2 0.2 1"/>')
        txt, n = re.subn(rf'[ \t]*<geom name="{s}_foot__sole[a-z_]*" [^>]*?/>\n', "", txt)      # 설계의 발바닥 접촉 상자(평발: 앞 큰 판 + 바깥 띠, 굴림 발판: 조각들)
        assert n >= 1, f"{s}_foot__sole"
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
        self.imp, self.events, self._on = {}, {}, set()      # 충격량(N·m·s), 닿기 시작한 횟수, 지난 단계에 닿아 있던 정지턱
        self.dt = float(m.opt.timestep)
        # 10 ms 평균 최대: 사양서의 정지턱 설계 하중 잣대(safety.stop_load.metric = avg_10ms — 1 ms 꼭대기는 쓰지 않는다). 닿은 적 있는 정지턱만 창을 둔다
        self.n10 = max(1, int(round(0.010 / self.dt)))
        self.win, self.wsum, self.avg10 = {}, {}, {}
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
        now = {}
        for k, (qa, th, sg) in self.ang.items():
            ov = sg * (float(d.qpos[qa]) - th)
            if ov > 0.0 and k in self.kspr:
                now[k] = self.kspr[k] * ov
        if self.tlim and d.nefc:
            ty = d.efc_type[:d.nefc]
            for i in np.nonzero(ty == LIMIT_T)[0]:
                k = self.tlim.get(int(d.efc_id[i]))
                f = abs(float(d.efc_force[i]))
                if k is not None and f > 0.0:
                    now[k] = max(now.get(k, 0.0), f)
        for k, f in now.items():
            self.max[k] = max(self.max.get(k, 0.0), f)
            self.steps[k] = self.steps.get(k, 0) + 1
            self.imp[k] = self.imp.get(k, 0.0) + f * self.dt
            if k not in self._on:
                self.events[k] = self.events.get(k, 0) + 1
        self._on = set(now)
        for k in now:
            if k not in self.win:
                self.win[k], self.wsum[k] = collections.deque([0.0] * self.n10, maxlen=self.n10), 0.0
        for k, w in self.win.items():
            f = now.get(k, 0.0)
            self.wsum[k] += f - w[0]
            w.append(f)
            if self.wsum[k] / self.n10 > self.avg10.get(k, 0.0):
                self.avg10[k] = self.wsum[k] / self.n10
        if self.chain is not None:
            self.chain(sim)

    def summary(self) -> dict:
        # nm = 가장 큰 토크. 구속 정지턱(스프링이 아닌 것)은 부딪는 한 단계(1 ms)에 멈추므로 nm이 부딪는 속도에 비례해 크게 나온다 — 부딪는 세기는 충격량으로 본다
        return {f"{j}:{s}": {"nm": round(v, 4), "avg10_nm": round(self.avg10.get((j, s), 0.0), 4), "time_ratio": round(self.steps.get((j, s), 0) / max(self.n, 1), 4),
                             "events": self.events.get((j, s), 0), "impulse_nms": round(self.imp.get((j, s), 0.0), 5)} for (j, s), v in sorted(self.max.items())}

    @property
    def self_contact_ratio(self) -> float:
        return round(self.self_steps / max(self.n, 1), 4)


# ---------------------------------------------------------------- 정책 목록
def runs(match: str | None = None, trials: bool = False) -> list:
    """내보낸 정책이 있는 실행 폴더 이름. 시험 실행(try·smoke)은 trials=True일 때만."""
    out = []
    for p in sorted(RL.glob("*/policy.json")):
        n = p.parent.name
        if not trials and re.search(r"_(try\d*\w*|smoke|arm0|leg0|sym0)$", n):   # 옮겨 둔 묶음: arm0 = 팔 보상 전, leg0 = 다리끼리 닿는 형상을 고치기 전, sym0 = 좌우 대칭 학습 전
            continue
        if match and not (re.search(match[3:], n) if match.startswith("re:") else match in n):      # match = 들어 있는 글자, 또는 're:' + 정규식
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
    out.update(arm_swing(lg, steps))
    out.update(posture(lg, steps, trace))
    if trace is not None and len(trace) > 10 and steps:
        tr = np.asarray(trace)
        t0, t1 = lg.t[steps[0].k_ic] - lg.meta.get("t0", 0.0), lg.t[steps[-1].k_ic] - lg.meta.get("t0", 0.0)
        k = (tr[:, 0] >= t0) & (tr[:, 0] <= t1)
        if k.sum() > 5:
            roll, pitch = np.degrees(tr[k, 4]), np.degrees(tr[k, 5])
            out["trunk_roll_amp_deg"] = round(float(0.5 * (np.percentile(roll, 97.5) - np.percentile(roll, 2.5))), 3)   # 몸통 좌우 기울기 진폭(뒤뚱 — H5)
            out["trunk_pitch_mean_deg"] = round(float(pitch.mean()), 3)
    return out


def _lag_s(a, b, dt: float, max_s: float):
    """a가 b보다 늦은 시간(s, + = a가 늦다): 교차상관이 가장 큰 지연(±max_s 안). 어느 쪽이든 움직임이 없으면 None."""
    a, b = a - a.mean(), b - b.mean()
    if a.std() < 1e-3 or b.std() < 1e-3 or max_s <= 0:
        return None
    n = len(a)
    cc = np.correlate(a, b, mode="full")
    lags = np.arange(-n + 1, n) * dt
    m = np.abs(lags) <= max_s
    return float(lags[m][int(np.argmax(cc[m]))])


def arm_swing(lg, steps) -> dict:
    """팔 흔들기(어깨 피치): 좌우 진폭(°, 97.5 − 2.5 백분위의 절반)과 가운데 자리(°, 기본 자세 0 기준), 두 팔의 상관(사람 = −1 쪽),
    같은 쪽 다리(고관절 피치)와의 상관(사람은 반대로 흔든다 = −1 쪽), 팔이 같은 쪽 다리의 반대 움직임보다 늦는 정도(arm_lag_ratio —
    활보 시간에 대한 비, 0 = 정반대로 흔든다. 포획 구조 보상을 넣은 정책은 느린 걸음에서 팔이 활보의 15~27% 늦었다 — 101번). 첫 걸음과 끝 걸음 사이 구간."""
    J = list(lg.joints)
    need = ("l_shoulder_pitch", "r_shoulder_pitch", "l_hip_pitch", "r_hip_pitch")
    if len(steps) < 4 or any(j not in J for j in need):
        return {}
    k0, k1 = steps[0].k_ic, steps[-1].k_ic
    if k1 - k0 < 20:
        return {}
    ls, rs, lh, rh = (np.degrees(lg.q[k0:k1, J.index(j)]) for j in need)
    amp = lambda x: 0.5 * float(np.percentile(x, 97.5) - np.percentile(x, 2.5))
    cc = lambda a, b: float(np.corrcoef(a, b)[0, 1]) if a.std() > 1e-3 and b.std() > 1e-3 else None
    out = {"arm_amp_deg": round(0.5 * (amp(ls) + amp(rs)), 2), "arm_amp_diff_deg": round(abs(amp(ls) - amp(rs)), 2),
           "arm_offset_deg": round(max(abs(float(ls.mean())), abs(float(rs.mean()))), 2)}
    c1, c2, c3 = cc(ls, rs), cc(ls, lh), cc(rs, rh)
    if c1 is not None:
        out["arm_lr_corr"] = round(c1, 3)
    if c2 is not None and c3 is not None:
        out["arm_leg_corr"] = round(0.5 * (c2 + c3), 3)
    t = np.asarray(lg.t)
    T = 2.0 * float(t[k1] - t[k0]) / (len(steps) - 1)                         # 활보 시간 = 걸음 시간 × 2
    dt = float(np.median(np.diff(t[k0:k1])))
    lags = [_lag_s(a, -b, dt, 0.5 * T) for a, b in ((ls, lh), (rs, rh))]
    if T > 0 and all(x is not None for x in lags):
        out["arm_lag_ratio"] = round(0.5 * sum(lags) / T, 3)
    return out


def posture(lg, steps, trace=None) -> dict:
    """걸음 모양 점검(첫 걸음과 끝 걸음 사이): 좌우가 같은가, 발이 바닥에 평평한가, 몸통이 기울거나 뒤뚱거리는가, 얼굴 각속도는 어느 축인가.
    - toe_out_deg: 디딘 동안 발끝 방향(몸통이 보는 쪽 기준, 바깥이 +)의 좌우 평균, toe_out_diff_deg: 좌우 차
    - foot_tilt_deg: 디딘 동안 발의 옆 기울기 평균의 크기(좌우 가운데 큰 쪽) — 0이 아니면 발 모서리로 딛는다
    - step_len_asym: 왼 걸음과 오른 걸음 길이의 차 ÷ 평균
    - trunk_roll_mean_deg: 몸통 좌우 기울기의 평균(한쪽으로 기운 채 걷는가), 폭은 trunk_roll_amp_deg(measure)
    - face_w_roll_dps·pitch·yaw: 얼굴(폰) 각속도 RMS를 몸통이 보는 쪽 기준 축마다"""
    if len(steps) < 4:
        return {}
    k0, k1 = steps[0].k_ic, steps[-1].k_ic
    if k1 - k0 < 20:
        return {}
    out = {}
    t = lg.t - lg.meta.get("t0", lg.t[0])
    mg = lg.mass * 9.81
    if trace is not None and len(trace) > 10:
        tr = np.asarray(trace)
        byaw = np.interp(t, tr[:, 0], np.unwrap(tr[:, 3]))
        out["trunk_roll_mean_deg"] = round(float(np.degrees(np.interp(t[k0:k1], tr[:, 0], tr[:, 4]).mean())), 3)
    else:
        byaw = np.unwrap(np.arctan2(np.gradient(lg.com[:, 1]), np.gradient(lg.com[:, 0]) + 1e-9))
    toe, tilt = {}, {}
    for sd, sg in (("l", 1.0), ("r", -1.0)):
        R = lg.foot_R[sd][k0:k1]
        st = lg.grf[sd][k0:k1, 2] > 0.5 * mg
        if st.sum() < 5:
            return out
        yaw = np.arctan2(R[:, 1, 0], R[:, 0, 0]) - byaw[k0:k1]
        yaw = (yaw + np.pi) % (2 * np.pi) - np.pi
        toe[sd] = sg * float(np.degrees(yaw[st].mean()))
        tilt[sd] = float(np.degrees(np.arcsin(np.clip(R[st, 2, 1], -1, 1)).mean()))
    out["toe_out_deg"] = round(0.5 * (toe["l"] + toe["r"]), 2)
    out["toe_out_diff_deg"] = round(abs(toe["l"] - toe["r"]), 2)
    out["foot_tilt_deg"] = round(max(abs(tilt["l"]), abs(tilt["r"])), 2)
    # 디딘 동안 발바닥의 앞뒤 기울기(+ = 발끝이 들림): 평평한(w2.foot_flat_deg 안) 시간의 비율, 닿는 순간·떠나는 순간의 각.
    # 평발에서 낙하 모양 보상(뒤꿈치 먼저)이 '뒤꿈치 모서리로 딛고 서 있는 걸음'을 만드는지 본다 — 평발 B4·B5는 디딘 시간의 27~55%만 평평했다(B2·B3는 69~77%)
    flat_deg = float(walk.cfg()["w2"]["foot_flat_deg"])
    fl, p_ic, p_to = [], [], []
    for st_ in steps:
        ka, kb = st_.k_ic, min(st_.k_to, len(lg.t) - 1)
        if kb - ka < 5:
            continue
        pit = np.degrees(np.arcsin(np.clip(lg.foot_R[st_.side][ka:kb, 2, 0], -1.0, 1.0)))
        fl.append(float((np.abs(pit) < flat_deg).mean()))
        p_ic.append(float(pit[0]))
        p_to.append(float(pit[-1]))
    if fl:
        out["foot_flat_ratio"] = round(float(np.mean(fl)), 3)
        out["foot_pitch_ic_deg"] = round(float(np.median(p_ic)), 2)
        out["foot_pitch_to_deg"] = round(float(np.median(p_to)), 2)
    ln = {"l": [], "r": []}
    for a_, b_ in zip(steps[:-1], steps[1:]):                 # 걸음 길이: 새로 닿은 발 − 그때 디디고 있던 발(걷는 방향)
        d = lg.foot_pos[b_.side][b_.k_ic, :2] - lg.foot_pos[b_.other][b_.k_ic, :2]
        h = byaw[b_.k_ic]
        ln[b_.side].append(float(np.cos(h) * d[0] + np.sin(h) * d[1]))
    if ln["l"] and ln["r"]:
        ml, mr = float(np.mean(ln["l"])), float(np.mean(ln["r"]))
        out["step_len_asym"] = round(abs(ml - mr) / max(0.5 * abs(ml + mr), 1e-6), 3)
    if lg.head_w is not None and len(lg.head_w) == len(lg.t):
        w = lg.head_w[k0:k1]
        c, s_ = np.cos(byaw[k0:k1]), np.sin(byaw[k0:k1])
        rms = lambda x: round(float(np.degrees(np.sqrt(np.mean((x - x.mean()) ** 2)))), 2)
        out["face_w_roll_dps"], out["face_w_pitch_dps"], out["face_w_yaw_dps"] = rms(c * w[:, 0] + s_ * w[:, 1]), rms(-s_ * w[:, 0] + c * w[:, 1]), rms(w[:, 2])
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
    row.update(_phone(lg))
    row.update(r.monitor_row())
    if "stop" in probe:
        row["stops"] = probe["stop"].summary()
        row["self_contact_ratio"] = probe["stop"].self_contact_ratio
    if model == "judge":                                     # 같은 걸음을 서보 기어 백래시(이름값 0.25°)를 넣은 판정 모델에서 한 번 더 — 넘어지는지, 속도, 폰 하중
        bl = float(walk.cfg()["servo_model"]["backlash"]["deg"])
        r2 = Runner(RL / name, xml_path=xml, backlash_deg=bl)
        ok2, lg2 = r2.run(vx, seconds=seconds, phone=True)
        row["bl_fell"] = not ok2
        if ok2:
            m2 = measure(lg2, r2.trace)
            if m2.get("ok"):
                row.update({f"bl_{k}": m2[k] for k in ("speed", "midstance_knee_deg", "face_w_rms_dps", "cot") if m2.get(k) is not None})
            row.update({f"bl_{k}": v for k, v in _phone(lg2).items()})
    return row


def _phone(lg) -> dict:
    """폰 하중: 순간 최대(SPEC 3배 규칙이 보는 값)와 5 ms 평균의 최대."""
    ph = (lg.meta.get("phone") or {}) if lg is not None else {}
    return {"phone_n": ph.get("worst_n"), "phone_avg_n": ph.get("avg_n")}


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
    row.update(_phone(lg))
    bl = float(walk.cfg()["servo_model"]["backlash"]["deg"])  # 백래시를 넣어 한 번 더(RL 걸음과 같은 조건으로 견주기)
    info2, lg2 = zmp.run(P, vx, gp, seconds=seconds, phone=True, servo_set=servo_set, backlash_deg=bl)
    row["bl_fell"] = not info2.get("ok")
    if lg2 is not None and info2.get("ok"):
        m2 = measure(lg2)
        if m2.get("ok"):
            row.update({f"bl_{k}": m2[k] for k in ("speed", "midstance_knee_deg", "face_w_rms_dps", "cot") if m2.get(k) is not None})
        row.update({f"bl_{k}": v for k, v in _phone(lg2).items()})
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
    # 서보 기어 백래시: 절반은 없음(기어를 단단히 물린 것으로), 절반은 0~backlash_deg. 백래시를 넣는 기어 모형은 감쇠가 거의 없는 스프링이라
    # 25 Hz로 울려 폰 하중을 부풀린다 — 폰 하중은 백래시 없는 실행으로 따로 적고, 넘어짐은 둘 다로 센다(95번)
    bl = float(rng.uniform(0.0, R["backlash_deg"])) if rng.random() < R.get("backlash_prob", 1.0) else 0.0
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
           "rand": {"friction": round(rand["friction"], 2), "volts": round(volts, 2), "latency_ms": round(rand["latency_s"] * 1000, 1), "backlash_deg": round(bl, 4), "gear_model": bool(bl > 0.0),
                    "strength": round(rand["strength"][next(iter(rand["strength"]))], 3)},
           **_phone(lg), "stops": probe["stop"].summary(), "self_contact_ratio": probe["stop"].self_contact_ratio, **r.monitor_row()}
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
        if any("monitor_blocked_ratio" in r for r in rr):         # 자기 충돌 감시를 물린 평가: 버린 목표의 비율(평균·가장 큰 실행)
            mb = [r.get("monitor_blocked_ratio", 0.0) for r in rr]
            e["monitor_blocked_ratio"] = [round(float(np.mean(mb)), 5), round(float(np.max(mb)), 5)]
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
                s_ = stops.setdefault(k, {"nm_max": 0.0, "avg10_nm_max": 0.0, "runs": 0})
                s_["nm_max"] = max(s_["nm_max"], v["nm"])
                s_["avg10_nm_max"] = max(s_["avg10_nm_max"], v.get("avg10_nm", 0.0))
                s_["runs"] += 1
        e["stops"] = stops
        # 기어 모형(백래시)을 넣은 실행인가: 틈이 0.005°보다 작게 뽑힌 실행을 0.00으로 반올림해 '백래시 없음'으로 세던 것을 고침(1,000개 중 7개 — 그 실행이
        # 백래시 없는 쪽의 폰 하중 최대를 부풀렸다). 예전 결과 파일에는 gear_model이 없다 → 반올림된 값으로(틀릴 수 있다)
        nobl = lambda r: not r["rand"].get("gear_model", bool(r["rand"].get("backlash_deg")))
        e["n_backlash"] = sum(1 for r in rr if not nobl(r))
        e["fell_backlash"] = sum(1 for r in fell if not nobl(r))
        for key in ("phone_n", "phone_avg_n"):               # 넘어지지 않은 실행의 폰 하중(순간 최대, 5 ms 평균 최대) — 중앙·99%·최대. 백래시 없는 실행 / 있는 실행 따로
            for tag, pick in (("", nobl), ("bl_", lambda r: not nobl(r))):
                ph = [r[key] for r in rr if r.get(key) is not None and not r["fell"] and pick(r)]
                for name, f in (("p50", lambda x: float(np.percentile(x, 50))), ("p99", lambda x: float(np.percentile(x, 99))), ("max", max)):
                    e[f"{tag}{key}_{name}"] = round(f(ph), 3) if ph else None
        # 정지턱 하중은 넘어지지 않은 실행의 것만 따로(넘어지는 동안의 하중은 넘어짐 시험의 몫)
        walk_stops = {}
        for r in rr:
            if r["fell"]:
                continue
            for k, v in (r.get("stops") or {}).items():
                s_ = walk_stops.setdefault(k, {"nm_max": 0.0, "avg10_nm_max": 0.0, "runs": 0})
                s_["nm_max"] = max(s_["nm_max"], v["nm"])
                s_["avg10_nm_max"] = max(s_["avg10_nm_max"], v.get("avg10_nm", 0.0))
                s_["runs"] += 1
        e["stops_walking"] = walk_stops
        # 명령 속도마다: 그 구간에 들어간 수와 그 구간에서 넘어진 수(넘어짐이 못 내는 속도 탓인지 본다)
        seg_s = float(walk.cfg()["w2"]["robust"]["segment_s"])
        by = {}
        for r in rr:
            t_end = r["fell_at"] if r["fell"] else 1e9
            for i, v in enumerate(r["speeds"]):
                if i * seg_s < t_end:
                    c = by.setdefault(f"{v:.2f}", [0, 0])
                    c[1] += 1
                    if r["fell"] and t_end < (i + 1) * seg_s:
                        c[0] += 1
        e["fell_by_speed"] = dict(sorted(by.items()))
        dtp = [r["fell_at"] - r["push"]["t"] for r in fell]
        e["fell_within_2s_of_push"] = sum(1 for x in dtp if 0.0 <= x < 2.0)
        out[g] = e
    return out


# ---------------------------------------------------------------- 밀림 회복
def push_ref(args) -> float:
    """밀지 않고 같은 시간 걸었을 때 간 거리(m) — 밀림 시험의 '걷기를 이어 갔는가'를 재는 기준 거리. 넘어지면 0."""
    from sim.walk.policy import Runner
    name, vx, seconds = args
    r = Runner(RL / name, xml_path=judge_xml(spec_of(name)["foot"]))
    ok, _lg = r.run(vx, seconds=seconds, every=1000)
    return float(np.hypot(r.sim.d.qpos[0], r.sim.d.qpos[1])) if ok else 0.0


def kept_walking(moved_m: float, ref_m: float) -> bool:
    """민 뒤에도 걷기를 이어 갔는가: 그 정책이 밀리지 않고 간 거리(ref_m)의 push.moved_min 넘게 갔는가. ref_m = 0(서 있기)이면 따지지 않는다.
    기준을 명령 거리(속도 × 시간)로 두면 낮은 명령을 느리게 따르는 정책은 밀지 않아도 '못 버팀'이 된다(평발 B2 씨앗 3: 0.10 m/s 명령에 0.076 m/s — 102번)."""
    return bool(moved_m >= walk.cfg()["push"]["moved_min"] * ref_m)


def push_trial(args) -> bool:
    from sim.walk.policy import Runner
    from sim.walk.push import Pusher
    name, vx, seconds, ref_m, t_push, impulse, deg = args
    C = walk.cfg()
    sp = spec_of(name)
    r = Runner(RL / name, xml_path=judge_xml(sp["foot"]))

    def on_start(sim, _r):
        sim.on_step = Pusher(sim, sim.d.time + t_push, impulse, deg, C["push"]["push_s"], chain=sim.on_step)
    ok, _lg = r.run(vx, seconds=seconds, on_start=on_start, every=1000)
    moved = float(np.hypot(r.sim.d.qpos[0], r.sim.d.qpos[1]))
    return bool(ok and kept_walking(moved, ref_m))


def push(match=None, jobs=10, trials=False, vx=None, out=None):
    """정책마다 W0와 같은 방법(방향 4 × 걸음 위상 n, 이분법)으로 버티는 가장 큰 충격량."""
    from sim.walk import push as P0
    from sim.walk.policy import step_time
    C = walk.cfg()
    vx = float(C["w2"]["push_vx"] if vx is None else vx)
    names = runs(match, trials)
    for f in sorted({spec_of(x)["foot"] for x in names}):
        judge_xml(f)
    sec = float(C["push"]["seconds"])
    if vx > 0:                                               # 기준 거리: 정책마다 밀지 않고 같은 시간 걸은 거리
        with mp.get_context("spawn").Pool(jobs) as pool:
            refs = dict(zip(names, pool.map(push_ref, [(x, vx, sec) for x in names])))
    else:
        refs = {x: 0.0 for x in names}                       # 서 있을 때는 거리를 따지지 않는다
    res = {}
    for nme in names:
        sp = spec_of(nme)
        T = step_time(vx, sp["leg_m"], sp["human"])
        nph = C["push"]["phases"] if vx > 0 else 2           # 서 있을 때는 걸음 위상이 없다 — 두 때만
        tp = [C["push"]["after_s"] + 2 * T * i / nph for i in range(nph)]
        res[nme] = {"group": group(nme), "vx": vx, "ref_m": round(refs[nme], 3), **P0.search(push_trial, (nme, vx, sec, refs[nme]), tp, jobs=jobs)}
        print(f"[w2] 밀림 {nme}: 기준 거리 {refs[nme]:.2f} m, " + ", ".join(f"{d} {res[nme][d]['min']:.2f}" for d in P0.DIRS if d in res[nme]), flush=True)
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
    best = yaml.safe_load((ROOT / "software" / "sim" / "stage3" / "best33.yaml").read_text())["R3"]["fwd_10"]["gp"]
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
    """ωz 명령으로 180° 도는 데 걸린 시간(넘어지면 None) — 제자리(vx 0)와 걸으면서(vx > 0). 돌기 속도는 처음 1.5초를 뺀 평균, 두 다리가 닿은 시간 비율도 적는다."""
    from sim.walk.policy import Runner
    name, vx, wz, seconds = args
    sp = spec_of(name)
    r = Runner(RL / name, xml_path=judge_xml(sp["foot"]))
    probe = {}

    def on_start(sim, _r):
        probe["stop"] = StopProbe(sim, chain=sim.on_step)
        sim.on_step = probe["stop"]
    ok, _lg = r.run(vx, 0.0, wz, seconds=seconds, every=1000, ramp_s=0.3, on_start=on_start)
    tr = np.asarray(r.trace)
    yaw = np.unwrap(tr[:, 3])
    hit = np.nonzero(np.abs(yaw - yaw[0]) >= math.pi)[0]
    k = tr[:, 0] > 1.5
    rate = float((yaw[k][-1] - yaw[k][0]) / (tr[k][-1, 0] - tr[k][0, 0])) if k.sum() > 5 else float((yaw[-1] - yaw[0]) / tr[-1, 0])
    return {"run": name, "group": group(name), "vx": vx, "wz": wz, "fell": not ok, "t_180": round(float(tr[hit[0], 0]), 2) if len(hit) else None,
            "yaw_rate": round(rate, 3), "drift_m": round(float(np.hypot(tr[-1, 1] - tr[0, 1], tr[-1, 2] - tr[0, 2])), 3),
            "self_contact_ratio": probe["stop"].self_contact_ratio, **r.monitor_row()}


def turn(match=None, jobs=10, trials=False, out=None):
    C = walk.cfg()["w2"]
    names = runs(match, trials)
    for f in sorted({spec_of(x)["foot"] for x in names}):
        judge_xml(f)
    tasks = [(n, float(v), float(w), float(C["turn_seconds"])) for n in names for v in C["turn_vx"] for w in C["turn_wz"]]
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
        sim.d.qpos[0] = rl_model.BUMPS_START                 # 높이장의 뒤쪽 끝 가까이에서 출발(앞으로 7 m 남짓 — 가운데서 출발하면 0.35 m/s부터 바닥 끝을 걸어 나간다)
        sim.d.qpos[2] += 0.004                               # 요철 위에서 놓는다(학습 환경처럼)
    ok, lg = r.run(vx, seconds=seconds, on_start=on_start)
    lim = rl_model.BUMPS_HALF - rl_model.BUMPS_EDGE
    off = any(abs(t[1]) > lim or abs(t[2]) > lim for t in r.trace)       # 바닥 밖으로 나간 실행은 넘어짐이 아니다(평가가 잘못된 것 — 표에 따로 센다)
    row = {"run": name, "group": group(name), "cond": sp["cond"], "foot": sp["foot"], "vx": vx, "seed": seed, "fell": (not ok) and not off,
           "off_track": bool(off), "fell_at": None if ok else round(float(r.fell_at), 2)}
    row.update(measure(lg, r.trace) if ok and not off else {"ok": False})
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


def stop_design() -> dict:
    """정지턱마다 단계 3.7 판정 표의 값(out/reports/stage37.json의 loads14 — python -m sim.stage3.stage37 이 만든다): 서보 토크, 그 토크에서의 응력 비,
    무너짐·넘어짐에서 받은 10 ms 평균. 응력 비는 하중에 비례한다(3.7과 같은 셈) → 걷는 중 10 ms 평균 × ratio_at_servo ÷ servo_nm.
    표에는 왼쪽 정지턱만 있다(오른쪽은 같은 값). 파일이 없으면 {}."""
    p = REP / "stage37.json"
    if not p.exists():
        return {}
    L = (json.loads(p.read_text(encoding="utf-8")).get("loads14") or {}).get("stops") or {}
    out = {}
    for k, v in L.items():
        j = v.get("judge") or {}
        e = {"servo_nm": v.get("servo_nm"), "ratio_at_servo": v.get("ratio_at_servo"), "collapse_max_nm": j.get("collapse_max_nm"),
             "falls_p95_nm": j.get("falls_p95_nm"), "falls_max_nm": j.get("falls_max_nm")}
        out[k] = e
        if k.startswith("l_"):
            out["r_" + k[2:]] = e
    return out


def stop_ratio(design: dict, key: str, nm: float):
    """정지턱 key가 10 ms 평균 nm을 받을 때의 응력 비(허용 응력 대비). 표에 없으면 None."""
    d = (design or {}).get(key)
    if not d or not d.get("servo_nm") or d.get("ratio_at_servo") is None:
        return None
    return round(float(nm) * float(d["ratio_at_servo"]) / float(d["servo_nm"]), 3)


# ---------------------------------------------------------------- 정리
SUM_KEYS = ("speed", "step_length_L", "step_time", "step_width", "double_support_ratio", "sway", "bob", "midstance_knee_deg", "swing_knee_peak_deg",
            "heel_strike_ratio", "toe_off_ratio", "clearance_pass", "fall_ratio", "capture_err_x", "capture_err_y", "placement_r2_x", "placement_r2_y",
            "push_ratio", "speed_margin", "cot", "cot_act", "face_w_rms_dps", "face_a_max", "trunk_roll_amp_deg", "trunk_pitch_mean_deg", "phone_n",
            "phone_avg_n", "sat_ratio_max", "self_contact_ratio", "monitor_blocked_ratio", "arm_amp_deg", "arm_amp_diff_deg", "arm_offset_deg", "arm_lr_corr", "arm_leg_corr", "arm_lag_ratio",
            "toe_out_deg", "toe_out_diff_deg", "foot_tilt_deg", "step_len_asym", "trunk_roll_mean_deg", "face_w_roll_dps", "face_w_pitch_dps", "face_w_yaw_dps",
            "foot_flat_ratio", "foot_pitch_ic_deg", "foot_pitch_to_deg")
BL_KEYS = ("bl_speed", "bl_midstance_knee_deg", "bl_face_w_rms_dps", "bl_cot", "bl_phone_n", "bl_phone_avg_n")     # 백래시를 넣은 판(넘어지지 않은 씨앗만)


def _agg(rows, keys=SUM_KEYS) -> dict:
    """씨앗들의 평균·표준편차(넘어지지 않고 지표가 나온 것만), 넘어진 수."""
    ok = [r for r in rows if r.get("ok")]
    out = {"n": len(rows), "fell": sum(1 for r in rows if r.get("fell")), "n_ok": len(ok)}
    for k in keys:
        xs = [float(r[k]) for r in ok if isinstance(r.get(k), (int, float))]
        if xs:
            out[k] = [round(float(np.mean(xs)), 5), round(float(np.std(xs)), 5)]
    if any("bl_fell" in r for r in rows):
        out["bl_n"] = sum(1 for r in rows if "bl_fell" in r)
        out["bl_fell"] = sum(1 for r in rows if r.get("bl_fell"))
        for k in BL_KEYS:
            xs = [float(r[k]) for r in rows if isinstance(r.get(k), (int, float)) and not r.get("bl_fell")]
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
            out["bumps"][g] = {f"{v:.2f}": {**_agg([r for r in rr if r["vx"] == v], keys=("speed", "clearance_pass", "step_length_L", "midstance_knee_deg")),
                                            "off_track": sum(1 for r in rr if r["vx"] == v and r.get("off_track"))}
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
        # 넘어지지 않고 낸 가장 빠른 실제 속도(명령을 다 따라가지 못해도 — 평발 B5는 0.45 m/s 명령에 0.38 m/s로 걷는다)
        act = [a["speed"][0] for a in e["by_speed"].values() if a["fell"] == 0 and a["n_ok"] == a["n"] and a.get("speed")]
        e["top_actual"] = round(max(act), 3) if act else None
        st, sd = {}, {}
        for r in rr:
            for k, x in (r.get("stops") or {}).items():
                st[k] = max(st.get(k, 0.0), x["nm"])
                z = sd.setdefault(k, {"nm_max": 0.0, "avg10_nm_max": 0.0, "runs": 0, "events": 0, "impulse_nms_max": 0.0, "speeds": []})
                z["nm_max"] = max(z["nm_max"], x["nm"])
                z["avg10_nm_max"] = max(z["avg10_nm_max"], float(x.get("avg10_nm", 0.0)))
                z["runs"] += 1
                z["events"] += int(x.get("events", 0))
                z["impulse_nms_max"] = max(z["impulse_nms_max"], float(x.get("impulse_nms", 0.0)) / max(int(x.get("events", 1)), 1))
                z["speeds"].append(r["vx"])
        e["stops_nm_max"] = st
        e["stops"] = {k: {**z, "speeds": sorted(set(z["speeds"]))} for k, z in sd.items()}      # 속도 스윕에서 정지턱에 닿은 것: 실행 수·횟수·한 번의 충격량·닿은 속도
        out["groups"][g] = e
    if rb:
        out["robust"] = robust_table(rb["rows"])
    sd_all = stop_design()                                   # 걷는 중에 닿은 정지턱만 요약에 같이 적는다(보고서가 out/ 없이도 응력 비를 낸다)
    touched = {k for e in out["groups"].values() for k in (e.get("stops") or {})} | {k for e in (out.get("robust") or {}).values() for k in (e.get("stops") or {})}
    out["stop_design"] = {k: sd_all[k] for k in sorted(touched) if k in sd_all}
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
            by.setdefault((r["group"], r.get("vx", 0.0), r["wz"]), []).append(r)
        out["turn"] = {f"{g}@{v:.2f}@{w}": {"fell": sum(1 for r in rs if r["fell"]), "n": len(rs), "n_180": sum(1 for r in rs if r["t_180"] is not None),
                                            "t_180": round(float(np.mean([r["t_180"] for r in rs if r["t_180"] is not None])), 2) if any(r["t_180"] is not None for r in rs) else None,
                                            "yaw_rate": round(float(np.mean([abs(r["yaw_rate"]) for r in rs])), 3),
                                            "self_contact_ratio": round(float(np.mean([r.get("self_contact_ratio", 0.0) for r in rs])), 4),
                                            **({"monitor_blocked_ratio": round(float(np.mean([r.get("monitor_blocked_ratio", 0.0) for r in rs])), 5)}
                                               if any("monitor_blocked_ratio" in r for r in rs) else {})}
                       for (g, v, w), rs in sorted(by.items())}
    dst = Path(dst) if dst else ROOT / "docs" / "reports" / "walk_w2" / "summary.json"
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[w2] 정리 → {dst} (묶음 {len(out['groups'])})")
    return out


def quality(rows, turns=None) -> dict:
    """걸음 모양 점검: 실행마다 걸린 항목 {실행: [(속도, 항목, 값, 한도), ...]}. rows = 속도 스윕 줄, turns = 방향 전환 줄(있으면 걸으며 돌기 추종률도 본다)."""
    Q = walk.cfg()["w2"]["quality"]
    out = {}
    for r in rows:
        if r.get("model") != "judge" or not any(abs(r["vx"] - v) < 1e-6 for v in Q["speeds"]):
            continue
        bad = out.setdefault(r["run"], [])
        if r.get("fell"):
            bad.append((r["vx"], "넘어짐", None, None))
            continue
        for k, lim in Q.items():
            if k in ("speeds", "yaw_track", "arm_amp_min_deg") or not isinstance(r.get(k), (int, float)):
                continue
            v = float(r[k])
            if k == "arm_leg_corr" and float(r.get("arm_amp_deg") or 0.0) < Q.get("arm_amp_min_deg", 0.0):
                continue                                    # 거의 움직이지 않는 팔은 다리와 박자가 맞는지 따지지 않는다
            over = v > lim if k in ("arm_lr_corr", "arm_leg_corr") else abs(v) > lim
            if over:
                bad.append((r["vx"], k, round(v, 3), lim))
    for t in turns or []:
        if t.get("vx", 0.0) > 0 and t["run"] in out:
            ratio = abs(t["yaw_rate"]) / t["wz"]
            if t["fell"] or ratio < Q["yaw_track"]:
                out[t["run"]].append((t["vx"], f"yaw_track@{t['wz']}", None if t["fell"] else round(ratio, 2), Q["yaw_track"]))
    return out


def quality_table(q: dict) -> str:
    """점검 결과를 읽기 쉽게: 실행마다 걸린 항목(속도별 값)."""
    lines = []
    for run, bad in sorted(q.items()):
        if not bad:
            lines.append(f"{run}: 걸린 것 없음")
            continue
        by = {}
        for vx, k, v, lim in bad:
            by.setdefault(k, []).append(f"{vx:.2f}: {'–' if v is None else v}")
        lines.append(f"{run}: " + " | ".join(f"{k} [{', '.join(vs)}]" for k, vs in by.items()))
    return "\n".join(lines)


MAIN_RUNS = r"re:^B[2-5]_(flat|rocker)_R3_s\d+$"           # 본 묶음(여덟 조건 × 씨앗). 나머지(B1·H5·H3·얼굴 벌점 변형)는 VAR_RUNS
VAR_RUNS = r"re:^(B1_|.*_s\d+_.+$)"
PARTS = ("sweep", "robust", "push", "stand", "turn", "bumps")


def all_eval(jobs=10, n=1000, match=None, tag=""):
    """평가 한 벌: 스윕 → B0 → 무작위 n회 → 밀림(걷는 중·서서) → 돌기 → 요철 → 정리. 끝난 정책 전부(시험 실행 빼고). 한 시간 반쯤.
    match·tag: 일부 정책만 평가해 꼬리표를 붙인 파일(walk_w2_<평가><tag>.json)에 쓴다 — 본 묶음(MAIN_RUNS)을 먼저, 변형 묶음(VAR_RUNS)을 나중에
    평가하고 merge로 합친다(평가 코드를 그 사이에 바꾸지 않는다). 꼬리표가 있으면 요약은 out/reports/walk_w2_summary<tag>.json."""
    f = (lambda k: REP / f"walk_w2_{k}{tag}.json") if tag else (lambda k: None)
    t0 = time.time()
    sweep(match, jobs=jobs, out=f("sweep"))
    if not tag or not (REP / "walk_w2_b0.json").exists():
        b0(jobs=jobs)
    if not (REP / "walk_w2_b0_push.json").exists():
        b0_push(jobs=jobs)
    robust(n, match, jobs=jobs, out=f("robust"))
    push(match, jobs=jobs, out=f("push"))
    push(match, jobs=jobs, vx=0.0, out=f("stand"))
    turn(match, jobs=jobs, out=f("turn"))
    bumps(match, jobs=jobs, out=f("bumps"))
    out = summary(tag, REP / f"walk_w2_summary{tag}.json" if tag else None)
    print(f"[w2] 평가 한 벌 {time.time() - t0:.0f}s")
    return out


def merge(tags, out_tag: str = "") -> dict:
    """꼬리표가 붙은 평가 파일들(walk_w2_<평가><tag>.json)을 한 벌(walk_w2_<평가><out_tag>.json)로 합친다. 정책이 겹치면 멈춘다."""
    done = {}
    for k in PARTS:
        parts = [json.loads((REP / f"walk_w2_{k}{t}.json").read_text(encoding="utf-8")) for t in tags if (REP / f"walk_w2_{k}{t}.json").exists()]
        if not parts:
            continue
        names = [set(x) if k in ("push", "stand") else {r["run"] for r in (x if k == "turn" else x["rows"])} for x in parts]
        for a in range(len(names)):
            for b in range(a + 1, len(names)):
                assert not (names[a] & names[b]), f"{k}: 두 벌에 같은 정책 {sorted(names[a] & names[b])[:3]}"
        if k in ("push", "stand"):
            out = {n: v for x in parts for n, v in x.items()}
        elif k == "turn":
            out = [r for x in parts for r in x]
        else:
            out = {**parts[0], "rows": [r for x in parts for r in x["rows"]]}
            if k == "robust":
                assert len({x.get("n") for x in parts}) == 1, "무작위 평가 횟수가 다른 벌은 합치지 않는다"
        (REP / f"walk_w2_{k}{out_tag}.json").write_text(json.dumps(out, ensure_ascii=False), encoding="utf-8")
        done[k] = sum(len(x) for x in names)
    print(f"[w2] 합침 {list(tags)} → '{out_tag}': " + ", ".join(f"{k} {v}" for k, v in done.items()))
    return done


def hypotheses(S: dict | None = None) -> dict:
    """요약(summary.json)에서 가설 판정에 쓰는 숫자만: H2 = 조건 × 발마다 속도에 따른 지지 중간 무릎·휘두르는 무릎·뒤꿈치 닿기,
    B3·B4가 두 천장 사이 속도(0.20~0.30 m/s)에서 무릎 10° 이하·뒤꿈치 닿기 80% 이상인가, 한계 없는 B2에서도 그런가."""
    S = S or json.loads((ROOT / "docs" / "reports" / "walk_w2" / "summary.json").read_text(encoding="utf-8"))
    out = {"H2": {}}
    for g, e in S["groups"].items():
        if not re.fullmatch(r"B[2-5]_(flat|rocker)_R3", g):
            continue
        row = {}
        for v in ("0.10", "0.20", "0.25", "0.30", "0.40"):
            a = e["by_speed"].get(v)
            if a and "midstance_knee_deg" in a:
                row[v] = {"knee": a["midstance_knee_deg"], "swing": a.get("swing_knee_peak_deg"), "heel": a.get("heel_strike_ratio"), "speed": a.get("speed"),
                          "fell": a["fell"], "n": a["n"]}
        mid = [row[v] for v in ("0.20", "0.25", "0.30") if v in row and not row[v]["fell"]]
        full = len(mid) == 3                                 # 세 속도에서 모든 씨앗이 걸었을 때만 판정한다
        row["between"] = {"knee_le_10": full and all(r["knee"][0] <= 10.0 for r in mid), "heel_ge_0.8": full and all((r["heel"] or [0])[0] >= 0.8 for r in mid)}
        lo, hi = row.get("0.10"), row.get("0.30")
        if lo and hi:
            row["trend"] = {"knee_0.10_to_0.30": round(hi["knee"][0] - lo["knee"][0], 2),
                            "swing_0.10_to_0.30": round(hi["swing"][0] - lo["swing"][0], 2) if lo.get("swing") and hi.get("swing") else None}
        row["top_speed"] = e.get("top_speed")
        row["top_actual"] = e.get("top_actual")
        out["H2"][g] = row
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("models", "sweep", "robust", "push", "turn", "table", "b0", "b0push", "bumps", "summary", "all", "merge", "hyp", "quality"))
    ap.add_argument("--tags", nargs="+", default=None)        # merge: 합칠 꼬리표들(예: _main _var)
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
        print(json.dumps({g: {k: v for k, v in e.items() if k in ("n", "fell", "fell_ratio", "fell_by_push_ns", "fell_by_speed", "fell_within_2s_of_push", "phone_n_p50",
                                                                   "phone_n_p99", "phone_n_max", "phone_avg_n_p99", "phone_avg_n_max")} for g, e in t.items()}, ensure_ascii=False, indent=1))
    elif a.cmd == "push":                                    # --vx 0이면 서 있을 때의 밀림 회복(→ walk_w2_stand.json)
        push(a.match, a.jobs, a.trials, vx=a.vx, out=a.out)
    elif a.cmd == "turn":
        for r in turn(a.match, a.jobs, a.trials, out=a.out):
            print(r)
    elif a.cmd == "bumps":
        print(sweep_table(bumps(a.match, a.jobs, a.trials, out=a.out), keys=("speed", "step_length_L", "clearance_pass", "midstance_knee_deg")))
    elif a.cmd == "summary":
        summary(a.tag, a.out)
    elif a.cmd == "all":                                     # --match "re:정규식"(또는 main·var) --tag _main 이면 그 정책들만 꼬리표 파일로
        all_eval(a.jobs, a.n, {"main": MAIN_RUNS, "var": VAR_RUNS}.get(a.match, a.match), a.tag)
    elif a.cmd == "merge":                                   # --tags _main _var [--tag 결과 꼬리표] → 한 벌로 합치고 요약
        merge(a.tags, a.tag)
        summary(a.tag, a.out)
    elif a.cmd == "quality":                                 # 스윕 결과 파일(--out, 없으면 본 결과)에서 걸음 모양 점검. 방향 전환 결과가 옆에 있으면 같이
        p = Path(a.out) if a.out else REP / "walk_w2_sweep.json"
        tp = p.with_name(p.name.replace("sweep", "turn"))
        print(quality_table(quality(json.loads(p.read_text(encoding="utf-8"))["rows"], json.loads(tp.read_text(encoding="utf-8")) if tp.exists() and tp != p else None)))
    elif a.cmd == "hyp":
        print(json.dumps(hypotheses(json.loads(Path(a.out).read_text(encoding="utf-8")) if a.out else None), ensure_ascii=False, indent=1))
    elif a.cmd == "b0push":
        b0_push(a.jobs, out=a.out)
    elif a.cmd == "b0":
        print(sweep_table(b0(a.jobs, out=a.out)))
    elif a.cmd == "table":
        p = Path(a.out) if a.out else REP / "walk_w2_sweep.json"
        print(sweep_table(json.loads(p.read_text(encoding="utf-8"))["rows"]))


if __name__ == "__main__":
    main()
