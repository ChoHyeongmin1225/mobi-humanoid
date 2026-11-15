"""보행 지표 계산기(보행 연구 W0 — 사용자 문서 '넘어지듯 걷는 소형 휴머노이드 — 보행 연구·RL 설계서 v0.1'의 '사람다움 지표').

걸음을 만든 방법(ZMP 열린 루프, RL 정책, 사람)과 상관없이 같은 기록 틀(GaitLog)에서 같은 식으로 계산한다.
- 로봇: sim.walk.record.Recorder가 MuJoCo에서 모은다.
- 사람: sim.walk.human이 공개 자료(Fukuchi 2018)의 마커·바닥 반력에서 같은 틀을 만든다.

모든 길이는 m, 시간 s, 각 rad. 무차원 값은 다리 길이 L(엉덩이 높이)로 나눈다. 걷는 방향은 기록 구간의 무게중심 순이동 방향이다.

지표(문서 표와 같은 이름):
  걸음 길이 s/L, 걸음 폭 w/L, 옆 흔들림 ÷ L(한쪽 진폭), 위아래 흔들림 ÷ L(폭), 지지 중간 무릎, 뒤꿈치 닿기, 앞꿈치 떠남,
  앞서 밀기, 최소 발끝 여유 ÷ L, 발 디딤 예측 R², 낙하 비율, 포획 오차, 속도 여유, 이동 비용 CoT, 얼굴 흔들림.
밀림 회복은 시험 절차라 여기 없다(sim.walk.push).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

GRAV = 9.81
SIDES = ("l", "r")


@dataclass
class GaitLog:
    """한 번 걸은 기록(고른 시간 간격)."""
    t: np.ndarray                    # (N,)
    com: np.ndarray                  # (N, 3) 전신 무게중심
    com_vel: np.ndarray              # (N, 3)
    foot_pos: dict                   # 옆 → (N, 3) 발 좌표 원점(로봇: 발목 점)
    foot_R: dict                     # 옆 → (N, 3, 3) 발 회전(열: 발 x 앞, y 왼쪽, z 위)
    grf: dict                        # 옆 → (N, 3) 바닥이 발에 주는 힘(세계)
    cop: dict                        # 옆 → (N, 2) 압력 중심(세계 xy, 닿지 않으면 nan)
    mass: float
    leg: float                       # L
    sole: dict                       # 옆 → (x0, x1, y0, y1, z): 발 좌표의 발바닥 직사각형(뒤 끝, 앞 끝, 두 옆, 바닥 면 높이)
    joints: tuple = ()               # 관절 이름(q·qd·tau·tau_lim의 열)
    q: np.ndarray | None = None
    qd: np.ndarray | None = None
    tau: np.ndarray | None = None
    w0: np.ndarray | None = None     # (nj,) 그 전압의 무부하 속도
    stall: np.ndarray | None = None  # (nj,) 그 전압의 스톨 토크(전류 제한이 있으면 그 값은 tau_cap)
    tau_cap: np.ndarray | None = None  # (nj,) 속도와 상관없는 토크 상한(없으면 inf)
    env: dict | None = None          # W1 서보 한계 모양(관절 배열): cap(낮은 속도 상한), w_cap(여기까지 평평), w_max, tau_wmax, brake(nan이면 대칭).
                                     #   없으면 사양서 직선(stall, 0, w0, 0)
    p_elec: np.ndarray | None = None  # (N,) 서보 전체 전기 일률(W)
    head_w: np.ndarray | None = None  # (N, 3) 폰 각속도(rad/s)
    head_v: np.ndarray | None = None  # (N, 3) 폰 가운데 속도(m/s)
    knee: dict | None = None         # 옆 → (N,) 무릎 굽힘(관절 배열이 없을 때 — 사람 자료)
    ankle_power: dict | None = None  # 옆 → (N,) 발목 일률(없으면 q·tau에서)
    floor_z: float = 0.0
    meta: dict = field(default_factory=dict)

    @property
    def dt(self) -> float:
        return float(np.median(np.diff(self.t)))

    def col(self, name: str) -> int:
        return self.joints.index(name)

    def sole_center(self, side: str) -> np.ndarray:
        """발바닥 가운데(세계, (N, 3))."""
        x0, x1, y0, y1, z = self.sole[side]
        c = np.array([(x0 + x1) / 2, (y0 + y1) / 2, z])
        return self.foot_pos[side] + np.einsum("nij,j->ni", self.foot_R[side], c)

    def sole_heel(self, side: str) -> np.ndarray:
        """발바닥 뒤 끝 가운데(세계, (N, 3)) — 걸음 길이·폭의 기준점. 발끝이 밖으로 벌어져도(사람) 폭이 부풀지 않는다."""
        x0, _x1, y0, y1, z = self.sole[side]
        c = np.array([x0, (y0 + y1) / 2, z])
        return self.foot_pos[side] + np.einsum("nij,j->ni", self.foot_R[side], c)

    def sole_corners(self, side: str) -> np.ndarray:
        """발바닥 네 모서리(세계, (N, 4, 3)) — 뒤 안, 뒤 밖, 앞 안, 앞 밖 순서는 따지지 않는다."""
        x0, x1, y0, y1, z = self.sole[side]
        loc = np.array([[x0, y0, z], [x0, y1, z], [x1, y0, z], [x1, y1, z]])
        return self.foot_pos[side][:, None, :] + np.einsum("nij,kj->nki", self.foot_R[side], loc)

    def knee_angle(self, side: str) -> np.ndarray | None:
        if self.knee is not None:
            return self.knee[side]
        if self.q is not None and f"{side}_knee" in self.joints:
            return self.q[:, self.col(f"{side}_knee")]
        return None


# ---------------------------------------------------------------- 접지·걸음
def contact_mask(fz: np.ndarray, mg: float, on: float, off: float) -> np.ndarray:
    """수직 반력 → 닿음 여부(히스테리시스: on × mg 위에서 닿음, off × mg 아래에서 떨어짐)."""
    out = np.zeros(len(fz), dtype=bool)
    state = bool(fz[0] > on * mg)
    hi, lo = on * mg, off * mg
    for k, f in enumerate(fz):
        if state:
            if f < lo:
                state = False
        elif f > hi:
            state = True
        out[k] = state
    return out


def runs(mask: np.ndarray) -> list:
    """참인 구간 [(k0, k1)](k1은 다음 표본)."""
    d = np.diff(mask.astype(np.int8))
    starts = list(np.nonzero(d == 1)[0] + 1)
    ends = list(np.nonzero(d == -1)[0] + 1)
    if mask[0]:
        starts.insert(0, 0)
    if mask[-1]:
        ends.append(len(mask))
    return list(zip(starts, ends))


@dataclass
class Step:
    """한 걸음 = 발 하나가 새로 닿는 것. side가 새로 닿은 발, other가 그때 디디고 있던 발."""
    side: str
    k_ic: int                 # 닿은 표본
    k_to: int                 # 그 발이 다음에 떠나는 표본(기록 끝이면 N)
    k_prev_to: int | None     # 그 발이 닿기 전에 떠난 표본(휘두르기 시작)
    k_other_to: int | None    # 반대 발이 이 걸음 뒤에 떠나는 표본(양발 지지 끝)

    @property
    def other(self) -> str:
        return "r" if self.side == "l" else "l"


def debounce(mask: np.ndarray, n_gap: int, n_run: int) -> np.ndarray:
    """n_gap 표본보다 짧게 떨어진 틈은 닿은 것으로 메우고(착지 뒤 튐), 그 뒤 n_run 표본보다 짧게 닿은 구간은 지운다(스침)."""
    out = mask.copy()
    for k0, k1 in runs(~out):
        if 0 < k0 and k1 < len(out) and k1 - k0 < n_gap:
            out[k0:k1] = True
    for k0, k1 in runs(out):
        if k1 - k0 < n_run:
            out[k0:k1] = False
    return out


def find_steps(log: GaitLog, on: float = 0.05, off: float = 0.02, min_gap_s: float = 0.08, min_run_s: float = 0.02) -> tuple:
    """(걸음 목록, 접지 마스크). 기록 처음부터 닿아 있던 구간은 걸음으로 세지 않는다. min_gap_s보다 짧은 뜸과 min_run_s보다 짧은
    닿음은 걸음으로 치지 않는다."""
    mg = log.mass * GRAV
    ng, nr = int(round(min_gap_s / log.dt)), int(round(min_run_s / log.dt))
    mask = {s: debounce(contact_mask(log.grf[s][:, 2], mg, on, off), ng, nr) for s in SIDES}
    N = len(log.t)
    ic = []
    for s in SIDES:
        rs = runs(mask[s])
        for i, (k0, k1) in enumerate(rs):
            if k0 == 0:
                continue
            ic.append((k0, s, k1, rs[i - 1][1] if i > 0 else None))
    ic.sort()
    steps = []
    for k0, s, k1, kp in ic:
        o = "r" if s == "l" else "l"
        nxt = [b for a, b in runs(mask[o]) if a <= k0 < b]
        steps.append(Step(s, int(k0), int(k1), None if kp is None else int(kp), int(nxt[0]) if nxt and nxt[0] < N else None))
    return steps, mask


def heading(log: GaitLog, k0: int = 0, k1: int | None = None) -> tuple:
    """걷는 방향 단위 벡터 ex(수평)와 왼쪽 ey."""
    k1 = len(log.t) - 1 if k1 is None else k1
    d = log.com[k1, :2] - log.com[k0, :2]
    n = float(np.linalg.norm(d))
    if n < 1e-6:
        ex = np.array([1.0, 0.0])
    else:
        ex = d / n
    return ex, np.array([-ex[1], ex[0]])


# ---------------------------------------------------------------- 지표
def _r2(X: np.ndarray, y: np.ndarray, min_sd: float) -> float | None:
    """y를 [1, X]로 선형 회귀한 R². 표본이 모자라거나 y가 거의 변하지 않으면 None."""
    ok = np.isfinite(X).all(axis=1) & np.isfinite(y)
    X, y = X[ok], y[ok]
    n = len(y)
    if n < X.shape[1] + 8 or float(np.std(y)) < min_sd:
        return None
    A = np.hstack([np.ones((n, 1)), X])
    coef, *_ = np.linalg.lstsq(A, y, rcond=None)
    res = y - A @ coef
    return float(1.0 - np.sum(res ** 2) / np.sum((y - y.mean()) ** 2))


def analyze(log: GaitLog, cfg: dict | None = None) -> dict:
    """기록 하나의 지표 모음. cfg(없으면 기본): contact_on·contact_off(× mg), skip_first·skip_last(걸음 수), edge_window_s(닿는·떠나는
    순간 압력 중심을 볼 시간), third(뒤·앞 1/3 경계), push_frac·push_min(밀기 시작 판정 — push_min은 m·g·√(gL)에 대한 비), r2_min_sd(m)."""
    c = {"contact_on": 0.05, "contact_off": 0.02, "min_gap_s": 0.08, "min_run_s": 0.02, "skip_first": 4, "skip_last": 2,
         "edge_window_s": 0.010, "third": 1.0 / 3.0, "push_frac": 0.1, "push_min": 0.01, "r2_min_sd": 0.0005}
    c.update(cfg or {})
    L, mg, dt = log.leg, log.mass * GRAV, log.dt
    steps_all, mask = find_steps(log, c["contact_on"], c["contact_off"], c["min_gap_s"], c["min_run_s"])
    out = {"n_steps_all": len(steps_all)}
    steps = steps_all[c["skip_first"]:len(steps_all) - c["skip_last"]] if len(steps_all) > c["skip_first"] + c["skip_last"] else []
    out["n_steps"] = len(steps)
    if len(steps) < 4:
        out["ok"] = False
        return out
    out["ok"] = True
    ka, kb = steps[0].k_ic, steps[-1].k_ic
    ex, ey = heading(log, ka, kb)
    ctr = {s: log.sole_heel(s) for s in SIDES}                   # 걸음 길이·폭·발 자리는 뒤꿈치 가운데로 잰다
    corners = {s: log.sole_corners(s) for s in SIDES}
    px = {s: ctr[s][:, :2] @ ex for s in SIDES}
    py = {s: ctr[s][:, :2] @ ey for s in SIDES}
    cx, cy, cz = log.com[:, :2] @ ex, log.com[:, :2] @ ey, log.com[:, 2] - log.floor_z
    vx, vy = log.com_vel[:, :2] @ ex, log.com_vel[:, :2] @ ey

    # ---- 속도·박자
    T = float(log.t[kb] - log.t[ka])
    dist = float(cx[kb] - cx[ka])
    v = dist / T
    out.update({"speed": v, "froude": v * v / (GRAV * L), "step_time": T / (len(steps) - 1), "cadence_per_min": 60.0 * (len(steps) - 1) / T})

    # ---- 걸음 길이·폭
    s_len = np.array([px[st.side][st.k_ic] - px[st.other][st.k_ic] for st in steps])
    s_wid = np.array([abs(py[st.side][st.k_ic] - py[st.other][st.k_ic]) for st in steps])
    out.update({"step_length": float(s_len.mean()), "step_length_L": float(s_len.mean() / L), "step_length_sd": float(s_len.std()),
                "step_width": float(s_wid.mean()), "step_width_L": float(s_wid.mean() / L), "step_width_sd": float(s_wid.std())})

    # ---- 지지 비율
    both = mask["l"] & mask["r"]
    none = ~mask["l"] & ~mask["r"]
    seg = slice(ka, kb)
    out.update({"double_support_ratio": float(both[seg].mean()), "flight_ratio": float(none[seg].mean()),
                "stance_ratio": float(0.5 * (mask["l"][seg].mean() + mask["r"][seg].mean()))})

    # ---- 옆·위아래 흔들림
    sway, bob = [], []
    same = {s: [st for st in steps if st.side == s] for s in SIDES}
    for s in SIDES:
        for a, b in zip(same[s][:-1], same[s][1:]):                       # 한 활보(같은 발이 다시 닿을 때까지)
            k0, k1 = a.k_ic, b.k_ic
            y = cy[k0:k1 + 1]
            y = y - np.linspace(y[0], y[-1], len(y))                       # 옆으로 흐르는 만큼 뺀다
            sway.append((y.max() - y.min()) / 2)
    for a, b in zip(steps[:-1], steps[1:]):
        z = cz[a.k_ic:b.k_ic + 1]
        bob.append(z.max() - z.min())
    out.update({"sway": float(np.mean(sway)), "sway_L": float(np.mean(sway) / L), "bob": float(np.mean(bob)), "bob_L": float(np.mean(bob) / L),
                "com_height": float(cz[seg].mean())})

    # ---- 한발 지지 중간 무릎
    knees = []
    mids = {}                                                              # 걸음 번호 → 그 걸음 앞 한발 지지 중간 표본
    for i, st in enumerate(steps):
        o = st.other                                                       # st.side가 휘두르는 동안 o가 한 발로 디딘다
        k0 = st.k_prev_to
        if k0 is None or k0 >= st.k_ic:
            continue
        km = (k0 + st.k_ic) // 2
        mids[i] = km
        ang = log.knee_angle(o)
        if ang is not None:
            knees.append(float(ang[km]))
    if knees:
        out["midstance_knee_deg"] = float(np.degrees(np.mean(knees)))
        out["midstance_knee_deg_max"] = float(np.degrees(np.max(knees)))

    # ---- 뒤꿈치 닿기·앞꿈치 떠남
    nw = max(1, int(round(c["edge_window_s"] / dt)))

    def cop_u(side, k0, k1):
        """구간의 힘 가중 압력 중심을 발 길이로 정규화(0 = 뒤 끝, 1 = 앞 끝)."""
        x0, x1 = log.sole[side][0], log.sole[side][1]
        fz = log.grf[side][k0:k1, 2]
        cp = log.cop[side][k0:k1]
        ok = np.isfinite(cp[:, 0]) & (fz > 0)
        if not ok.any():
            return None
        p3 = np.column_stack([cp[ok], np.full(ok.sum(), log.floor_z)])
        loc = np.einsum("nji,nj->ni", log.foot_R[side][k0:k1][ok], p3 - log.foot_pos[side][k0:k1][ok])
        xs = float(np.sum(loc[:, 0] * fz[ok]) / np.sum(fz[ok]))
        return (xs - x0) / (x1 - x0)

    u_ic = [cop_u(st.side, st.k_ic, st.k_ic + nw) for st in steps]
    u_to = [cop_u(st.side, max(st.k_ic, st.k_to - nw), st.k_to) for st in steps if st.k_to < len(log.t)]
    u_ic = np.array([u for u in u_ic if u is not None])
    u_to = np.array([u for u in u_to if u is not None])
    if len(u_ic):
        out.update({"heel_strike_ratio": float(np.mean(u_ic < c["third"])), "ic_cop_u": float(u_ic.mean())})
    if len(u_to):
        out.update({"toe_off_ratio": float(np.mean(u_to > 1.0 - c["third"])), "to_cop_u": float(u_to.mean())})

    # ---- 발끝 여유
    pass_h, max_h, mtc = [], [], []
    for st in steps:
        k0 = st.k_prev_to
        if k0 is None or k0 >= st.k_ic:
            continue
        h = corners[st.side][k0:st.k_ic, :, 2].min(axis=1) - log.floor_z
        rel = px[st.side][k0:st.k_ic] - px[st.other][k0:st.k_ic]
        ahead = np.nonzero(rel >= 0)[0]
        if len(ahead):
            pass_h.append(float(h[ahead[0]]))
        max_h.append(float(h.max()))
        n = len(h)
        if n >= 8:                                                         # 사람식 MTC: 가운데 구간(20~80%)의 국소 최소
            mid = h[n // 5:n - n // 5]
            i = int(np.argmin(mid))
            if 0 < i < len(mid) - 1:
                mtc.append(float(mid[i]))
    if pass_h:
        out.update({"clearance_pass": float(np.mean(pass_h)), "clearance_pass_L": float(np.mean(pass_h) / L),
                    "clearance_pass_min": float(np.min(pass_h))})
    if max_h:
        out["foot_lift_max"] = float(np.mean(max_h))
    if mtc:
        out.update({"mtc": float(np.mean(mtc)), "mtc_L": float(np.mean(mtc) / L), "mtc_steps": len(mtc)})

    # ---- 포획점: 낙하 비율·포획 오차
    z0 = out["com_height"]
    om = math.sqrt(GRAV / z0)
    xi_x, xi_y = cx + vx / om, cy + vy / om
    front = np.full(len(log.t), -np.inf)
    for s in SIDES:
        fx = (corners[s][:, :, :2] @ ex).max(axis=1)
        front = np.where(mask[s], np.maximum(front, fx), front)
    falling = xi_x > front
    out.update({"omega": om, "fall_ratio": float(falling[seg].mean()),
                "xi_ahead_max": float(np.max((xi_x - front)[seg][np.isfinite(front[seg])])) if np.isfinite(front[seg]).any() else None})
    bx, by = [], []
    for st in steps:
        k = max(st.k_ic - 1, 0)
        sg = 1.0 if st.side == "l" else -1.0
        bx.append(px[st.side][st.k_ic] - xi_x[k])
        by.append(sg * (py[st.side][st.k_ic] - xi_y[k]))
    bx, by = np.array(bx), np.array(by)
    out.update({"capture_bx": float(bx.mean()), "capture_by": float(by.mean()), "capture_err_x": float(bx.std()), "capture_err_y": float(by.std()),
                "capture_err_x_L": float(bx.std() / L), "capture_err_y_L": float(by.std() / L)})

    # ---- 발 디딤 예측 R²(한발 지지 중간의 몸 상태 → 다음 발 자리)
    rows, tx, ty = [], [], []
    for i, st in enumerate(steps):
        if i not in mids:
            continue
        km, o = mids[i], st.other
        sg = 1.0 if st.side == "l" else -1.0
        rows.append([cx[km] - px[o][km], sg * (cy[km] - py[o][km]), vx[km], sg * vy[km]])
        tx.append(px[st.side][st.k_ic] - px[o][st.k_ic])
        ty.append(sg * (py[st.side][st.k_ic] - py[o][st.k_ic]))
    if rows:
        X = np.array(rows)
        out["placement_r2_x"] = _r2(X, np.array(tx), c["r2_min_sd"])
        out["placement_r2_y"] = _r2(X, np.array(ty), c["r2_min_sd"])
        out["placement_n"] = len(rows)

    # ---- 앞서 밀기: 뒷발목이 미는 일(발끝을 내리는 쪽으로 양의 일률)의 시작 − 앞발이 닿는 시각
    lead, peaks = [], []
    pushed = 0
    p_ref = mg * math.sqrt(GRAV * L)                                       # 일률의 무차원 기준(사람과 견줄 때)
    for st in steps:
        o = st.other                                                       # 뒷발
        pw = _ankle_push_power(log, o)
        if pw is None or st.k_other_to is None:
            continue
        k0 = max(st.k_ic - int(round(0.6 * out["step_time"] / dt)), 0)
        k1 = min(st.k_other_to + 1, len(log.t))
        w = pw[k0:k1]
        if not len(w):
            continue
        peaks.append(float(w.max()) / p_ref)
        if w.max() < c["push_min"] * p_ref:
            continue
        pushed += 1
        kp = int(np.argmax(w))
        thr = c["push_frac"] * w[kp]
        k = kp
        while k > 0 and w[k - 1] >= thr:
            k -= 1
        lead.append(float(log.t[k0 + k] - log.t[st.k_ic]))
    if _ankle_push_power(log, "l") is not None:
        out["push_ratio"] = pushed / len(steps)
        out["push_peak"] = float(np.mean(peaks)) if peaks else 0.0          # 발목 미는 일률 꼭대기 ÷ (m·g·√(gL))
        if lead:
            out.update({"push_onset_s": float(np.median(lead)), "push_before_ratio": float(np.mean(np.array(lead) < 0))})

    # ---- 서보: 속도 여유·포화
    if log.qd is not None and log.w0 is not None:
        out["servo"] = servo_use(log, mask, ka, kb)
        out["speed_margin"] = min(v["margin"] for v in out["servo"].values())
        out["speed_margin_joint"] = min(out["servo"], key=lambda j: out["servo"][j]["margin"])

    # ---- 이동 비용
    if log.p_elec is not None and dist > 1e-3:
        E = float(np.sum(log.p_elec[ka:kb]) * dt)
        out.update({"power_w": E / T, "cot": E / (mg * dist)})
        idle = float(log.meta.get("idle_w", 0.0))                           # 서보 대기 전력(움직이지 않아도 드는 몫)
        out.update({"power_act_w": E / T - idle, "cot_act": (E - idle * T) / (mg * dist)})

    # ---- 얼굴(폰) 흔들림
    if log.head_w is not None:
        w = np.linalg.norm(log.head_w[seg], axis=1)
        out.update({"face_w_rms_dps": float(np.degrees(np.sqrt(np.mean(w ** 2)))), "face_w_max_dps": float(np.degrees(w.max()))})
    if log.head_v is not None:
        a = np.gradient(log.head_v, dt, axis=0)[seg]
        an = np.linalg.norm(a, axis=1)
        out.update({"face_a_rms": float(np.sqrt(np.mean(an ** 2))), "face_a_max": float(an.max())})
    return out


def _ankle_push_power(log: GaitLog, side: str):
    """발목이 발끝을 내리는 쪽(+)으로 하는 양의 일률(W). 값이 없으면 None."""
    if log.ankle_power is not None:
        return np.maximum(log.ankle_power[side], 0.0)
    name = f"{side}_ankle_pitch"
    if log.tau is None or log.qd is None or name not in log.joints:
        return None
    i = log.col(name)
    p = log.tau[:, i] * log.qd[:, i]
    return np.where(log.qd[:, i] > 0, np.maximum(p, 0.0), 0.0)            # 발끝 내림 = + (SPEC 3장 부호)


def drive_limit(env: dict, i: int, w_abs):
    """관절 i가 속도 w_abs로 밀 때 낼 수 있는 토크(W1 서보 한계 모양)."""
    cap, wc, wm, tw = env["cap"][i], env["w_cap"][i], env["w_max"][i], env["tau_wmax"][i]
    lim = np.maximum(0.0, np.minimum(cap, cap + (tw - cap) * (w_abs - wc) / (wm - wc)))
    return np.where(w_abs >= wm, 0.0, lim)


def speed_at(env: dict, i: int, tau_abs):
    """관절 i가 토크 tau_abs를 내면서 낼 수 있는 속도(한계 모양을 뒤집은 것)."""
    cap, wc, wm, tw = env["cap"][i], env["w_cap"][i], env["w_max"][i], env["tau_wmax"][i]
    t = np.minimum(tau_abs, cap)
    w = wc + (cap - t) * (wm - wc) / max(cap - tw, 1e-9)
    return np.clip(w, 1e-6, wm)


def servo_use(log: GaitLog, mask: dict, ka: int, kb: int) -> dict:
    """다리 관절마다 속도·토크 쓰임(전체, 디딤, 휘두름): 속도 비 최대(|ω| ÷ 무부하), 쓰임 최대(|ω|/ω₀ + |τ|/스톨 — 1이면 속도-토크
    직선 위), 하중 최대(|τ| ÷ 그 속도에서 낼 수 있는 토크 — 한계 모양이 직선이 아니어도 1이면 한계), 포화 시간 비율,
    속도 여유 = 1 − 최대(|ω| ÷ 그 토크에서 낼 수 있는 속도)."""
    out = {}
    seg = slice(ka, kb)
    cap = log.tau_cap if log.tau_cap is not None else np.full(len(log.joints), np.inf)
    env = log.env or {"cap": log.stall, "w_cap": np.zeros(len(log.joints)), "w_max": log.w0, "tau_wmax": np.zeros(len(log.joints)),
                      "brake": np.full(len(log.joints), np.nan)}
    for i, j in enumerate(log.joints):
        side = j[0] if j[:2] in ("l_", "r_") else None
        wa = np.abs(log.qd[seg, i])
        ta = np.abs(log.tau[seg, i]) if log.tau is not None else np.zeros_like(wa)
        w = wa / log.w0[i]
        use = w + ta / log.stall[i]
        drive = drive_limit(env, i, wa)
        braking = (log.tau[seg, i] * log.qd[seg, i] < 0) if log.tau is not None else np.zeros_like(wa, dtype=bool)
        lim = np.where(braking & np.isfinite(env["brake"][i]), env["brake"][i], drive)
        lim = np.minimum(lim, cap[i])
        load = ta / np.maximum(lim, 1e-9)
        sat = ta >= lim - 1e-9
        row = {"speed_ratio_max": float(w.max()), "use_max": float(use.max()), "load_max": float(np.minimum(load, 99.0).max()),
               "sat_ratio": float(sat.mean()), "margin": float(1.0 - np.max(wa / speed_at(env, i, ta))),
               "torque_rms": float(np.sqrt(np.mean(log.tau[seg, i] ** 2))) if log.tau is not None else None,
               "torque_max": float(ta.max())}
        if side is not None and any(x in j for x in ("hip", "knee", "ankle")):
            st = mask[side][seg]
            for name, m in (("stance", st), ("swing", ~st)):
                if m.any():
                    row[name] = {"speed_ratio_max": float(w[m].max()), "use_max": float(use[m].max()), "load_max": float(np.minimum(load[m], 99.0).max()),
                                 "sat_ratio": float(sat[m].mean()), "sat_s": float(sat[m].sum() * log.dt)}
        out[j] = row
    return out
