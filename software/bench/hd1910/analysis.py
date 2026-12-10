"""측정 결과(JSON) → 학습 모델의 값. measure.py(시험 하나 끝날 때의 표)와 fit.py(모두 모아 제안)가 같이 쓴다.

모델은 학습과 같은 식이다(`fake.py` 머리말의 표). 값을 푸는 차례와 까닭:

| 차례 | 시험 | 푸는 값 | 쓰는 식 |
| --- | --- | --- | --- |
| 1 | latency | 서보 안 지연 L | 목표를 쓴 뒤 위치 = ½a(t − L)² — √Δ가 t에 곧은 선, 그 선이 0이 되는 t |
| 2 | friction(느림) | 위치 제어 세기 kp, 멈춤 마찰 b, 부하 비례 c | 등속으로 움직일 때 모터 토크 τ = kp·e − kd·ω. 빈 축 τ(1−c) = b · 들기 τ(1−c) − b = G · 내리기 τ(1+c) + b = G |
| 3 | hold | 스톨 kt·V/R | 들다가 멈춘 자리: G = 스톨 × (1 − c₀) − b₀ (느릴 때 마찰) |
| 4 | speed | ke | 무부하 등속: kt/R × (V − ke·ω) = b/(1 − c) |
| 5 | friction(빠름) | 기본 마찰 base · stribeck | 빈 축 2 rad/s, kd = kt·ke/R(3 · 4에서) |
| 6 | step | P마다 kp, 관성 J | 계단 응답을 같은 식의 시뮬로 맞춘다(격자 찾기) |
| 7 | heat | 열저항 · 시간 상수 | T = T∞ − (T∞ − T₀)e^(−t/τ) |

2~5는 서로 값을 빌려 쓰므로 세 번 되풀이한다. 없는 시험의 값은 학습 모델(stage_e.yaml)의 값을 빌리고 그렇다고 적는다.
"""
from __future__ import annotations

import math

import numpy as np

from bench.hd1910.common import FW_READ_TO_WRITE_MS, TRAIN_ARMATURE_SCALE, TRAIN_BASE_FRICTION_SCALE, assumed, stall_at
from bench.hd1910.fake import RAD

G = 9.81
DT = 0.0005


# ------------------------------------------------------------ 마찰 모양
def stribeck(w, ws, alpha):
    return np.exp(-(np.abs(w) / ws) ** alpha)


def friction_from_A(A: dict, scale: float | None = None) -> dict:
    """학습 모델의 마찰(부하 배율은 학습 범위 가운데) → 풀이에 쓰는 꼴."""
    F = A["fr"]
    s = sum(A["load_scale"]) / 2 if scale is None else scale
    return {"base": F["base"], "stribeck": F["stribeck"], "c0": s * F["load"], "cs": s * F["load_stribeck"], "ws": F["w_stribeck"], "alpha": F["alpha"]}


def b_at(fr, w):
    return fr["base"] + fr["stribeck"] * float(stribeck(w, fr["ws"], fr["alpha"]))


def c_at(fr, w):
    return fr["c0"] + fr["cs"] * float(stribeck(w, fr["ws"], fr["alpha"]))


def lever_torque(mass_g, arm_mm, arm_mass_g=0.0, arm_com_mm=0.0) -> float:
    """팔이 수평일 때 추 + 팔 자체가 거는 토크(N·m)."""
    return G * (mass_g * arm_mm + arm_mass_g * arm_com_mm) * 1e-6


def lever_inertia(mass_g, arm_mm, arm_mass_g=0.0, arm_com_mm=0.0) -> float:
    """추(점) + 팔(끝을 축에 둔 막대 — 길이 2 × 무게중심)의 관성(kg·m²)."""
    return mass_g * 1e-3 * (arm_mm * 1e-3) ** 2 + arm_mass_g * 1e-3 * (2 * arm_com_mm * 1e-3) ** 2 / 3


# ------------------------------------------------------------ 모델(예측)
def model_noload(A, V, fr=None, kt_R=None, ke=None) -> float:
    """무부하 등속(rad/s): kt/R (V − ke ω) = b(ω) ÷ (1 − c(ω))."""
    fr = fr or friction_from_A(A)
    kt_R = kt_R or A["kt"] / A["R"]
    ke = ke or A["ke"]
    w = V / ke
    for _ in range(50):
        tau = b_at(fr, w) / (1 - c_at(fr, w))
        w = (V - tau / kt_R) / ke
    return w


def model_lift(A, V, fr=None, stall=None) -> float:
    """들다가 멈추는 토크(N·m) = 스톨 × (1 − c₀) − b₀."""
    fr = fr or friction_from_A(A)
    st = stall if stall is not None else stall_at(A, V)
    return st * (1 - c_at(fr, 0.0)) - b_at(fr, 0.0)


# ------------------------------------------------------------ 시뮬(계단 응답 맞추기) — fake.SimServo와 같은 식을 여러 값에 한꺼번에
def sim_batch(kp, J, *, kd, fr, V, kt, R, ke, limit, lag, q0, goal_old, goal_new, t_end, w0_init=0.0):
    """kp · J 배열(같은 모양) → (시각, 위치 rad 배열[..., n]). 목표는 lag 뒤에 goal_old → goal_new."""
    kp = np.asarray(kp, float)
    J = np.asarray(J, float)
    n = int(math.ceil(t_end / DT))
    q = np.full(kp.shape, float(q0))
    w = np.full(kp.shape, float(w0_init))
    stall, wmax = kt * V / R, V / ke
    edge = wmax * (1.0 + limit / stall)
    out = np.empty(kp.shape + (n,))
    ts = np.arange(n) * DT
    for k in range(n):
        g = goal_new if ts[k] >= lag else goal_old
        tau = kp * (g - q) - kd * w
        wc = np.clip(w, -edge, edge)
        lo = np.maximum(stall * (-1.0 - wc / wmax), -limit)
        hi = np.minimum(stall * (1.0 - wc / wmax), limit)
        tau = np.clip(tau, lo, hi)
        e = np.exp(-(np.abs(w) / fr["ws"]) ** fr["alpha"])
        f = fr["base"] + fr["stribeck"] * e + (fr["c0"] + fr["cs"] * e) * np.abs(tau)
        rest = w == 0.0
        a_rest = np.where(np.abs(tau) > f, (tau - np.sign(tau) * f) / J, 0.0)
        a_move = (tau - np.sign(w) * f) / J
        w_new = w + np.where(rest, a_rest, a_move) * DT
        w_new = np.where(~rest & (w_new * w < 0.0), 0.0, w_new)
        w = w_new
        q = q + w * DT
        out[..., k] = q
    return ts + DT, out


# ------------------------------------------------------------ 1. 지연
def latency_one(rec: dict) -> dict:
    """한 번: t_cmd(쓰기 끝), 표본 [(t, 위치)] → 처음 바뀐 때 · 포물선으로 푼 지연(ms)."""
    t0 = rec["t_cmd"]
    p0 = rec["p0"]
    d = rec["dir"]
    pts = [(t - t0, d * (p - p0)) for t, p in rec["samples"]]
    first = next((t for t, x in pts if x >= 2), None)
    fit = [(t, math.sqrt(x)) for t, x in pts if 2 <= x <= 40]
    L = None
    if len(fit) >= 3:
        tt = np.array([a for a, _ in fit])
        yy = np.array([b for _, b in fit])
        s, c = np.polyfit(tt, yy, 1)
        if s > 0:
            L = -c / s
    return {"first_ms": None if first is None else first * 1e3, "fit_ms": None if L is None else L * 1e3}


def latency(data: dict) -> dict:
    rows = [latency_one(r) for r in data["runs"]]
    f = [r["fit_ms"] for r in rows if r["fit_ms"] is not None]
    fc = [r["first_ms"] for r in rows if r["first_ms"] is not None]
    poll = [r["poll_ms"] for r in data["runs"] if r.get("poll_ms")]
    return {"lag_ms": float(np.median(f)) if f else None, "lag_spread_ms": (float(np.percentile(f, 10)), float(np.percentile(f, 90))) if f else None,
            "first_change_ms": float(np.median(fc)) if fc else None, "poll_ms": float(np.median(poll)) if poll else None, "n": len(rows)}


# ------------------------------------------------------------ 2. 마찰(느림) + 5(빠름)
def _goal_at(writes, t):
    """서보가 본 목표의 시간 평균: 쓴 목표는 다음 쓰기까지 계단으로 머문다 → 곧은 선을 쓰기 간격의 반만큼 늦춘 값."""
    tw = np.array([a for a, _ in writes])
    gw = np.array([b for _, b in writes], float)
    half = 0.5 * float(np.median(np.diff(tw))) if len(tw) > 2 else 0.0
    return np.interp(t - half, tw, gw)


def sweep_rows(trace: dict, L: float, trim: float = 0.15):
    """등속 구간의 표본 → (e rad, ω rad/s, 위치 걸음) 배열. 처음 · 끝 trim(비율)은 버린다."""
    t = np.array([s[0] for s in trace["samples"]])
    p = np.array([s[1] for s in trace["samples"]], float)
    g = _goal_at(trace["writes"], t - L)
    lo, hi = trace["p_from"], trace["p_to"]
    span = hi - lo
    a, b = lo + trim * span, hi - trim * span
    keep = (p - a) * (p - b) <= 0
    t, p, g = t[keep], p[keep], g[keep]
    if len(t) < 5:
        return None
    w = np.polyfit(t, p, 1)[0] * RAD
    return {"e": (g - p) * RAD, "w": w, "p": p, "dir": 1 if hi > lo else -1}


def fit_friction(data: dict, L: float, kd: float, fr_shape: dict) -> dict:
    """느린 빈 축 · 느린 들기 · 내리기로 kp, b, c → 빠른 빈 축으로 base · stribeck을 가른다."""
    slow, fast = data["slow"], data["fast"]
    rows_A, rows_y, kinds = [], [], []
    groups = []                                              # (종류, e, ω, G)
    for tr in data["unloaded"]:
        r = sweep_rows(tr, L) if tr["w_cmd"] == slow else None
        if r is None:
            continue
        d = r["dir"]
        groups.append(("free", d * r["e"], abs(r["w"]), np.zeros_like(r["e"])))
    lev = data.get("lever")
    for tr in data.get("loaded", []):
        r = sweep_rows(tr, L)
        if r is None:
            continue
        up = lev["up"]
        phi = up * (r["p"] - lev["p_h"]) * RAD
        Gp = lev["g0"] * np.cos(phi)
        wu = up * r["w"]
        groups.append(("lift" if wu > 0 else "lower", up * r["e"], wu, Gp))
    if not groups:
        return {}
    best = None
    for c in np.linspace(0.0, 0.9, 181):
        A_, y_ = [], []
        for kind, e, w, Gp in groups:
            k = (1 - c) if kind in ("free", "lift") else (1 + c)
            sgn = -1.0 if kind in ("free", "lift") else 1.0
            A_.append(np.column_stack([k * e, np.full_like(e, sgn)]))
            y_.append(Gp + k * kd * w)
        A_, y_ = np.vstack(A_), np.concatenate(y_)
        sol, *_ = np.linalg.lstsq(A_, y_, rcond=None)
        res = float(np.mean((A_ @ sol - y_) ** 2))
        if best is None or res < best[0]:
            best = (res, c, sol)
    has_load = any(k != "free" for k, *_ in groups)
    _, c_s, (kp, b_s) = best
    out = {"kp": float(kp), "b_slow": float(b_s), "c_slow": float(c_s) if has_load else None, "w_slow": slow, "rms_nm": math.sqrt(best[0])}
    if not has_load:                                         # 추 없이: c를 모르므로 학습 모델의 c로 kp · b만
        c_s = c_at(fr_shape, slow)
        A_ = np.vstack([np.column_stack([(1 - c_s) * e, -np.ones_like(e)]) for _, e, w, _ in groups])
        y_ = np.concatenate([(1 - c_s) * kd * w for _, e, w, _ in groups])
        (kp, b_s), *_ = np.linalg.lstsq(A_, y_, rcond=None)
        out.update(kp=None, b_slow=float(b_s), note="추 없는 시험만 — kp · c는 학습 모델 값을 빌림")
    # 빠른 빈 축: (kp e − kd ω)(1 − c_f) = b_f
    bf = []
    kp_use = out["kp"] if out["kp"] else data.get("kp_hint")
    if kp_use:
        e_s = float(stribeck(fast, fr_shape["ws"], fr_shape["alpha"]))
        c_ratio = (fr_shape["c0"] + fr_shape["cs"] * e_s) / (fr_shape["c0"] + fr_shape["cs"] * float(stribeck(slow, fr_shape["ws"], fr_shape["alpha"])))
        c_f = (c_s if c_s is not None else c_at(fr_shape, slow)) * c_ratio
        for tr in data["unloaded"]:
            r = sweep_rows(tr, L) if tr["w_cmd"] == fast else None
            if r is None:
                continue
            d = r["dir"]
            bf.append(float(np.mean((kp_use * d * r["e"] - kd * abs(r["w"])) * (1 - c_f))))
        out["c_fast"] = c_f
    out["b_fast"] = float(np.mean(bf)) if bf else None
    out["w_fast"] = fast
    return out


def split_friction(fric: dict, fr_shape: dict) -> dict:
    """두 속도의 b · 한 속도의 c → base · stribeck · c0 · cs(속도 모양 ws · alpha와 c0:cs 비는 학습 모델 것)."""
    ws, al = fr_shape["ws"], fr_shape["alpha"]
    out = dict(fr_shape)
    if fric.get("b_slow") is not None and fric.get("b_fast") is not None:
        es, ef = float(stribeck(fric["w_slow"], ws, al)), float(stribeck(fric["w_fast"], ws, al))
        st = (fric["b_slow"] - fric["b_fast"]) / (es - ef)
        out["stribeck"] = max(0.0, st)
        out["base"] = fric["b_slow"] - es * out["stribeck"]
    elif fric.get("b_slow") is not None:
        k = fric["b_slow"] / b_at(fr_shape, fric["w_slow"])
        out["base"], out["stribeck"] = fr_shape["base"] * k, fr_shape["stribeck"] * k
    if fric.get("c_slow") is not None:
        es = float(stribeck(fric["w_slow"], ws, al))
        k = fric["c_slow"] / (fr_shape["c0"] + fr_shape["cs"] * es)
        out["c0"], out["cs"] = fr_shape["c0"] * k, fr_shape["cs"] * k
    return out


# ------------------------------------------------------------ 3. 스톨
def fit_hold(data: dict, fr: dict) -> dict:
    runs = [r for r in data["runs"] if r.get("tau_lift") is not None and not r.get("too_light")]
    if not runs:
        return {"too_light": any(r.get("too_light") for r in data["runs"])}
    tau = float(np.median([r["tau_lift"] for r in runs]))
    V = float(np.median([r["volts"] for r in runs]))
    stall = (tau + b_at(fr, 0.0)) / (1 - c_at(fr, 0.0))
    hold = stall * (1 + c_at(fr, 0.0)) + b_at(fr, 0.0)
    cur = float(np.median([r["current"] for r in runs]))
    load = float(np.median([r["load"] for r in runs]))
    return {"tau_lift": tau, "volts": V, "stall_V": stall, "kt_R": stall / V, "hold_back": hold, "current_reg": cur, "load_reg": load,
            "phi_deg": float(np.median([r["phi_deg"] for r in runs]))}


# ------------------------------------------------------------ 4. 무부하 속도
def noload_speed(run: dict) -> float | None:
    """한 번 지나가기: 위치가 이동 거리의 40~85%에 있을 때의 기울기(rad/s, 크기)."""
    t = np.array([s[0] for s in run["samples"]])
    p = np.array([s[1] for s in run["samples"]], float)
    a, b = run["p_from"], run["p_to"]
    x = (p - a) / (b - a)
    k = (x >= 0.4) & (x <= 0.85)
    if k.sum() < 4:
        return None
    return abs(np.polyfit(t[k], p[k], 1)[0]) * RAD


def fit_speed(data: dict, fr: dict, kt_R: float) -> dict:
    pts = []
    for lv in data["levels"]:
        ws = [noload_speed(r) for r in lv["runs"]]
        ws = [w for w in ws if w]
        if not ws:
            continue
        w = float(np.mean(ws))
        V = lv["volts_reg"] if lv.get("volts_reg") else lv["volts_set"]
        tau = b_at(fr, w) / (1 - c_at(fr, w))
        pts.append({"volts": V, "volts_set": lv["volts_set"], "w": w, "ke": (V - tau / kt_R) / w, "speed_reg_unit": lv.get("speed_unit")})
    if not pts:
        return {}
    ke = float(np.mean([p["ke"] for p in pts]))
    slope = None
    if len(pts) >= 2:
        slope = 1.0 / np.polyfit([p["volts"] for p in pts], [p["w"] for p in pts], 1)[0]
    return {"points": pts, "ke": ke, "ke_slope": None if slope is None else float(slope)}


# ------------------------------------------------------------ 6. 계단 응답
def fit_step(data: dict, *, A, fr, kd, kt_R, ke, L) -> dict:
    """P마다 kp와 공통 관성 J를 격자로 찾는다(시뮬과 기록의 위치 차 제곱 평균이 가장 작은 것)."""
    kt = kt_R * A["R"]
    traces = data["traces"]
    Ps = sorted({tr["p"] for tr in traces})
    V = float(np.median([tr["volts"] for tr in traces]))

    def cost_grid(Jg, kpg_by_p):
        tot = np.zeros(Jg.shape[0])
        best_kp = {}
        for P in Ps:
            kpg = kpg_by_p[P]
            KP, JJ = np.meshgrid(kpg, Jg)                   # (nJ, nkp)
            c = np.zeros(KP.shape)
            for tr in (x for x in traces if x["p"] == P):
                t = np.array([s[0] for s in tr["samples"]]) - tr["t_cmd"]
                y = np.array([s[1] for s in tr["samples"]], float) * RAD
                ts, q = sim_batch(KP, JJ, kd=kd, fr=fr, V=tr["volts"], kt=kt, R=A["R"], ke=ke, limit=A["torque_limit"], lag=L,
                                  q0=tr["p_start"] * RAD, goal_old=tr["goal_old"] * RAD, goal_new=tr["goal_new"] * RAD, t_end=float(t.max()) + DT)
                idx = np.clip(np.searchsorted(ts, t), 0, len(ts) - 1)
                c += np.mean((q[..., idx] - y) ** 2, axis=-1)
            k = np.argmin(c, axis=1)
            tot += c[np.arange(len(Jg)), k]
            best_kp[P] = kpg[k]
        return tot, best_kp

    J0 = A["armature"]
    Jg = J0 * np.geomspace(0.3, 3.0, 25)
    kpg = {P: A["kp"].get(P, P * A["kp"][5] / 5) * V / A["volts"] * np.geomspace(0.3, 3.0, 31) for P in Ps}
    tot, bk = cost_grid(Jg, kpg)
    for _ in range(2):                                       # 좁혀서 다시
        i = int(np.argmin(tot))
        Jc = Jg[i]
        Jg = Jc * np.geomspace(0.85, 1.18, 13)
        kpg = {P: bk[P][i] * np.geomspace(0.85, 1.18, 15) for P in Ps}
        tot, bk = cost_grid(Jg, kpg)
    i = int(np.argmin(tot))
    res = {"J": float(Jg[i]), "rms_deg": math.degrees(math.sqrt(tot[i] / max(1, len(traces)))), "volts": V, "kp": {}}
    for P in Ps:
        res["kp"][P] = float(bk[P][i])
    res["t63_ms"] = {P: float(np.median([t63(tr) for tr in traces if tr["p"] == P and t63(tr) is not None] or [np.nan])) for P in Ps}
    res["overshoot_pct"] = {P: float(np.median([overshoot(tr) for tr in traces if tr["p"] == P])) for P in Ps}
    return res


def t63(tr) -> float | None:
    d = tr["goal_new"] - tr["p_start"]
    for t, p in tr["samples"]:
        if (p - tr["p_start"]) / d >= 0.632:
            return (t - tr["t_cmd"]) * 1e3
    return None


def overshoot(tr) -> float:
    d = tr["goal_new"] - tr["p_start"]
    return max(0.0, max((p - tr["p_start"]) / d for _, p in tr["samples"]) - 1.0) * 100


def model_step_metrics(A, P, traces, L) -> dict:
    """학습 모델로 기록과 같은 계단(같은 시작 자리 · 목표 · 표본 시각)을 흉내 → 63% 시간 · 넘침(가운데 값)."""
    fr = friction_from_A(A)
    t63s, ovs = [], []
    kp = None
    for tr in (x for x in traces if x["p"] == P):
        kp = A["kp"].get(P, P * A["kp"][5] / 5) * tr["volts"] / A["volts"]
        t = np.array([s[0] for s in tr["samples"]]) - tr["t_cmd"]
        ts, q = sim_batch(np.array([kp]), np.array([A["armature"]]), kd=A["kd"], fr=fr, V=tr["volts"], kt=A["kt"], R=A["R"], ke=A["ke"],
                          limit=A["torque_limit"], lag=L, q0=tr["p_start"] * RAD, goal_old=tr["goal_old"] * RAD, goal_new=tr["goal_new"] * RAD,
                          t_end=float(t.max()) + DT)
        idx = np.clip(np.searchsorted(ts, t), 0, len(ts) - 1)
        sim = dict(tr, samples=[(tr["t_cmd"] + tt, qq / RAD) for tt, qq in zip(t, q[0, idx])])
        x = t63(sim)
        if x is not None:
            t63s.append(x)
        ovs.append(overshoot(sim))
    return {"t63_ms": float(np.median(t63s)) if t63s else None, "overshoot_pct": float(np.median(ovs)) if ovs else None, "kp": kp}


# ------------------------------------------------------------ 7. 온도
def fit_heat(data: dict) -> dict:
    t = np.array([s["t"] for s in data["samples"]], float)
    T = np.array([s["temp"] for s in data["samples"]], float)
    if len(t) < 6:
        return {}
    t = t - t[0]
    best = None
    for tau in np.geomspace(20, 5000, 200):
        X = np.column_stack([np.ones_like(t), np.exp(-t / tau)])
        sol, *_ = np.linalg.lstsq(X, T, rcond=None)
        r = float(np.mean((X @ sol - T) ** 2))
        if best is None or r < best[0]:
            best = (r, tau, sol)
    _, tau, (Tinf, k) = best
    I = float(np.median([abs(s["current"]) for s in data["samples"]])) * data.get("current_ma", 6.5) * 1e-3
    Pw = I * I * data.get("R", 4.91)
    rise = Tinf - data["ambient_c"]
    lim = data.get("limit_c", 60.0)
    t_lim = None
    T0 = Tinf + k
    if Tinf > lim > T0:
        t_lim = -tau * math.log((Tinf - lim) / (Tinf - T0))
    return {"T_inf": float(Tinf), "tau_s": float(tau), "rise": float(rise), "current_a": I, "power_w": Pw,
            "R_th": float(rise / Pw) if Pw > 0 else None, "t_to_limit_s": t_lim, "max_temp": float(T.max())}


# ------------------------------------------------------------ 모두
def analyse(R: dict) -> dict:
    """R = {'latency': json, 'friction': json, 'hold': json, 'speed': json, 'step': json, 'heat': json}(없는 것은 None) → 값 + 출처."""
    A = assumed()
    out = {"A": A, "src": {}}
    if R.get("latency"):
        out["latency"] = latency(R["latency"])
    L_ms = (out.get("latency") or {}).get("lag_ms")
    if L_ms is None:
        L_ms = 5.0
        out["src"]["lag"] = "가정 5 ms(latency 시험 없음)"
    L = L_ms * 1e-3
    fr_shape = friction_from_A(A)
    fr = dict(fr_shape)
    kt_R, ke = A["kt"] / A["R"], A["ke"]
    kd = A["kd"]
    for _ in range(4):
        if R.get("friction"):
            fric = fit_friction(R["friction"], L, kd, fr_shape)
            out["friction"] = fric
            fr = split_friction(fric, fr_shape)
        if R.get("hold"):
            h = fit_hold(R["hold"], fr)
            out["hold"] = h
            if h.get("kt_R"):
                kt_R = h["kt_R"]
        if R.get("speed"):
            s = fit_speed(R["speed"], fr, kt_R)
            out["speed"] = s
            if s.get("ke"):
                ke = s["ke"]
        kd = kt_R * ke
    out.update(fr=fr, kt_R=kt_R, ke=ke, kd=kd, L=L)
    if R.get("step"):
        out["step"] = fit_step(R["step"], A=A, fr=fr, kd=kd, kt_R=kt_R, ke=ke, L=L)
    if R.get("heat"):
        out["heat"] = fit_heat(R["heat"])
    return out


# ------------------------------------------------------------ 판정
def verdicts(X: dict) -> list:
    """값마다 [이름, 가정, 측정, 학습 범위, 판정]."""
    A = X["A"]
    V0 = A["volts"]
    vr = A["volts_range"]
    rows = []

    def row(name, assumed_v, measured, lo, hi, unit="", fix=""):
        if measured is None:
            rows.append([name, assumed_v, None, f"{lo:.4g}~{hi:.4g}{unit}", "잼 없음"])
            return
        ok = lo <= measured <= hi
        rows.append([name, assumed_v, measured, f"{lo:.4g}~{hi:.4g}{unit}", "안" if ok else ("밖 — " + (fix or "다시 학습"))])

    kt_R = X["kt_R"] if X.get("hold", {}).get("kt_R") else None
    st74 = None if kt_R is None else kt_R * V0
    st_A = stall_at(A, V0)
    row("스톨 토크 @7.4 V(N·m)", st_A, st74, st_A * vr[0] / V0, st_A * vr[1] / V0, fix="다시 학습(스톨 · 전압 범위)")
    ke = X["ke"] if X.get("speed", {}).get("ke") else None
    w_A = V0 / A["ke"]
    row("무부하 속도 V/ke @7.4 V(rad/s)", w_A, None if ke is None else V0 / ke, w_A * vr[0] / V0, w_A * vr[1] / V0, fix="다시 학습(ke)")
    st = X.get("step") or {}
    Vs = st.get("volts", V0)
    for P in (5, 16):
        kp = st.get("kp", {}).get(P)
        kpA = A["kp"][P]
        m = None if kp is None else kp * V0 / Vs
        Pfix = None if m is None else P * kpA / m
        row(f"위치 제어 세기 P {P} @7.4 V(N·m/rad)", kpA, m, kpA * vr[0] / V0, kpA * vr[1] / V0,
            fix=f"펌웨어 P를 {Pfix:.1f}로(다시 학습 없이)" if Pfix else "")
    J = st.get("J")
    row("관성 armature(kg·m²)", A["armature"], J, A["armature"] * TRAIN_ARMATURE_SCALE[0], A["armature"] * TRAIN_ARMATURE_SCALE[1])
    fr, frA = X["fr"], friction_from_A(A)
    f = X.get("friction") or {}
    b0 = None if not f.get("b_slow") else fr["base"] + fr["stribeck"]
    row("멈춤 마찰 base + stribeck(N·m)", A["friction"], b0, A["friction"] * TRAIN_BASE_FRICTION_SCALE[0], A["friction"] * TRAIN_BASE_FRICTION_SCALE[1])
    bb = None if not f.get("b_fast") else fr["base"]
    row("빠를 때 마찰 base(N·m)", A["fr"]["base"], bb, A["fr"]["base"] * TRAIN_BASE_FRICTION_SCALE[0], A["fr"]["base"] * TRAIN_BASE_FRICTION_SCALE[1])
    cA = A["fr"]["load"] + A["fr"]["load_stribeck"]
    c = None if f.get("c_slow") is None else fr["c0"] + fr["cs"]
    row("부하 비례 마찰(멈춤, 배율 포함)", cA * sum(A["load_scale"]) / 2, c, cA * A["load_scale"][0], cA * A["load_scale"][1])
    lat = (X.get("latency") or {}).get("lag_ms")
    tot = None if lat is None else lat + FW_READ_TO_WRITE_MS
    row(f"명령 지연: 서보 + 펌웨어 {FW_READ_TO_WRITE_MS:.0f} ms(ms)", f"{A['lag_ms'][0]}~{A['lag_ms'][1]}", tot, A["lag_ms"][0], A["lag_ms"][1],
        fix="35 ms 넘음 — 펌웨어 주기를 줄이거나 다시 학습")
    return rows


def proposal(X: dict) -> dict:
    """stage_e.yaml에 넣을 블록(같은 열쇠). 잰 값만 바꾸고 나머지는 그대로."""
    A = X["A"]
    S = {"R": A["R"], "kt": A["kt"], "ke": A["ke"], "torque_limit": A["torque_limit"], "armature": A["armature"], "friction": A["friction"]}
    F = dict(A["fr"])
    note = {}
    s_mid = sum(A["load_scale"]) / 2
    if X.get("hold", {}).get("kt_R"):
        S["kt"] = round(X["kt_R"] * A["R"], 4)
        S["torque_limit"] = round(X["kt_R"] * A["volts"], 4)
        note["kt"] = "R은 그대로(전류 눈금을 모른다) — kt/R만 잰 것"
    if X.get("speed", {}).get("ke"):
        S["ke"] = round(X["ke"], 4)
    if (X.get("step") or {}).get("J"):
        S["armature"] = round(X["step"]["J"], 6)
    f = X.get("friction") or {}
    if f.get("b_slow") is not None:
        fr = X["fr"]
        F["base"], F["stribeck"] = round(fr["base"], 4), round(fr["stribeck"], 4)
        S["friction"] = round(fr["base"] + fr["stribeck"], 4)
        if f.get("c_slow") is not None:
            F["load"], F["load_stribeck"] = round(fr["c0"] / s_mid, 4), round(fr["cs"] / s_mid, 4)
            note["load"] = f"잰 값 ÷ {s_mid:.2f}(학습 배율 범위의 가운데) — 그대로 load_scale {A['load_scale']}로 흔든다. load : load_stribeck 비는 학습 모델 것"
    out = {"servos": {"HD1910_bam": S}, "servo_model": {"friction": F}, "note": note}
    lat = (X.get("latency") or {}).get("lag_ms")
    if lat is not None:
        tot = lat + FW_READ_TO_WRITE_MS
        if not (A["lag_ms"][0] <= tot <= A["lag_ms"][1]):
            lo = max(1, int(math.floor(min(tot, A["lag_ms"][0]) / 5)))
            hi = int(math.ceil(max(tot, A["lag_ms"][1]) / 5))
            out["control"] = {"lag_steps": [lo, hi]}
    st = X.get("step") or {}
    if st.get("kp", {}).get(5):
        kp74 = st["kp"][5] * A["volts"] / st["volts"]
        out["firmware"] = {"kp_per_p": round(kp74 / 5, 4), "leg_p_for_trained_stiffness": round(A["kp"][5] / (kp74 / 5), 1),
                           "arm_neck_p_for_trained_stiffness": round(A["kp"][16] / (kp74 / 5), 1)}
    return out
