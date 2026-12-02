"""단계 3.6 다시 확인(사용자 답 2026-11-12 — docs/DECISIONS.md) — 5-1 보고서 맨 앞 요약의 근거.

    python -m sim.stage3.recheck36 reflex       # 넘어짐 머리 반사(약 3분, 10프로세스)
    python -m sim.stage3.recheck36 head         # 고개 동작 한계(neck.gaze): 목 토크 비·폰 앞 방향 관성력 × 3 (약 1분)
    python -m sim.stage3.recheck36 squat        # 쪼그려 앉기: 감시가 막는 명령 0인 가장 깊은 자세 찾기(약 2분)
    python -m sim.stage3.recheck36 squat-gate   # params poses.squat로 쪼그려 앉기 게이트(6안 이름값 + R3 무작위, 약 3분)
    python -m sim.stage3.recheck36 sit          # 가장 깊이 앉기(몸통 똑바로·발바닥 수평·무게중심 발 안, 감시 기준, 약 1분)
    python -m sim.stage3.recheck36 shutdown     # 끄기 자세(safety.shutdown_pose)에서 토크 끄고 그대로·앞·뒤·왼·오른 밀기(약 1분)
    python -m sim.stage3.recheck36 summary      # → out/reports/stage36_recheck.md, docs/reports/stage5_1/recheck_reflex.png

결과는 out/reports/stage36_recheck.json에 부분마다 키로 쌓는다.

넘어짐 머리 반사(답 1, params safety.fall): (가) 정면 근처(|팬| < center_deg)에서 앞으로 넘어질 때 돌릴 쪽 — 위로 가는 옆(up_side)·
왼쪽 고정·오른쪽 고정·3.6 규칙(팬 부호, 0이면 왼쪽) × 반사 속도 두 가지(servo_max = 판정 순간 계단 목표, gaze = neck.gaze 사다리꼴)를
정면 근처 경우 center_n번으로 비교해 고른다. (나) 고른 규칙으로 3.6과 같은 40번(앞·뒤·왼·오른 10번씩)을 두 속도와 반사 없이.
(다) 다른 씨앗으로 방향마다 extra_n번(두 속도, 참고). 고르는 순서: 화면이 먼저 닿음 0 → 화면이 닿음(나중이라도) 적게 → 폰이 처음 닿을
때 화면이 바닥을 보는 정도(화면 법선 아래 성분)의 최댓값 작게 → 폰이 바닥에 닿음 적게 → 앞 순서(up_side·servo_max).
땅에 닿는 순간(발 밖의 몸이 처음 바닥에 닿을 때)·폰이 처음 닿을 때의 팬·틸트와 반사가 간 비율(판정 때 각 → 목표), 판정부터 처음
닿기까지 폰 하중 최대(가운데 당김·젖힘 중 큰 것)를 적는다. 반사를 서보 최대로 두면 목 순간 비·폰 당김 기준은 이 동작에 적용하지
않는다(사용자 답 1) — 하중은 참고로만.
"""
from __future__ import annotations

import argparse
import json
import math
import time
import multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor as _PPE

import numpy as np

from cad import ROOT
from cad.params import load
from sim.stage3 import head36 as h36
from sim.stage3.gate import _clean, _Override

OUT = ROOT / "out" / "reports" / "stage36_recheck.json"
MD = ROOT / "out" / "reports" / "stage36_recheck.md"
FIG = ROOT / "docs" / "reports" / "stage5_1" / "recheck_reflex.png"
SPEEDS = ("servo_max", "gaze")
CENTER_RULES = ("pan_sign", "up_side", "left", "right")
OPTIONS = ("R3", "R0", "R4", "C2", "R1", "R2")


def ProcessPoolExecutor(jobs, **kw):
    """spawn 일꾼: 부모가 CAD(OCP) 스레드를 띄운 뒤 fork하면 일꾼이 멈춘다(영상 첫 판·쪼그려 앉기 찾기 첫 판)."""
    return _PPE(jobs, mp_context=mp.get_context("spawn"), **kw)


_M_CACHE: dict = {}


def _cache_stage2_model():
    """일꾼마다 단계 2 부품 모델(CAD로 만듦, 수십 초)을 한 번만 — sc.squat이 부를 때마다 다시 만들지 않게."""
    from sim.scripts import static_torque as stq
    if "orig" in _M_CACHE:
        return
    orig = stq.stage2_model

    def cached(P):
        if "M" not in _M_CACHE:
            _M_CACHE["M"] = orig(P)
        return _M_CACHE["M"]
    _M_CACHE["orig"] = orig
    stq.stage2_model = cached


def _init_squat_worker():
    from sim.stage3 import gate34 as g34
    g34._init_worker()
    _cache_stage2_model()


PUSHES = {"none": (0.0, 0.0), "front": (0.3, 0.0), "back": (-0.3, 0.0), "left": (0.0, 0.3), "right": (0.0, -0.3)}


def _load_out() -> dict:
    return json.loads(OUT.read_text(encoding="utf-8")) if OUT.exists() else {}


def _save(key, val):
    out = _load_out()
    out[key] = _clean(val)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")


# ================================================================ 넘어짐 머리 반사
def center_cases(P, zero=False):
    """정면 근처 앞으로 넘어짐: zero가 아니면 |팬| < center_deg·틸트 범위 안 무작위(center_n번), zero면 팬 0·틸트 0(zero_n번 — 단계 5
    실물 시험의 기본 고개 자세). 미는 방향 ±spread, 충격량은 앞·뒤 값."""
    f, rc = P.stage3.head36.fall, P.stage3.head36.recheck
    rng = np.random.default_rng(int(rc.zero_seed if zero else rc.center_seed))
    cd = float(P.safety.fall.center_deg)
    lo, hi = P.joint_ranges.neck_tilt
    out = []
    for i in range(int(rc.zero_n if zero else rc.center_n)):
        ang = float(f.dirs.front) + float(rng.uniform(-f.spread_deg, f.spread_deg))
        imp = float(rng.uniform(*f.impulse_ns))
        pan, tilt = (0.0, 0.0) if zero else (float(rng.uniform(-cd, cd)), float(rng.uniform(lo, hi)))
        out.append({"dir": "front", "i": i, "angle_deg": ang, "impulse_ns": imp, "pan": pan, "tilt": tilt})
    return out


def _fall_job(args):
    tag, case, reflex, kw = args
    P = load()
    r, _ = h36.fall_run(P, case, reflex, **kw)
    return tag, r


def _frac(q_det, q_hit, goal):
    """반사가 간 비율: 반사 시작 때 각 → 목표 중 닿는 순간까지 간 몫(목표가 시작 때 각과 1° 안이면 1)."""
    if goal is None or abs(goal - q_det) < 1.0:
        return 1.0
    return (q_hit - q_det) / (goal - q_det)


def _dist(v):
    v = [x for x in v if x is not None]
    if not v:
        return None
    return {"min": round(float(np.min(v)), 2), "median": round(float(np.median(v)), 2), "max": round(float(np.max(v)), 2)}


def stats(rows) -> dict:
    t = h36.fall_table(rows)
    out = dict(t["total"])
    out["by_dir"] = t["by_dir"]
    sd = [r["at_phone_contact"]["screen_down"] for r in rows if r.get("at_phone_contact")]
    out["screen_down_at_phone_max"] = round(max(sd), 3) if sd else None
    out["pre_impact_n_max"] = round(max([r["phone_pre_impact_n"] for r in rows if r["fell"]] or [0.0]), 2)
    out["bad"] = [{"dir": r["case"]["dir"], "i": r["case"]["i"], "pan": round(r["case"]["pan"], 1), "tilt": round(r["case"]["tilt"], 1),
                   "impulse_ns": round(r["case"]["impulse_ns"], 2), "screen_first": r["screen_first"], "at_phone": r["at_phone_contact"]}
                  for r in rows if r["screen_first"] or any(f_ == "screen" for _, f_ in r["phone_hits"])]
    hit = {}
    for r in rows:
        a = r.get("at_first_contact")
        if not a or not r["fell"]:
            continue
        g, q0 = r.get("reflex_goal") or {}, r.get("neck_at_reflex") or r.get("neck_at_detect") or {}
        d = hit.setdefault(r["case"]["dir"], {"t": [], "pan": [], "tilt": [], "frac_pan": [], "frac_tilt": [], "screen_down": [],
                                              "phone_t": [], "phone_pan": [], "phone_tilt": [], "body": {}})
        d["t"].append(a["t"])
        d["pan"].append(a["pan"])
        d["tilt"].append(a["tilt"])
        d["screen_down"].append(a["screen_down"])
        d["body"][a["body"]] = d["body"].get(a["body"], 0) + 1
        ph = r.get("at_phone_contact")
        if ph:
            d["phone_t"].append(ph["t"])
            d["phone_pan"].append(ph["pan"])
            d["phone_tilt"].append(ph["tilt"])
        if g:
            d["frac_pan"].append(_frac(q0["pan"], a["pan"], g.get("neck_pan")))
            d["frac_tilt"].append(_frac(q0["tilt"], a["tilt"], g.get("neck_tilt")))
    out["at_first_contact"] = {k: {kk: (_dist(vv) if kk != "body" else vv) for kk, vv in v.items()} for k, v in hit.items()}
    return out


def _key(s_list, order):
    return (sum(s["screen_first"] for s in s_list), sum(s["screen_any"] for s in s_list),
            max((s["screen_down_at_phone_max"] if s["screen_down_at_phone_max"] is not None else -1.0) for s in s_list),
            sum(s["phone_touch"] for s in s_list), order)


def reflex(jobs=10, log=print):
    """(가) 정면 근처 규칙(서보 최대로 비교, 시선 한계는 pan_sign 한 줄) → (나) 40번 × (반사 없음·서보 최대·시선 한계) → (다) 다른 씨앗
    방향마다 extra_n번 × 두 속도 → 속도 고르기 → (라) 참고: 목 반사만 먼저 시작(head_detect_options) × 같은 경우들."""
    P = load()
    t0 = time.time()
    xml = h36.fall_xml(P)
    rc = P.stage3.head36.recheck
    C = {"rand": center_cases(P), "zero": center_cases(P, zero=True)}
    main = h36.fall_cases(P)
    extra = h36.fall_cases(P, n=int(rc.extra_n), seed=int(rc.extra_seed))
    J = [(("center", w, rule, "servo_max", None), c, True, {"xml": xml, "speed": "servo_max", "center_rule": rule})
         for w, cs in C.items() for rule in CENTER_RULES for c in cs]
    J += [(("center", w, "pan_sign", "gaze", None), c, True, {"xml": xml, "speed": "gaze", "center_rule": "pan_sign"})
          for w, cs in C.items() for c in cs]
    with ProcessPoolExecutor(jobs) as ex:
        res = list(ex.map(_fall_job, J, chunksize=2))
    sets = {}
    for tag, r in res:
        sets.setdefault(tag, []).append(r)
    center = {f"{w}/{rule}/{sp}": stats(sets[("center", w, rule, sp, None)]) for (_, w, rule, sp, _) in sets}
    rule = min(CENTER_RULES, key=lambda k: _key([center[f"{w}/{k}/servo_max"] for w in C], CENTER_RULES.index(k)))
    for k, s in center.items():
        log(f"[{time.time() - t0:4.0f}s] 정면 근처 {k:24s}: 화면 먼저 {s['screen_first']}/{s['n']}, 화면 닿음 {s['screen_any']}, "
            f"폰 닿음 {s['phone_touch']}, 폰 닿을 때 화면 아래 최대 {s['screen_down_at_phone_max']}")
    log(f"정면 근처 규칙 → {rule}")
    kw = {"xml": xml, "center_rule": rule}
    J = [(("main", "none", None), c, False, {"xml": xml}) for c in main]
    J += [(("main", sp, None), c, True, dict(kw, speed=sp)) for sp in SPEEDS for c in main]
    J += [(("extra", sp, None), c, True, dict(kw, speed=sp)) for sp in SPEEDS for c in extra]
    for hd in rc.head_detect_options:
        for w, cs in (("main", main), ("extra", extra), ("rand", C["rand"]), ("zero", C["zero"])):
            J += [((w, "servo_max", float(hd)), c, True, dict(kw, speed="servo_max", head_detect_deg=float(hd))) for c in cs]
    with ProcessPoolExecutor(jobs) as ex:
        res = list(ex.map(_fall_job, J, chunksize=2))
    sets = {}
    for tag, r in res:
        sets.setdefault(tag, []).append(r)
    st = {f"{w}/{sp}" + (f"/head{hd:g}" if hd else ""): stats(v) for (w, sp, hd), v in sets.items()}
    speed = min(SPEEDS, key=lambda sp: _key([st[f"main/{sp}"], st[f"extra/{sp}"]], SPEEDS.index(sp)))
    for k, s in st.items():
        log(f"[{time.time() - t0:4.0f}s] {k:24s}: 넘어짐 {s['fell']}/{s['n']}, 화면 먼저 {s['screen_first']}, 화면 닿음 {s['screen_any']}, "
            f"폰 닿음 {s['phone_touch']}, 화면 아래 최대 {s['screen_down_at_phone_max']}, 닿기 전 폰 하중 최대 {s['pre_impact_n_max']} N")
    log(f"반사 속도 → {speed}")
    out = {"center_deg": float(P.safety.fall.center_deg), "center_n": {w: len(v) for w, v in C.items()}, "center": center,
           "center_rule": rule, "sets": st, "speed": speed, "rows_main": sets[("main", speed, None)],
           "extra_n": int(rc.extra_n), "extra_seed": int(rc.extra_seed), "head_detect_options": list(rc.head_detect_options),
           "gaze": dict(P.neck.gaze), "detect_deg": float(P.safety.fall.detect_deg), "body_pwm": float(P.safety.fall.body_pwm)}
    _save("reflex", out)
    return out


def reflex_verify(jobs=10, log=print):
    """params safety.fall 그대로(정한 정면 근처 규칙·속도)로 3.6과 같은 40번 — 5-1 앞 요약의 '확인' 줄."""
    P = load()
    xml = h36.fall_xml(P)
    cases = h36.fall_cases(P)
    jobs_ = [("rule", c, True, {"xml": xml}) for c in cases]
    with ProcessPoolExecutor(jobs) as ex:
        rows = [r for _, r in ex.map(_fall_job, jobs_, chunksize=2)]
    s = stats(rows)
    log(f"params 그대로(center_rule {P.safety.fall.center_rule}, speed {P.safety.fall.speed}): 넘어짐 {s['fell']}/{s['n']}, "
        f"화면 먼저 {s['screen_first']}, 화면 닿음 {s['screen_any']}, 폰 닿음 {s['phone_touch']}")
    out = {"center_rule": str(P.safety.fall.center_rule), "speed": str(P.safety.fall.speed), "stats": s, "rows": rows,
           "pass": bool(s["screen_first"] == 0 and s["fell"] == s["n"])}
    _save("reflex_verify", out)
    return out


# ================================================================ 고개 동작 한계(답 2)
def head(jobs=10, log=print):
    P = load()
    motions = list(P.stage3.head36.motions)
    walks = [(s, False) for s in P.stage3.head36.walks] + [("fwd_10", True)]
    with ProcessPoolExecutor(jobs) as ex:
        hm = dict(ex.map(h36._head_job, [(m, True) for m in motions]))
        wk = dict(ex.map(h36._walk_job, walks))
    rows, worst_phone = [], (0.0, "")
    for kind, d in (("고개", hm), ("걷기", wk)):
        for name, v in d.items():
            if not v.get("neck"):
                continue
            row = {"what": kind, "name": name, "ok": v.get("ok", True), "kind": v.get("kind", "continuous")}
            for j in ("neck_pan", "neck_tilt"):
                n = v["neck"][j]
                rms = n.get("rms60", n["rms"]) if row["kind"] == "short" else n["rms"]
                row[j] = {"peak": n["peak"], "peak_lim": n["peak_lim"], "peak_ratio": round(n["peak"] / n["peak_lim"], 3),
                          "rms": rms, "rms_lim": n["rms_lim"], "rms_ratio": round(rms / n["rms_lim"], 3)}
            ph = (v.get("phone") or {}).get("worst_n")
            row["phone_n"] = ph
            if ph is not None and ph > worst_phone[0]:
                worst_phone = (ph, f"{kind} {name}")
            rows.append(row)
    neck_peak = max(max(r[j]["peak_ratio"] for j in ("neck_pan", "neck_tilt")) for r in rows)
    neck_rms = max(max(r[j]["rms_ratio"] for j in ("neck_pan", "neck_tilt")) for r in rows)
    lim = float(P.head.pull_off_min_n)
    out = {"gaze": dict(P.neck.gaze), "rows": rows, "neck_peak_ratio_max": neck_peak, "neck_rms_ratio_max": neck_rms,
           "phone_worst_n": worst_phone[0], "phone_where": worst_phone[1], "phone_x3": round(3 * worst_phone[0], 2),
           "pull_off_min_n": lim, "pass": bool(neck_peak < 1.0 and neck_rms <= 1.0 and 3 * worst_phone[0] < lim and all(r["ok"] for r in rows))}
    log(f"목 순간 비 최대 {neck_peak:.3f}, RMS 비 최대 {neck_rms:.3f}, 폰 최대 {worst_phone[0]:.2f} N({worst_phone[1]}) × 3 = "
        f"{3 * worst_phone[0]:.2f} N < {lim:g}: {out['pass']}")
    _save("head", out)
    return out


# ================================================================ 쪼그려 앉기(답 4)
def _monitor_sim_class():
    from sim.collision.monitor import FastMonitor
    from sim.stage3 import servo as sv
    mon = FastMonitor()

    class MonSim(sv.Sim):
        """명령마다 자기 충돌 감시(펌웨어와 같은 판정)를 돌려 막는 명령을 센다(넘어진 뒤는 세지 않음)."""

        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            self.blocked, self.commands, self.first_block = 0, 0, None
            self.base_z_min = math.inf

        def command(self, angles_deg):
            if not self.fallen():
                rg = mon.ranges
                full = {j: math.degrees(v) for j, v in zip(self.joints, self.target)}
                full.update(angles_deg)
                cl = {j: min(max(v, rg[j][0]), rg[j][1]) if j in rg else v for j, v in full.items()}
                self.commands += 1
                if mon.check_fast(cl):
                    self.blocked += 1
                    if self.first_block is None:
                        self.first_block = {"t": round(float(self.d.time), 2),
                                            **{j: round(cl[j], 1) for j in ("l_hip_pitch", "l_knee", "l_ankle_pitch")}}
            return super().command(angles_deg)

        def step_policy(self, record=True):
            out = super().step_policy(record)
            self.base_z_min = min(self.base_z_min, float(self.d.qpos[2]))
            return out
    return MonSim


def _squat_mon(args):
    """쪼그려 앉기 한 번(감시 세기): (무릎, 발목, 무작위 벌 또는 None)."""
    knee, ankle, rand = args
    from sim.stage3 import gate31 as g31
    from sim.stage3 import gate34 as g34
    from sim.stage3 import scenarios as sc
    P = load()
    _cache_stage2_model()
    opt = g31.resolve(P, "R3")
    kw = {"volts": float(P.actuation.judge_voltage), "kinds": opt["kinds"], "gear": opt["gear"]}
    orig = sc.Sim
    sc.Sim = _monitor_sim_class()
    try:
        with _Override(P.poses.squat, {"knee": float(knee), "ankle_pitch": float(ankle)}):
            sim, ok = sc.squat(P, opt["variant"], rand=g34._case(rand), sim_kw=kw)
    finally:
        sc.Sim = orig
    return {"knee": knee, "ankle_pitch": ankle, "ok": bool(ok), "blocked": int(sim.blocked), "commands": int(sim.commands),
            "first_block": sim.first_block, "base_z_min_mm": round(sim.base_z_min * 1000, 1)}


def _squat_static(P, M, knee, ankle):
    from sim.scripts import static_torque as stq
    with _Override(P.poses.squat, {"knee": float(knee), "ankle_pitch": float(ankle)}):
        angles, beta, _, _ = stq.solve_pose(M, P, "squat")
    h = float(M.d.xpos[M.base][2]) * 1000                    # 고관절 피치 축 가운데 높이(발바닥 z = 0)
    return angles, float(beta), h


def squat(jobs=10, log=print):
    from sim.collision.monitor import Monitor
    from sim.scripts import static_torque as stq
    from sim.stage3 import scenarios as sc
    P = load()
    M = stq.stage2_model(P)
    mon = Monitor()
    g = P.stage3.squat_search
    st = sc.stand_pose(P)
    cands = []
    for knee in np.arange(g.knee[0], g.knee[1] + 1e-9, g.step):
        for ank in np.arange(g.ankle_pitch[0], g.ankle_pitch[1] + 1e-9, g.step):
            try:
                angles, beta, h = _squat_static(P, M, float(knee), float(ank))
            except RuntimeError:                                  # 고관절 범위 안에서 무게중심을 발 위에 둘 수 없음
                cands.append({"knee": float(knee), "ankle_pitch": float(ank), "balance": False, "static_blocked": True})
                continue
            full = dict(st, **angles)
            slack = 0
            for dh in (-g.slack_deg, 0.0, g.slack_deg):
                for da in (-g.slack_deg, 0.0, g.slack_deg):
                    q = dict(full)
                    for s in ("l", "r"):
                        q[f"{s}_hip_pitch"] += dh
                        q[f"{s}_ankle_pitch"] += da
                    slack += bool(mon.check(q))
            cands.append({"knee": float(knee), "ankle_pitch": float(ank), "hip_pitch": round(angles["r_hip_pitch"], 2),
                          "lean_deg": round(beta, 2), "height_mm": round(h, 1), "balance": True, "static_blocked": bool(mon.check(full)),
                          "slack_blocked": slack})
    todo = [c for c in cands if not c["static_blocked"]]
    log(f"자세 {len(cands)}개 중 감시가 막지 않는 것 {len(todo)}개 → 시뮬")
    with ProcessPoolExecutor(jobs) as ex:
        sims = list(ex.map(_squat_mon, [(c["knee"], c["ankle_pitch"], None) for c in todo]))
    for c, r in zip(todo, sims):
        c.update({"sim_ok": r["ok"], "blocked": r["blocked"], "commands": r["commands"], "first_block": r["first_block"],
                  "base_z_min_mm": r["base_z_min_mm"]})
    good = [c for c in todo if c["sim_ok"] and c["blocked"] == 0]
    best = min(good, key=lambda c: (c["height_mm"], -c["knee"])) if good else None
    old = _squat_mon((float(g.old[0]), float(g.old[1]), None))
    log(f"지금 자세(무릎 {g.old[0]}, 발목 {g.old[1]}): 막힘 {old['blocked']}/{old['commands']}")
    log(f"가장 깊은 막히지 않는 자세: {best}")
    out = {"grid": {k: (list(v) if not isinstance(v, (int, float)) else v) for k, v in dict(g).items()}, "candidates": cands,
           "best": best, "old": old}
    _save("squat", out)
    return out


def squat_gate(jobs=10, log=print):
    """params poses.squat(정한 자세)로 쪼그려 앉기 게이트: 6안 이름값(짧은 동작 — 순간 < 80%, 1분 창 RMS) + R3 무작위 n벌
    (관절별 90% 비, 감시가 막는 명령)."""
    from sim.stage3 import gate32 as g32
    from sim.stage3 import gate34 as g34
    from sim.stage3.gate import random_cases
    P = load()
    V = float(P.actuation.judge_voltage)
    W = float(P.stage3.motions32.short_window_s)
    t0 = time.time()
    with ProcessPoolExecutor(jobs, initializer=_init_squat_worker) as ex:
        res = list(ex.map(g32._static32, [(o, n, V, None, None) for o in OPTIONS for n in ("stand", "squat")]))
    by = {(o, n): r for o, n, _, _, r in res}
    nominal = {}
    for o in OPTIONS:
        sq, stand = by[(o, "squat")], by[(o, "stand")]
        if sq["ok"]:
            g32.short_judge(sq, stand if stand["ok"] else None, W)
        js = sq["joints"]
        j = max(js, key=lambda k: max(js[k]["peak"] / js[k]["peak_lim"], js[k].get("rms60", js[k]["rms"]) / js[k]["rms_lim"]))
        nominal[o] = {"ok": sq["ok"], "worst": sq.get("worst"), "joint": j, "peak_ratio": round(js[j]["peak"] / js[j]["peak_lim"], 3),
                      "rms60_ratio": round(js[j].get("rms60", js[j]["rms"]) / js[j]["rms_lim"], 3),
                      "pass": bool(sq["ok"] and all(v["pass"] for v in js.values()))}
        log(f"[{time.time() - t0:4.0f}s] {o}: {nominal[o]}")
    n = int(P.stage3.random.n)
    cases = random_cases(P, n, P.stage3.random.seed)
    tmm = float(P.stage3.com_x_est.target_mm)
    sj = [(tmm, "R3", "R3", nm, -1, None, {}) for nm in ("stand", "squat")]
    sj += [(tmm, "R3", "R3", nm, i, c, {}) for nm in ("stand", "squat") for i, c in enumerate(cases)]
    with ProcessPoolExecutor(jobs, initializer=_init_squat_worker) as ex:
        rr = list(ex.map(g34._static, sj, chunksize=2))
        mon = list(ex.map(_squat_mon, [(float(P.poses.squat.knee), float(P.poses.squat.ankle_pitch), c) for c in cases], chunksize=2))
    d = {}
    for _, _, nm, idx, r in rr:
        d.setdefault(nm, {})[idx] = r
    for i in [-1] + list(range(n)):
        if d["squat"][i]["ok"]:
            g32.short_judge(d["squat"][i], d["stand"][i] if d["stand"][i]["ok"] else None, W)
    rows = [d["squat"][i] for i in range(n)]
    summ = g34.summarize_set(d["squat"].get(-1), rows, True)
    blocked = [m["blocked"] for m in mon]
    out = {"pose": {"knee": float(P.poses.squat.knee), "ankle_pitch": float(P.poses.squat.ankle_pitch)}, "nominal": nominal,
           "random_r3": {**summ, "worst_driver": g34.worst_driver(rows, True), "survived": sum(r["ok"] for r in rows), "n": n,
                         "monitor_blocked_cases": sum(b > 0 for b in blocked), "monitor_blocked_max": max(blocked)},
           "pass": bool(nominal["R3"]["pass"])}
    log(f"[{time.time() - t0:4.0f}s] R3 무작위 {n}벌: 버팀 {out['random_r3']['survived']}, 감시가 막은 벌 {out['random_r3']['monitor_blocked_cases']}")
    _save("squat_gate", out)
    return out


# ================================================================ 가장 깊이 앉기(답 4)
def sit(log=print):
    """몸통 똑바로·발바닥 수평(발목 = −(고관절 + 무릎)), 두 다리 같게, 다른 관절 0(단계 2.1 빌드와 같은 가정). R3 단계 3 모델로
    무게중심(발 가운데에서 앞뒤 ±(발 길이/2 − squat_com_margin_mm) 안)과 고관절 피치 축 높이, 감시(obb.yaml)로 막는지.
    선 자세(영점)에서 그 자세까지 관절 공간 직선 21점도 감시로 본다."""
    import mujoco
    from sim.collision.monitor import Monitor
    from sim.stage3 import gate31 as g31
    P = load()
    mon = Monitor()
    m = mujoco.MjModel.from_xml_path(str(ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{g31.resolve(P, 'R3')['variant']}.xml"))
    d = mujoco.MjData(m)
    rg = P.joint_ranges
    from cad.parts.leg import support_x
    sx0, sx1 = support_x(P)                                  # 평평하게 디디는 구간(평발 = 발 길이, 굴림 발판 = 가운데 평평한 구간)
    half = (sx1 - sx0) / 2
    lim = half - float(P.collision_build.squat_com_margin_mm)
    foot, ankle, base = (m.body(n).id for n in ("l_foot", "l_ankle_link", "base_link"))
    sole = m.geom("l_foot__sole").id
    best, n_ok = None, 0
    for hip in np.arange(rg.l_hip_pitch[0], 0.0 + 1e-9, 1.0):
        for knee in np.arange(0.0, rg.l_knee[1] + 1e-9, 1.0):
            ank = -(hip + knee)
            if not (rg.l_ankle_pitch[0] <= ank <= rg.l_ankle_pitch[1]):
                continue
            pose = {f"{s}_{j}": float(v) for s in ("l", "r") for j, v in (("hip_pitch", hip), ("knee", knee), ("ankle_pitch", ank))}
            d.qpos[:] = m.qpos0
            for j, v in pose.items():
                d.qpos[m.jnt_qposadr[m.joint(j).id]] = math.radians(v)
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            R = d.geom_xmat[sole].reshape(3, 3)
            sole_z = float(d.geom_xpos[sole][2] - np.abs(R[2]) @ m.geom_size[sole])
            h = (float(d.xpos[base][2]) - sole_z) * 1000
            com_x = (float(d.subtree_com[base][0]) - float(d.xpos[ankle][0])) * 1000 - (sx0 + sx1) / 2
            if abs(com_x) > lim:
                continue
            if mon.check(pose):
                continue
            n_ok += 1
            if best is None or h < best["height_mm"] - 1e-9:
                best = {"hip_pitch": float(hip), "knee": float(knee), "ankle_pitch": float(ank), "height_mm": round(h, 1),
                        "com_x_mm": round(com_x, 1), "pose": pose}
    path_block = []
    if best:
        for k in range(21):
            a = k / 20
            q = {j: a * v for j, v in best["pose"].items()}
            if mon.check(q):
                path_block.append(round(a, 2))
    out = {"com_limit_mm": lim, "best": {k: v for k, v in (best or {}).items() if k != "pose"}, "ok_poses": n_ok,
           "path_blocked_at": path_block, "pass": bool(best and not path_block)}
    log(f"가장 깊이 앉기(감시 통과·무게중심 ±{lim:g} mm): {out['best']}, 길 막힘 {path_block}")
    _save("sit", out)
    return out


# ================================================================ 끄기 자세 무너짐(답 4)
def _shutdown_model(xml_path):
    """단계 3.4 collapse34와 같게: 부품 기본 형상끼리·바닥과 닿게 켜고, 영점에서 이미 겹친 몸체 쌍은 뺀다."""
    import mujoco
    from sim.scripts import collapse34 as c34
    src = open(xml_path, encoding="utf-8").read()
    on = src.replace('contype="0" conaffinity="0" group="1"', f'contype="{c34.PRIM}" conaffinity="{c34.PRIM | c34.FLOOR}" group="1"')
    m = mujoco.MjModel.from_xml_string(on)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    pairs = set()
    for c in d.contact[:d.ncon]:
        b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
        if b1 != b2 and m.geom_group[c.geom1] == 1 and m.geom_group[c.geom2] == 1:
            pairs.add(tuple(sorted((m.body(b1).name, m.body(b2).name))))
    if pairs:
        ex = "\n".join(f'    <exclude body1="{a}" body2="{b}"/>' for a, b in sorted(pairs))
        on = on.replace("</mujoco>", f"  <contact>\n{ex}\n  </contact>\n</mujoco>")
    return on, sorted(pairs)


def _shutdown_job(args):
    import mujoco
    from sim.scripts import collapse34 as c34
    from sim.stage3 import gate31 as g31
    from sim.stage3 import scenarios as sc
    from sim.stage3.servo import Sim
    phone, xml_txt, push = args[:3]
    var = args[3] if len(args) > 3 else {}
    P = load()
    opt = g31.resolve(P, "R3")
    m = mujoco.MjModel.from_xml_string(xml_txt)
    sim = Sim(opt["variant"], P, None, volts=float(P.actuation.judge_voltage), kinds=opt["kinds"], gear=opt["gear"])
    arm = sim.m.dof_armature.copy()
    sim.m, sim.d = m, mujoco.MjData(m)
    sim.m.dof_armature[:] = arm
    if var.get("frictionloss") is not None:                      # 관절 마찰(N·m) 바꿔 보기 — 서보 토크 끔 때 되돌림 마찰 어림
        for j in sim.joints:
            sim.m.dof_frictionloss[sim.m.jnt_dofadr[sim.m.joint(j).id]] = float(var["frictionloss"])
    sp = P.safety.shutdown_pose
    st = sc.stand_pose(P)
    pose = dict(st)
    for s in ("l", "r"):
        pose.update({f"{s}_hip_pitch": float(sp.hip_pitch), f"{s}_knee": float(sp.knee), f"{s}_ankle_pitch": float(sp.ankle_pitch),
                     f"{s}_shoulder_roll": float(sp.shoulder_roll) * (1 if s == "l" else -1)})
    hits, phase = {}, {"name": "sit", "t0": 0.0}

    def watch(s_):                                                 # 물리 단계마다(step_policy 안) 부품끼리 닿음
        m_, d_ = s_.m, s_.d
        for c in d_.contact[:d_.ncon]:
            g1, g2 = c.geom1, c.geom2
            if m_.geom_group[g1] != 1 or m_.geom_group[g2] != 1:
                continue
            k1, k2 = c34._kind(m_.geom(g1).name), c34._kind(m_.geom(g2).name)
            key = (phase["name"], *sorted((m_.geom(g1).name, m_.geom(g2).name)))
            pen = max(0.0, -c.dist) * 1000.0
            if key not in hits:
                side = "r" if m_.geom(g1).name.startswith("r_") else "l"
                hits[key] = {"kinds": "-".join(sorted((k1, k2))), "first_s": round(float(d_.time) - phase["t0"], 3), "max_pen_mm": 0.0,
                             "at": {j: round(math.degrees(d_.qpos[m_.jnt_qposadr[m_.joint(f"{side}_{j}").id]]), 1)
                                    for j in ("hip_pitch", "knee", "ankle_pitch")}}
            h = hits[key]
            h["max_pen_mm"] = round(max(h["max_pen_mm"], pen), 2)
    sim.on_step = watch
    sim.set_pose(st)
    w = sc.Walker(sim, P, knee=P.stance.stand_knee_deg)
    sc.settle(sim, P, 1.0)
    hz = P.stage3.policy_hz
    for k in range(int(4.0 * hz)):                                 # 3초에 앉고 1초 버팀(영상 ⑩과 같게)
        tg = sc._blend(st, pose, sc._cos(min(1.0, (k + 1) / (3.0 * hz))))
        w.feedback(tg)
        sim.command(tg)
        sim.step_policy(False)
    if sim.fallen():
        return phone, push, {"stood": False}
    d = sim.d
    phase.update(name="off", t0=float(d.time))
    sim.pwm_frac[:] = float(var.get("hold_pwm", 0.0)) / float(P.actuators.pwm_full)   # 토크 끔(0): 관절 마찰만 — ctrl도 0. hold_pwm이면 약하게 잡음
    d.qvel[0] += PUSHES[push][0]
    d.qvel[1] += PUSHES[push][1]
    path = []
    for k in range(int(3.0 * hz)):
        sim.command(pose)
        sim.step_policy(False)
        if k % 2 == 0 and len(path) < 60:                           # 0.04 s마다 왼다리(처음 2.4초) — 그림용
            path.append([round(math.degrees(d.qpos[m.jnt_qposadr[m.joint(f"l_{j}").id]]), 1) for j in ("hip_pitch", "knee", "ankle_pitch")])
    ctrl_max = float(np.abs(d.ctrl).max())
    q = {j: round(math.degrees(d.qpos[m.jnt_qposadr[m.joint(j).id]]), 1) for j in sim.joints
         if j in ("l_hip_pitch", "l_knee", "l_ankle_pitch", "r_hip_pitch", "r_knee", "r_ankle_pitch")}
    up = d.xmat[m.body("base_link").id].reshape(3, 3)[:, 2]
    rows = [{"phase": k[0], "pair": list(k[1:]), **v} for k, v in sorted(hits.items())]
    return phone, push, {"var": var, "stood": True, "final": q, "path_l": path, "base_z_mm": round(float(d.qpos[2]) * 1000, 1), "ctrl_max_after_off": ctrl_max,
                         "torso_tilt_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, float(up[2]))))), 1),
                         "servo_servo": [r for r in rows if r["phase"] == "off" and r["kinds"] == "servo-servo"],
                         "servo_other": [r for r in rows if r["phase"] == "off" and r["kinds"] == "print-servo"],
                         "print_print": [r for r in rows if r["phase"] == "off" and r["kinds"] == "print-print"],
                         "while_sitting": [r for r in rows if r["phase"] == "sit"]}


def shutdown(jobs=10, log=print):
    from sim.stage3 import gate31 as g31
    from sim.stage3 import video36 as v36
    P = load()
    var = g31.resolve(P, "R3")["variant"]
    models = {"max": str(ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{var}.xml"), "case": str(v36.physics_xml(P))}
    built = {k: _shutdown_model(p) for k, p in models.items()}
    with ProcessPoolExecutor(jobs) as ex:
        res = list(ex.map(_shutdown_job, [(k, built[k][0], push) for k in models for push in PUSHES]))
    rows = []
    for phone, push, r in res:
        rows.append({"phone": phone, "push": push, **r})
        ss = ", ".join(f"{h['pair'][0]}–{h['pair'][1]} {h['max_pen_mm']} mm" for h in r.get("servo_servo", [])) or "없음"
        log(f"{phone:4s} {push:5s} 앉음 {r['stood']} 서보끼리: {ss} | 서보–출력물 {len(r.get('servo_other', []))}쌍 | "
            f"앉는 동안 닿음 {len(r.get('while_sitting', []))}쌍 | 몸통 기울기 {r.get('torso_tilt_deg')}° | 끈 뒤 ctrl {r.get('ctrl_max_after_off')}")
    sp = P.safety.shutdown_pose
    out = {"pose": dict(sp), "pushes_mps": {k: list(v) for k, v in PUSHES.items()}, "exclude": {k: v[1] for k, v in built.items()},
           "rows": rows, "pass": bool(all(r.get("stood") and not r.get("servo_servo") for r in rows))}
    _save("shutdown", out)
    return out


def shutdown_options(jobs=10, log=print):
    """끄기 자세 무너짐이 서보끼리 닿을 때 고를 거리: (가) 관절 마찰(토크 끈 서보를 손으로 돌릴 때 드는 토크 어림)을 바꾸면,
    (나) 끈 뒤에도 몸 관절 Goal PWM을 조금 남기면(넘어짐 때 PWM 100과 같은 값 등). 가장 큰 폰 모델, 그대로·뒤로 밀기."""
    from sim.stage3 import gate31 as g31
    P = load()
    var = g31.resolve(P, "R3")["variant"]
    xml_txt, _ = _shutdown_model(str(ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{var}.xml"))
    so = P.stage3.shutdown_options
    vs = [{"frictionloss": float(f)} for f in so.frictionloss] + [{"hold_pwm": float(h)} for h in so.hold_pwm]
    with ProcessPoolExecutor(jobs) as ex:
        res = list(ex.map(_shutdown_job, [("max", xml_txt, push, v) for v in vs for push in so.pushes]))
    rows = []
    for phone, push, r in res:
        ss = max([h["max_pen_mm"] for h in r.get("servo_servo", [])] or [0.0])
        rows.append({"var": r.get("var"), "push": push, "stood": r.get("stood"), "servo_servo_n": len(r.get("servo_servo", [])),
                     "servo_servo_pen_max": ss, "final": r.get("final"), "torso_tilt_deg": r.get("torso_tilt_deg")})
        log(f"{r.get('var')} {push:5s}: 서보끼리 {len(r.get('servo_servo', []))}쌍(겹침 최대 {ss} mm), 몸통 기울기 {r.get('torso_tilt_deg')}°, "
            f"무릎 {r.get('final', {}).get('l_knee')}°")
    _save("shutdown_options", {"rows": rows, "frictionloss_now": float(P.actuators.frictionloss)})
    return rows


def knee_gap(log=print):
    """고관절 피치 서보 ~ 발목 피치 서보 거리(MJCF 부품 상자, mm): 무릎 각마다 고관절·발목 범위 안 가장 가까운 값과 그 자세.
    정지턱(무릎 120°)에서 틈 1.0 mm 규칙(SPEC 8장)이 어느 발목 각까지 지켜지는지."""
    import mujoco
    from sim.stage3 import gate31 as g31
    P = load()
    m = mujoco.MjModel.from_xml_path(str(ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{g31.resolve(P, 'R3')['variant']}.xml"))
    d = mujoco.MjData(m)
    ga, gb = m.geom("l_hip_pitch_servo__0").id, m.geom("l_ankle_pitch_servo__0").id
    rg = P.joint_ranges
    kg = P.stage3.knee_gap
    adr = {j: m.jnt_qposadr[m.joint(j).id] for j in ("l_hip_pitch", "l_knee", "l_ankle_pitch")}
    fromto = np.zeros(6)
    out = {"rows": []}
    for knee in kg.knees:
        best = (math.inf, None)
        by_ankle = {}
        for hip in np.arange(rg.l_hip_pitch[0], rg.l_hip_pitch[1] + 1e-9, kg.step):
            for ank in np.arange(rg.l_ankle_pitch[0], rg.l_ankle_pitch[1] + 1e-9, kg.step):
                d.qpos[:] = m.qpos0
                d.qpos[adr["l_hip_pitch"]] = math.radians(hip)
                d.qpos[adr["l_knee"]] = math.radians(knee)
                d.qpos[adr["l_ankle_pitch"]] = math.radians(ank)
                mujoco.mj_kinematics(m, d)
                dist = mujoco.mj_geomDistance(m, d, ga, gb, 0.05, fromto) * 1000
                if dist < best[0]:
                    best = (dist, (float(hip), float(ank)))
                a = float(ank)
                by_ankle[a] = min(by_ankle.get(a, math.inf), dist)
        ok_ankles = [a for a, v in sorted(by_ankle.items()) if v >= float(P.stop_check.servo_gap_min)]
        row = {"knee": float(knee), "min_mm": round(best[0], 2), "at": {"hip_pitch": best[1][0], "ankle_pitch": best[1][1]},
               "ankle_ok_max": max(ok_ankles) if ok_ankles else None, "ankle_ok_min": min(ok_ankles) if ok_ankles else None,
               "by_ankle": {f"{a:g}": round(v, 2) for a, v in sorted(by_ankle.items())}}
        out["rows"].append(row)
        log(f"무릎 {knee}°: 가장 가까움 {row['min_mm']} mm (고관절 {best[1][0]}°, 발목 {best[1][1]}°), 틈 ≥ {P.stop_check.servo_gap_min} mm인 발목 "
            f"{row['ankle_ok_min']}~{row['ankle_ok_max']}°")
    _save("knee_gap", out)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("reflex", "reflex-verify", "head", "squat", "squat-gate", "sit", "shutdown", "shutdown-options",
                                     "knee-gap", "summary"))
    ap.add_argument("--jobs", type=int, default=10)
    a = ap.parse_args()
    fn = {"reflex": reflex, "reflex-verify": reflex_verify, "head": head, "squat": squat, "squat-gate": squat_gate,
          "shutdown": shutdown, "shutdown-options": shutdown_options}.get(a.what)
    if fn:
        fn(a.jobs)
    elif a.what == "sit":
        sit()
    elif a.what == "knee-gap":
        knee_gap()
    else:
        from sim.stage3 import recheck36_report
        recheck36_report.write()


if __name__ == "__main__":
    main()
