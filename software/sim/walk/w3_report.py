"""보행 연구 W3 보고 표: 조합(서보 구성 × 발 × 발 간격)의 정책 하나하나(씨앗)의 값으로 요인의 효과를 내고, 그 효과를 '같은 조합 안 씨앗 차이'와 견준다.

    python -m sim.walk.w3_report --tag _w3all     # out/reports/walk_w2_{sweep,robust,push,stand,turn}_w3all.json → docs/reports/walk_w3/effects.json + out/reports/walk_w3_effects.md
    python -m sim.walk.w3_report --tag _w3all --tables out/reports/walk_w2_summary_w3all.json    # + 흔들어 본 걸음 표(W2 보고 표를 조합 묶음으로)

읽는 법: 요인의 효과 = 그 수준에 든 조합들의 평균(조합마다 씨앗 평균을 먼저 낸 뒤 조합끼리 같은 무게로 평균)의 차. ± 뒤의 값은 95% 구간의 반폭이고,
같은 조합의 씨앗들이 서로 다른 만큼(조합 안 분산을 모두 모은 것, 자유도 = 정책 수 − 조합 수)에서 낸다. 차가 반폭보다 작으면 씨앗만 바꿔도 나오는 차다.
평가 코드는 건드리지 않는다 — 평가가 남긴 파일만 읽는다.
"""
from __future__ import annotations

import argparse
import json
import math
import re
from pathlib import Path

from cad import ROOT

REP = ROOT / "out" / "reports"
DST = ROOT / "docs" / "reports" / "walk_w3"
NAME = r"B5_(flat|rocker|toe)(66)?_(R3|W1|W2)_s(\d+)"
OPTIONS, FEET, SPACINGS = ("R3", "W1", "W2"), ("flat", "rocker", "toe"), (83, 66)
OPT_KO = {"R3": "R3 (지금 서보)", "W1": "W1 (고관절 피치 → XC430-W150)", "W2": "W2 (고관절 피치 + 무릎 → XC430-W150)"}
FOOT_KO = {"flat": "평발", "rocker": "굴림 발", "toe": "앞꿈치 굴림"}
V_GOAL = 0.30
# 요인 효과를 읽는 차(수준 − 기준 수준)
CONTRASTS = (("option", "W1", "R3", "서보 W1 − R3"), ("option", "W2", "R3", "서보 W2 − R3"), ("foot", "rocker", "flat", "굴림 발 − 평발"), ("foot", "toe", "flat", "앞꿈치 굴림 − 평발"),
             ("spacing", 66, 83, "발 간격 66 − 83 mm"))
# (열쇠, 이름, 단위, 자릿수, 클수록 좋은가[+1]·작을수록 좋은가[−1]·방향 없음[0])
RESP = (("top", "넘어지지 않고 낸 가장 빠른 속도", "m/s", 3, +1),
        ("cmd_for", "실제 0.30 m/s에 드는 명령", "m/s", 3, -1),
        ("cot", "이동 비용 (실제 0.30 m/s에서)", "", 2, -1),
        ("power", "전기 일률 (실제 0.30 m/s에서)", "W", 1, -1),
        ("knee", "지지 중간 무릎 (실제 0.30 m/s에서)", "°", 1, 0),
        ("sway", "옆 흔들림 (실제 0.30 m/s에서)", "mm", 1, -1),
        ("face_w", "얼굴 각속도 RMS (실제 0.30 m/s에서)", "°/s", 1, -1),
        ("face_a", "얼굴 가속도 RMS (실제 0.30 m/s에서)", "m/s²", 2, -1),
        ("face_a_max", "얼굴 가속도 최대 (실제 0.30 m/s에서)", "m/s²", 1, -1),
        ("phone", "폰 앞 방향 하중, 5 ms 평균 최대 (실제 0.30 m/s에서)", "N", 2, -1),
        ("sat", "토크 포화 시간, 가장 큰 관절 (실제 0.30 m/s에서)", "%", 1, -1),
        ("selfc", "두 다리가 닿는 시간 (실제 0.30 m/s에서)", "%", 2, -1),
        ("fell_pct", "무작위 실행의 넘어짐", "%", 2, -1),
        ("stop_knee_pct", "무작위 실행 가운데 무릎 펴는 쪽 정지턱에 닿은 것(넘어지지 않은 실행)", "%", 1, -1),
        ("stop_any_pct", "무작위 실행 가운데 어느 정지턱이든 닿은 것(넘어지지 않은 실행)", "%", 1, -1),
        ("phone_p99", "무작위 실행의 폰 하중, 5 ms 평균 최대의 99% 자리(백래시 없고 넘어지지 않은 실행)", "N", 2, -1),
        ("push_min", "밀림 회복 — 걷는 중, 가장 약한 방향", "N·s", 2, +1),
        ("push_back", "밀림 회복 — 걷는 중, 뒤로 밀릴 때", "N·s", 2, +1),
        ("push_side", "밀림 회복 — 걷는 중, 옆으로 밀릴 때", "N·s", 2, +1),
        ("stand_min", "밀림 회복 — 서 있을 때, 가장 약한 방향", "N·s", 2, +1),
        ("t180", "180° 도는 시간 (0.15 m/s로 걸으며 1.2 rad/s 명령)", "s", 2, -1))
# 덧붙임(sim.walk.w3_joints — 스스로 정한 것 107)에서 오는 값: 다리 관절의 토크 RMS ÷ 연속 한도(단계 3 게이트의 잣대), 토크 포화 시간, 학습 범위 밖 명령까지의 가장 빠른 속도
JOINT_RESP = (("rms_hip_pitch", "고관절 피치 토크 RMS ÷ 연속 한도 (실제 0.30 m/s에서)", "", 2, -1),
              ("rms_knee", "무릎 토크 RMS ÷ 연속 한도 (실제 0.30 m/s에서)", "", 2, -1),
              ("rms_ankle_pitch", "발목 피치 토크 RMS ÷ 연속 한도 (실제 0.30 m/s에서)", "", 2, -1),
              ("rms_hip_roll", "고관절 롤 토크 RMS ÷ 연속 한도 (실제 0.30 m/s에서)", "", 2, -1),
              ("rms_ankle_roll", "발목 롤 토크 RMS ÷ 연속 한도 (실제 0.30 m/s에서)", "", 2, -1),
              ("rms_hip_yaw", "고관절 요 토크 RMS ÷ 연속 한도 (실제 0.30 m/s에서)", "", 2, -1),
              ("sat_hip_pitch", "고관절 피치 토크 포화 시간 (실제 0.30 m/s에서)", "%", 1, -1),
              ("sat_knee", "무릎 토크 포화 시간 (실제 0.30 m/s에서)", "%", 1, -1),
              ("sat045_hip_pitch", "고관절 피치 토크 포화 시간 (명령 0.45 m/s에서)", "%", 1, -1),
              ("top_ext", "넘어지지 않고 낸 가장 빠른 속도 — 명령 0.60 m/s까지(학습 범위 밖, 참고)", "m/s", 3, +1),
              ("v060", "명령 0.60 m/s일 때 실제 속도(학습 범위 밖, 참고)", "m/s", 3, +1))
JOINTS = ("hip_pitch", "knee", "ankle_pitch", "hip_roll", "ankle_roll", "hip_yaw")
AT = {"cot": ("cot", 1.0), "power": ("power_w", 1.0), "knee": ("midstance_knee_deg", 1.0), "sway": ("sway", 1000.0), "face_w": ("face_w_rms_dps", 1.0), "face_a": ("face_a_rms", 1.0),
      "face_a_max": ("face_a_max", 1.0), "phone": ("phone_avg_n", 1.0), "sat": ("sat_ratio_max", 100.0), "selfc": ("self_contact_ratio", 100.0)}
TURN_AT = (0.15, 1.2)


# ---------------------------------------------------------------- 정책마다의 값
def _at_speed(d: dict, key: str, v: float = V_GOAL):
    """명령 속도마다의 줄 d[명령] = 행에서, 실제 속도가 v가 되는 자리의 key 값(이웃한 두 명령 사이를 곧게 이어 읽는다). 실제 속도가 v에 못 미치면 None.
    key = None이면 그 자리의 명령 속도."""
    ok = [(c, d[c]) for c in sorted(d) if not d[c].get("fell") and d[c].get("speed") is not None and (key is None or d[c].get(key) is not None)]
    for (c0, r0), (c1, r1) in zip(ok, ok[1:]):
        s0, s1 = r0["speed"], r1["speed"]
        if s0 <= v <= s1 and s1 > s0:
            u = (v - s0) / (s1 - s0)
            return (c0 + u * (c1 - c0)) if key is None else (r0[key] + u * (r1[key] - r0[key]))
    if ok and abs(ok[0][1]["speed"] - v) < 1e-9:
        return ok[0][0] if key is None else ok[0][1][key]
    return None


def policies(sweep_rows, robust_rows=None, push=None, stand=None, turn_rows=None) -> dict:
    """정책 이름 → {option, foot, spacing, seed, 값들}. 평가가 남긴 줄(sim.walk.w2의 sweep·robust·push·stand·turn 결과)에서 읽는다."""
    by = {}
    for r in sweep_rows:
        if r.get("model", "judge") == "judge" and re.fullmatch(NAME, r["run"]):
            by.setdefault(r["run"], {})[round(float(r["vx"]), 2)] = r
    P = {}
    for run, d in by.items():
        m = re.fullmatch(NAME, run)
        good = [c for c in sorted(d) if not d[c].get("fell") and d[c].get("speed") is not None]
        p = {"option": m.group(3), "foot": m.group(1), "spacing": int(m.group(2) or 83), "seed": int(m.group(4)),
             "top": max((d[c]["speed"] for c in good), default=None), "v045": d[0.45]["speed"] if 0.45 in good else None, "cmd_for": _at_speed(d, None),
             "sweep_fell": sum(1 for c in d if d[c].get("fell")), "sweep_bl_fell": sum(1 for c in d if d[c].get("bl_fell")), "sweep_n": len(d)}
        for k, (src, sc) in AT.items():
            x = _at_speed(d, src)
            p[k] = None if x is None else sc * x
        P[run] = p
    for r in robust_rows or ():
        p = P.get(r["run"])
        if p is not None:
            gear = bool(dict(r["rand"]).get("gear_model"))
            p["robust_n"] = p.get("robust_n", 0) + 1
            p["robust_fell"] = p.get("robust_fell", 0) + int(bool(r["fell"]))
            p["robust_n_gear"] = p.get("robust_n_gear", 0) + int(gear)
            p["robust_fell_gear"] = p.get("robust_fell_gear", 0) + int(gear and bool(r["fell"]))
            if not r["fell"]:
                st = r.get("stops") or {}
                p["robust_ok"] = p.get("robust_ok", 0) + 1
                p["robust_stop_any"] = p.get("robust_stop_any", 0) + int(bool(st))
                p["robust_stop_knee"] = p.get("robust_stop_knee", 0) + int(any(k.endswith("knee:lo") for k in st))
                if not gear and r.get("phone_avg_n") is not None:
                    p.setdefault("_phone", []).append(float(r["phone_avg_n"]))
    for p in P.values():
        if p.get("robust_n"):
            p["fell_pct"] = 100.0 * p["robust_fell"] / p["robust_n"]
        if p.get("robust_ok"):
            p["stop_any_pct"] = 100.0 * p["robust_stop_any"] / p["robust_ok"]
            p["stop_knee_pct"] = 100.0 * p["robust_stop_knee"] / p["robust_ok"]
        ph = sorted(p.pop("_phone", []))
        if ph:
            k = 0.99 * (len(ph) - 1)
            p["phone_p99"] = ph[int(k)] + (k - int(k)) * (ph[min(int(k) + 1, len(ph) - 1)] - ph[int(k)])
    for key, src in (("push", push), ("stand", stand)):
        for run, e in (src or {}).items():
            p = P.get(run)
            if p is None:
                continue
            ds = {d: e[d]["min"] for d in ("front", "back", "left", "right") if d in e}
            if ds:
                p[f"{key}_min"] = min(ds.values())
                if key == "push":
                    p["push_front"], p["push_back"] = ds.get("front"), ds.get("back")
                    side = [ds[d] for d in ("left", "right") if d in ds]
                    p["push_side"] = sum(side) / len(side) if side else None
    for r in turn_rows or ():
        p = P.get(r["run"])
        if p is not None and abs(float(r["vx"]) - TURN_AT[0]) < 1e-6 and abs(float(r["wz"]) - TURN_AT[1]) < 1e-6 and not r.get("fell") and r.get("t_180") is not None:
            p["t180"] = float(r["t_180"])
    return P


def add_joints(P: dict, rows) -> dict:
    """덧붙임 결과(sim.walk.w3_joints의 줄)를 정책 값에 더한다. 관절 값은 실제 0.30 m/s 자리에서(학습 범위 안의 명령 사이를 이어), 가장 빠른 속도는 모든 명령에서."""
    by = {}
    for r in rows:
        if r["run"] in P:
            by.setdefault(r["run"], {})[round(float(r["vx"]), 2)] = r
    for run, d in by.items():
        p = P[run]
        flat = {}
        for c, r in d.items():
            e = {"fell": r.get("fell"), "speed": r.get("speed")}
            for j in JOINTS:
                v = (r.get("joints") or {}).get(j) or {}
                e[f"rms_{j}"], e[f"sat_{j}"] = v.get("rms_ratio"), None if v.get("clip") is None else 100.0 * v["clip"]
            flat[c] = e
        inside = {c: e for c, e in flat.items() if c <= 0.45 + 1e-9}
        for j in JOINTS:
            p[f"rms_{j}"], p[f"sat_{j}"] = _at_speed(inside, f"rms_{j}"), _at_speed(inside, f"sat_{j}")
        if 0.45 in flat and not flat[0.45]["fell"]:
            p["sat045_hip_pitch"] = flat[0.45]["sat_hip_pitch"]
        ok = [e["speed"] for e in flat.values() if not e["fell"] and e["speed"] is not None]
        p["top_ext"] = max(ok) if ok else None
        p["v060"] = flat[0.60]["speed"] if 0.60 in flat and not flat[0.60]["fell"] else None
        p["ext_fell"] = sorted(c for c, e in flat.items() if e["fell"])
    return P


def load(tag: str = "_w3all", rep: Path | None = None) -> dict:
    """평가 결과 파일(꼬리 tag)에서 정책마다의 값."""
    rep = Path(rep or REP)
    rd = lambda part: json.loads((rep / f"walk_w2_{part}{tag}.json").read_text(encoding="utf-8")) if (rep / f"walk_w2_{part}{tag}.json").exists() else None
    sw, rb, tu = rd("sweep"), rd("robust"), rd("turn")
    P = policies(sw["rows"], rb["rows"] if rb else None, rd("push"), rd("stand"), tu if isinstance(tu, list) else (tu or {}).get("rows"))
    jp = rep / "walk_w3_joints.json"
    if jp.exists():
        add_joints(P, json.loads(jp.read_text(encoding="utf-8"))["rows"])
    return P


# ---------------------------------------------------------------- 요인 효과
def _t975(df: int) -> float:
    """t 분포의 97.5% 자리(95% 구간의 반폭 계수)."""
    from scipy import stats
    return float(stats.t.ppf(0.975, df))


def effects(P: dict, key: str) -> dict | None:
    """값 하나(key)의 요인 효과. 조합(서보 구성, 발, 발 간격)마다 씨앗 평균을 낸 뒤:
    - 수준 평균 = 그 수준에 든 조합 평균들의 평균(씨앗 수가 달라도 조합은 같은 무게)
    - 차(수준 − 기준 수준)의 표준오차 = √(s² × (Σ_A 1/n ÷ m_A² + Σ_B 1/n ÷ m_B²)), s² = 조합 안 분산을 모두 모은 것(자유도 = 정책 수 − 조합 수)
    - 요인이 설명하는 몫 = 그 요인의 수준 평균들이 조합 평균의 흩어짐(제곱합)에서 차지하는 비율(조합 18개가 다 있을 때만)."""
    cells = {}
    for p in P.values():
        if p.get(key) is not None:
            cells.setdefault((p["option"], p["foot"], p["spacing"]), []).append(float(p[key]))
    if not cells:
        return None
    N, C = sum(len(v) for v in cells.values()), len(cells)
    mean = {c: sum(v) / len(v) for c, v in cells.items()}
    df = N - C
    s2 = sum((x - mean[c]) ** 2 for c, v in cells.items() for x in v) / df if df > 0 else None
    t = _t975(df) if df > 0 else None
    idx = {"option": 0, "foot": 1, "spacing": 2}

    def level(fac, lv):
        cs = [c for c in cells if c[idx[fac]] == lv]
        if not cs:
            return None
        return {"mean": sum(mean[c] for c in cs) / len(cs), "cells": len(cs), "n": sum(len(cells[c]) for c in cs), "w": sum(1.0 / len(cells[c]) for c in cs) / len(cs) ** 2}
    levels = {fac: {lv: level(fac, lv) for lv in lvs} for fac, lvs in (("option", OPTIONS), ("foot", FEET), ("spacing", SPACINGS))}
    con = []
    for fac, a, b, label in CONTRASTS:
        A, B = levels[fac][a], levels[fac][b]
        if A is None or B is None:
            continue
        diff = A["mean"] - B["mean"]
        half = t * math.sqrt(s2 * (A["w"] + B["w"])) if s2 is not None else None
        con.append({"factor": fac, "level": a, "ref": b, "label": label, "diff": diff, "half": half, "beyond_seed": bool(half is not None and abs(diff) > half)})
    share = None
    if C == len(OPTIONS) * len(FEET) * len(SPACINGS):
        grand = sum(mean.values()) / C
        ss_cells = sum((x - grand) ** 2 for x in mean.values())
        share = {}
        for fac in idx:
            ss = sum((C / len(levels[fac])) * (lv["mean"] - grand) ** 2 for lv in levels[fac].values())
            share[fac] = ss / ss_cells if ss_cells > 0 else None
        share["rest"] = max(0.0, 1.0 - sum(v for v in share.values() if v is not None)) if ss_cells > 0 else None
    return {"key": key, "n": N, "cells": C, "df": df, "seed_sd": math.sqrt(s2) if s2 is not None else None, "grand": sum(mean.values()) / C,
            "levels": {fac: {str(lv): (None if e is None else {"mean": e["mean"], "cells": e["cells"], "n": e["n"]}) for lv, e in d.items()} for fac, d in levels.items()},
            "contrasts": con, "share": share, "cell_mean": {f"{o}|{f}|{s}": m for (o, f, s), m in mean.items()}, "cell_n": {f"{o}|{f}|{s}": len(v) for (o, f, s), v in cells.items()}}


def within(P: dict, key: str, fac: str, a, b, by: str) -> list:
    """요인 fac의 차(a − b)를 다른 요인 by의 수준마다 따로(단순 효과): [(by 수준, 차, 95% 반폭)] — 반폭은 effects와 같은 s²에서."""
    E = effects(P, key)
    if E is None or E["seed_sd"] is None:
        return []
    s2, t = E["seed_sd"] ** 2, _t975(E["df"])
    idx = {"option": 0, "foot": 1, "spacing": 2}
    out = []
    for lv in {"option": OPTIONS, "foot": FEET, "spacing": SPACINGS}[by]:
        def side(x):
            cs = [k for k in E["cell_mean"] if (k.split("|")[idx[fac]] == str(x)) and (k.split("|")[idx[by]] == str(lv))]
            return (sum(E["cell_mean"][k] for k in cs) / len(cs), sum(1.0 / E["cell_n"][k] for k in cs) / len(cs) ** 2) if cs else None
        A, B = side(a), side(b)
        if A and B:
            out.append((lv, A[0] - B[0], t * math.sqrt(s2 * (A[1] + B[1]))))
    return out


# ---------------------------------------------------------------- 표
def _num(x, d: int, sign: bool = False) -> str:
    if x is None:
        return "–"
    s = f"{x:+.{d}f}" if sign else f"{x:.{d}f}"
    return s.replace("-", "−")


def _lv(fac: str, lv) -> str:
    return OPT_KO.get(lv, str(lv)).split(" ")[0] if fac == "option" else FOOT_KO.get(lv, str(lv)) if fac == "foot" else f"{lv} mm"


def effects_md(P: dict, keys=RESP) -> str:
    """요인 효과 표 셋: ① 수준 평균 ② 차와 95% 구간(씨앗 차이보다 크면 굵게) ③ 요인이 설명하는 몫."""
    from sim.walk.w2_report import md_table
    Es = [(k, n, u, d, effects(P, k)) for k, n, u, d, _g in keys]
    Es = [x for x in Es if x[4] is not None]
    nm = lambda n, u: n + (f" [{u}]" if u else "")
    head1 = ["값", "정책 수"] + [_lv(f, lv) for f, lvs in (("option", OPTIONS), ("foot", FEET), ("spacing", SPACINGS)) for lv in lvs]
    rows1 = [[nm(n, u), E["n"]] + [_num((E["levels"][f][str(lv)] or {}).get("mean"), d) for f, lvs in (("option", OPTIONS), ("foot", FEET), ("spacing", SPACINGS)) for lv in lvs] for _k, n, u, d, E in Es]
    head2 = ["값", "같은 조합 안 씨앗 표준편차"] + [c[3] for c in CONTRASTS]
    rows2 = []
    for _k, n, u, d, E in Es:
        cs = {c["label"]: c for c in E["contrasts"]}
        cells = []
        for _f, _a, _b, label in CONTRASTS:
            c = cs.get(label)
            if c is None:
                cells.append("–")
                continue
            txt = _num(c["diff"], d, sign=True) + (f" ± {_num(c['half'], d)}" if c["half"] is not None else "")
            cells.append(f"**{txt}**" if c["beyond_seed"] else txt)
        rows2.append([nm(n, u), _num(E["seed_sd"], d)] + cells)
    out = ["### 요인마다의 평균", "", "조합마다 씨앗 평균을 낸 뒤, 그 수준에 든 조합들을 같은 무게로 평균한 값이다.", "", md_table(head1, rows1), "",
           "### 요인의 효과 — 씨앗 차이와 견줌", "",
           "칸 = 차 ± 95% 구간의 반폭. **굵은 칸**은 차가 반폭보다 큰 것(씨앗만 바꿔서는 잘 나오지 않는 차)이다. 값 스무 가지 × 차 다섯 가지를 한꺼번에 보므로, 굵은 칸 가운데 한둘은 우연일 수 있다.", "",
           md_table(head2, rows2)]
    sh = [(n, u, E["share"]) for _k, n, u, _d, E in Es if E["share"]]
    if sh:
        pc = lambda x: "–" if x is None else f"{100 * x:.0f}"
        out += ["", "### 조합 사이 차이를 어느 요인이 설명하나 (%)", "",
                "조합 18개의 평균이 서로 다른 정도(제곱합)를 100으로 놓고 나눈 것이다. '나머지'는 요인끼리 얽힌 몫과 씨앗 차이다.", "",
                md_table(["값", "서보 구성", "발", "발 간격", "나머지"], [[nm(n, u), pc(s["option"]), pc(s["foot"]), pc(s["spacing"]), pc(s["rest"])] for n, u, s in sh])]
    return "\n".join(out)


def simple_md(P: dict, key: str = "top", digits: int = 3) -> str:
    """서보 구성의 효과를 발마다·발 간격마다 따로(값 하나)."""
    from sim.walk.w2_report import md_table
    rows = []
    for by, name in (("foot", "발"), ("spacing", "발 간격")):
        a, b = within(P, key, "option", "W1", "R3", by), within(P, key, "option", "W2", "R3", by)
        for (lv, d1, h1), (_lv2, d2, h2) in zip(a, b):
            f = lambda d, h: (lambda t: f"**{t}**" if abs(d) > h else t)(f"{_num(d, digits, True)} ± {_num(h, digits)}")
            rows.append([name, _lv(by, lv), f(d1, h1), f(d2, h2)])
    return md_table(["나눈 요인", "수준", "서보 W1 − R3", "서보 W2 − R3"], rows) if rows else "(값 없음)"


def cells_md(P: dict, keys=(("top", "가장 빠른 속도 (m/s)", 3), ("cot", "이동 비용", 2), ("knee", "지지 중간 무릎 (°)", 1), ("fell_pct", "무작위 넘어짐 (%)", 1), ("push_min", "밀림 회복 최소 (N·s)", 2))) -> str:
    """정책 하나하나의 값(씨앗마다) — 조합 안에서 씨앗이 얼마나 다른가를 그대로 보인다."""
    from sim.walk.w2_report import md_table
    rows = []
    for o in OPTIONS:
        for s in SPACINGS:
            for f in FEET:
                ps = sorted((p for p in P.values() if (p["option"], p["foot"], p["spacing"]) == (o, f, s)), key=lambda p: p["seed"])
                if ps:
                    rows.append([o, FOOT_KO[f], s, len(ps)] + [" · ".join(_num(p.get(k), d) for p in ps) for k, _n, d in keys])
    return md_table(["서보 구성", "발", "발 간격 (mm)", "씨앗 수"] + [f"{n} — 씨앗마다" for _k, n, _d in keys], rows)


def stops_md(S: dict) -> str:
    """속도 스윕에서 걷는 동안 정지턱에 닿은 것 — W3 조합만(sim.walk.w2_report.stops는 B0 묶음을 늘 붙인다)."""
    from sim.walk import w2_report as R
    from sim.walk.w3 import COMBO
    rows = []
    for g in R.groups(S, COMBO):
        e = S["groups"][g]
        for k, z in sorted((e.get("stops") or {}).items()):
            rows.append([R._group_label(g, e), R.stop_label(k), ", ".join(f"{v:.2f}" for v in z["speeds"]), z["runs"], z["events"], f"{1000 * z['impulse_nms_max']:.1f}"] + R._stop_cells(S, k, z))
    return R.md_table(["조건", "정지턱", "닿은 명령 속도 (m/s)", "닿은 실행 수", "닿은 횟수", "한 번의 충격량 (mN·m·s, 가장 큰 것)"] + R.STOP_HEAD, rows) if rows else "걷는 동안 정지턱에 닿은 조합이 없다."


def shake_md(S: dict) -> str:
    """흔들어 본 걸음 — W2 보고 표를 W3 조합 묶음으로(무작위 1,000회·폰 하중·정지턱·밀림·방향 전환·요철)."""
    from sim.walk import w2_report as R
    from sim.walk.w3 import COMBO
    return "\n".join(["### 무작위 1,000회", "", R.robust(S, COMBO), "",
                      "### 넘어지지 않은 실행의 폰 하중", "", R.robust_loads(S, COMBO), "",
                      "### 넘어지지 않은 실행이 정지턱에 닿은 것", "", R.robust_stops(S, COMBO), "", R.STOP_NOTE, "",
                      "### 걷는 동안 정지턱에 닿은 것(속도 스윕)", "", stops_md(S), "",
                      "### 폰 앞 방향 하중 — 속도마다", "", R.phone(S, COMBO, limit=R._phone_limit()), "",
                      "### 밀림 회복 — 걷는 중", "", R.push(S, "push", COMBO, b0=False), "",
                      "### 밀림 회복 — 서 있을 때", "", R.push(S, "stand", COMBO, b0=False), "",
                      "### 방향 전환", "", R.turn(S, COMBO), "",
                      "### 요철 바닥 ±3 mm", "", R.bumps(S, COMBO), ""])


def shake_compact_md(S: dict, P: dict) -> str:
    """흔들어 본 걸음을 조합마다 한 줄로: 무작위 1,000회 넘어짐(기어 백래시를 넣은 실행 / 넣지 않은 실행), 넘어지지 않고 정지턱에 닿은 실행, 정지턱 응력 비 최대,
    폰 하중(백래시 없는 실행의 5 ms 평균 최대), 밀림 회복 최소(걷는 중 앞·뒤·옆, 서 있을 때), 180° 도는 시간, 요철 바닥 넘어짐."""
    from sim.walk.w2 import stop_ratio
    from sim.walk.w2_report import md_table, stop_label
    from sim.walk.w3 import COMBO
    R, PU, ST, TU, BU, D = S.get("robust") or {}, S.get("push") or {}, S.get("stand") or {}, S.get("turn") or {}, S.get("bumps") or {}, S.get("stop_design") or {}
    rows = []
    for o in OPTIONS:
        for sp in SPACINGS:
            for f in FEET:
                g = f"B5_{f}{'' if sp == 83 else sp}_{o}"
                if not re.fullmatch(COMBO, g) or g not in S["groups"]:
                    continue
                ps = [p for p in P.values() if (p["option"], p["foot"], p["spacing"]) == (o, f, sp)]
                rb = R.get(g) or {}
                ok = sum(p.get("robust_ok", 0) for p in ps)
                worst = max(((stop_ratio(D, k, z.get("avg10_nm_max")) or 0.0, k) for k, z in (rb.get("stops_walking") or {}).items() if z.get("avg10_nm_max") is not None), default=None)
                pu, st = PU.get(g) or {}, ST.get(g) or {}
                mn = lambda e, ds: "–" if not all(d in e for d in ds) else f"{min(e[d][0] for d in ds):.2f}"
                tu = TU.get(f"{g}@{TURN_AT[0]:.2f}@{TURN_AT[1]:.1f}") or next((TU[k] for k in TU if k.split("@")[0] == g and len(k.split("@")) == 3
                                                                                 and abs(float(k.split("@")[1]) - TURN_AT[0]) < 1e-6 and abs(float(k.split("@")[2]) - TURN_AT[1]) < 1e-6), {})
                bf, bn = sum(a.get("fell", 0) for a in (BU.get(g) or {}).values()), sum(a.get("n", 0) for a in (BU.get(g) or {}).values())
                rows.append([o, FOOT_KO[f], sp, len(S["groups"][g].get("runs", [])),
                             "–" if not rb else f"{rb['fell']}/{rb['n']}", "–" if not rb else f"{rb['fell_backlash']}/{rb['n_backlash']} · {rb['fell'] - rb['fell_backlash']}/{rb['n'] - rb['n_backlash']}",
                             "–" if not ok else f"{sum(p.get('robust_stop_knee', 0) for p in ps)} · {sum(p.get('robust_stop_any', 0) for p in ps)} / {ok}",
                             "–" if worst is None else f"{worst[0]:.2f} ({stop_label(worst[1])})",
                             "–" if rb.get("phone_avg_n_p99") is None else f"{rb['phone_avg_n_p99']:.2f} / {rb['phone_avg_n_max']:.2f}",
                             mn(pu, ("front",)), mn(pu, ("back",)), mn(pu, ("left", "right")), mn(st, ("front", "back", "left", "right")),
                             "–" if not tu or tu.get("t_180") is None else f"{tu['t_180']:.1f}", "–" if not bn else f"{bf}/{bn}"])
    return md_table(["서보 구성", "발", "발 간격 (mm)", "씨앗", "무작위 1,000회 넘어짐", "기어 백래시를 넣은 실행 · 넣지 않은 실행", "정지턱에 닿은 실행: 무릎 펴는 쪽 · 어느 것이든 / 넘어지지 않은 실행",
                     "정지턱 응력 비 최대(허용 1.0)", "폰 5 ms 평균 — 99% / 최대 (N, 백래시 없는 실행)", "밀림 회복 최소 — 걷는 중 앞으로 (N·s)", "뒤로 (N·s)", "옆으로 (N·s)", "서 있을 때 (N·s)",
                     "180° 도는 시간 (s)", "요철 바닥 넘어짐"], rows)


def quality_counts(sweep_rows, turn_rows=None) -> dict:
    """걸음 모양 점검(sim.walk.w2 quality — 명령 0.10·0.20·0.30 m/s, 한도는 params w2.quality)에서 항목마다 걸린 정책을 요인 수준마다 센다.
    정책은 보는 속도 가운데 하나에서라도 한도를 넘으면 그 항목에 걸린 것으로 센다. 조합 평균이 아니라 정책 수다(R3는 정책이 18개, W1·W2는 12개씩)."""
    from sim import walk
    from sim.walk import w2
    from sim.walk.report_page import QUALITY_KO
    Q = walk.cfg()["w2"]["quality"]
    q = w2.quality([r for r in sweep_rows if re.fullmatch(NAME, r["run"])], [x for x in (turn_rows or []) if re.fullmatch(NAME, x["run"])])
    lv_of = {}
    for run in q:
        m = re.fullmatch(NAME, run)
        lv_of[run] = {"option": m.group(3), "foot": m.group(1), "spacing": int(m.group(2) or 83)}
    cols = [(f, lv) for f, lvs in (("option", OPTIONS), ("foot", FEET), ("spacing", SPACINGS)) for lv in lvs]
    n = {f"{f}={lv}": sum(1 for run in q if lv_of[run][f] == lv) for f, lv in cols}
    seen = []
    for bad in q.values():
        for _vx, k, _v, _lim in bad:
            if k not in seen:
                seen.append(k)
    order = [k for k in list(Q) + sorted(k for k in seen if k.startswith("yaw_track")) + ["넘어짐"] if k in seen]
    items = []
    for k in order:
        hit = {run for run, bad in q.items() if any(b[1] == k for b in bad)}
        yaw = k.startswith("yaw_track")
        items.append({"key": k, "name": f"걸으며 돌기 추종(명령 {k.split('@')[1]} rad/s)" if yaw else QUALITY_KO.get(k, k), "limit": Q["yaw_track"] if yaw else Q.get(k),
                      "hit": len(hit), "by": {f"{f}={lv}": sum(1 for run in hit if lv_of[run][f] == lv) for f, lv in cols}})
    return {"n": len(q), "levels": n, "items": items, "clean": sum(1 for bad in q.values() if not bad), "speeds": list(Q["speeds"])}


def quality_md(C: dict) -> str:
    from sim.walk.w2_report import md_table
    cols = [(f, lv) for f, lvs in (("option", OPTIONS), ("foot", FEET), ("spacing", SPACINGS)) for lv in lvs]
    rows = [[i["name"], "–" if i["limit"] is None else i["limit"], f"{i['hit']}/{C['n']}"] + [f"{i['by'][f'{f}={lv}']}/{C['levels'][f'{f}={lv}']}" for f, lv in cols] for i in C["items"]]
    return md_table(["항목", "한도", "걸린 정책"] + [_lv(f, lv) for f, lv in cols], rows)


def build(P: dict, S: dict | None = None, quality: dict | None = None) -> str:
    n = len(P)
    cells = len({(p["option"], p["foot"], p["spacing"]) for p in P.values()})
    parts = ["## 요인 효과 — 정책 하나하나의 값으로", "",
             f"정책 {n}개(조합 {cells}개). 속도에 따라 바뀌는 값은 명령이 아니라 **실제 속도 {V_GOAL:.2f} m/s**가 되는 자리에서 읽었다(이웃한 두 명령 사이를 곧게 이어) — 조합마다 같은 명령에 내는 속도가 달라서다.", "",
             effects_md(P), "",
             "### 서보 구성의 효과를 발마다·발 간격마다 따로 — 가장 빠른 속도 (m/s)", "", simple_md(P, "top", 3), "",
             "### 서보 구성의 효과를 발마다·발 간격마다 따로 — 이동 비용", "", simple_md(P, "cot", 2), "",
             "### 씨앗마다의 값", "", cells_md(P), ""]
    if any(p.get("top_ext") is not None for p in P.values()):
        parts += ["## 서보를 얼마나 쓰나 — 다리 관절마다(덧붙임)", "",
                  "속도 스윕과 같은 방법(판정 모델, 무작위화 없음)으로 정책을 다시 걸려 다리 관절마다 쟀다(107번). 토크 RMS ÷ 연속 한도는 단계 3 토크 게이트의 잣대다 — "
                  "연속 한도 = 기준 전압 스톨의 20%(가정, 벤치로 고칠 값): XL430 0.28 · XC430-W240 0.35 · XC430-W150 0.30 · XM430 0.76 N·m. 1을 넘으면 그 걸음을 오래 걸을 때 서보가 달아오를 수 있다. "
                  "명령 0.50~0.60 m/s는 정책이 배우지 않은 범위라 참고 값이다.", "",
                  effects_md(P, JOINT_RESP).replace("### 요인마다의 평균", "### 관절 — 요인마다의 평균").replace("### 요인의 효과 — 씨앗 차이와 견줌", "### 관절 — 요인의 효과")
                  .replace("### 조합 사이 차이를 어느 요인이 설명하나 (%)", "### 관절 — 조합 사이 차이를 어느 요인이 설명하나 (%)"), "",
                  "### 관절 — 씨앗마다의 값", "", cells_md(P, (("rms_hip_pitch", "고관절 피치 RMS ÷ 연속 한도", 2), ("rms_knee", "무릎 RMS ÷ 연속 한도", 2), ("rms_ankle_pitch", "발목 피치 RMS ÷ 연속 한도", 2),
                                                               ("sat045_hip_pitch", "고관절 피치 포화 시간, 명령 0.45 (%)", 0), ("top_ext", "가장 빠른 속도 — 명령 0.60까지 (m/s)", 3))), ""]
    if quality:
        sp = "·".join(f"{v:.2f}" for v in quality["speeds"])
        parts += ["## 걸음 모양 점검 — 항목마다 걸린 정책 수", "",
                  f"속도·무릎 숫자가 좋아도 모양이 어색한 걸음을 거르는 점검이다(W2 단계와 같은 한도 — params `w2.quality`). 정책마다 명령 {sp} m/s에서 재고, 한 속도에서라도 한도를 넘으면 걸린 것으로 센다. 칸 = 걸린 정책 수/그 수준의 정책 수.", "",
                  quality_md(quality), ""]
    if S is not None:
        parts += ["## 흔들어 본 걸음 — 조합마다 한 줄", "", shake_compact_md(S, P), "", "## 흔들어 본 걸음 — 자세한 표", "", shake_md(S)]
    return "\n".join(parts)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="_w3all")
    ap.add_argument("--tables", default=None)                 # 평가 요약(sim.walk.w2 merge가 낸 것) — 주면 흔들어 본 걸음 표도 붙인다
    ap.add_argument("--out", default=str(REP / "walk_w3_effects.md"))
    a = ap.parse_args()
    P = load(a.tag)
    S = json.loads(Path(a.tables).read_text(encoding="utf-8")) if a.tables else None
    E = {k: effects(P, k) for k, _n, _u, _d, _g in RESP + JOINT_RESP}
    rd = lambda part: json.loads((REP / f"walk_w2_{part}{a.tag}.json").read_text(encoding="utf-8")) if (REP / f"walk_w2_{part}{a.tag}.json").exists() else None
    tu = rd("turn")
    Q = quality_counts(rd("sweep")["rows"], tu if isinstance(tu, list) else (tu or {}).get("rows"))
    DST.mkdir(parents=True, exist_ok=True)
    (DST / "effects.json").write_text(json.dumps({"policies": P, "effects": E, "quality": Q}, ensure_ascii=False, indent=1), encoding="utf-8")
    Path(a.out).write_text(build(P, S, Q), encoding="utf-8")
    print(f"[w3_report] 정책 {len(P)}개 → {a.out}, {DST / 'effects.json'}")


if __name__ == "__main__":
    main()
