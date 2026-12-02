"""보행 연구 W3 공동 설계(문서 H4): 서보 3조합 × 발 3종 × 발 간격 2를 조건 B5로 학습한 정책으로 견준다.

    python -m sim.walk.w3 squat      # 서보 구성마다 서기·쪼그려 앉기 토크(무릎을 W150으로 바꿔도 되는가) → out/reports/walk_w3_squat.json
    python -m sim.walk.w3 table      # 평가 결과(docs/reports/walk_w2/summary.json과 같은 틀)에서 조합 표 → docs/reports/walk_w3/summary.json

학습은 `.venv-rl/bin/python -m sim.walk.rl.batch w3 --seeds 1 2`, 평가는 sim.walk.w2의 명령을 `--match` 없이(모든 정책) 또는 조합 이름으로 돌린다.
서보 구성: R3(지금) · W1(고관절 피치 → XC430-W150) · W2(+ 무릎 → XC430-W150). 발: flat · rocker · toe(앞꿈치만 굴림), 뒤에 66이 붙으면 발 간격 66 mm.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from cad import ROOT
from sim import walk

REP = ROOT / "out" / "reports"
OPTIONS = ("R3", "W1", "W2")
FEET = ("flat", "rocker", "toe", "flat66", "rocker66", "toe66")


def squat(options=OPTIONS) -> dict:
    """서기·쪼그려 앉기(params poses.squat)의 관절 토크: 순간 최대 ÷ 한도, 1분 창 RMS ÷ 한도 — 단계 3의 짧은 동작 판정(gate32)과 같은 계산.
    서보 구성 W1·W2는 params/walk.yaml의 것이라 walk.robot_params()로 읽은 P를 넘긴다."""
    from sim.stage3 import gate32 as g32
    P = walk.robot_params()
    V = float(P.actuation.judge_voltage)
    W = float(P.stage3.motions32.short_window_s)
    out = {}
    for o in options:
        res = {n: g32._static_body(P, o, n, V, None, None)[-1] for n in ("stand", "squat")}
        sq, st = res["squat"], res["stand"]
        if sq["ok"]:
            g32.short_judge(sq, st if st["ok"] else None, W)
        rows = {}
        for j, v in sq["joints"].items():
            if j.startswith("l_") and any(k in j for k in ("hip", "knee", "ankle")):
                rows[j[2:]] = {"peak_ratio": round(v["peak"] / v["peak_lim"], 3), "rms60_ratio": round(v.get("rms60", v["rms"]) / v["rms_lim"], 3), "pass": bool(v["pass"])}
        out[o] = {"ok": bool(sq["ok"]), "worst": sq.get("worst"), "joints": rows, "pass": bool(sq["ok"] and all(v["pass"] for v in sq["joints"].values()))}
        print(o, "통과" if out[o]["pass"] else "미달", {j: (r["peak_ratio"], r["rms60_ratio"]) for j, r in rows.items() if j in ("knee", "hip_pitch", "ankle_pitch")}, flush=True)
    (REP / "walk_w3_squat.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    return out


COMBO = r"B5_(flat|rocker|toe)(66)?_(R3|W1|W2)"            # W3 조합의 묶음 이름(변형 꼬리 없음)
KEYS = (("speed", "실제 속도 (m/s)", 1.0, 3), ("midstance_knee_deg", "지지 중간 무릎 (°)", 1.0, 1), ("sway", "옆 흔들림 (mm)", 1000.0, 1), ("heel_strike_ratio", "뒤꿈치 먼저 (%)", 100.0, 0),
        ("foot_flat_ratio", "발바닥이 평평한 시간 (%)", 100.0, 0), ("cot", "이동 비용", 1.0, 2), ("face_w_rms_dps", "얼굴 각속도 (°/s)", 1.0, 1), ("phone_n", "폰 하중 (N)", 1.0, 2),
        ("sat_ratio_max", "포화 시간 (%, 가장 큰 관절)", 100.0, 0), ("self_contact_ratio", "다리끼리 닿음 (%)", 100.0, 1))   # 옆 흔들림·무릎·속도는 문서의 G1 기준(0.30 m/s·10°·9 mm)


def servo_cost(option: str) -> dict:
    """서보 구성의 서보 값 합(USD)·질량 합(g)과 지금 구성(R3)과의 차 — 값·질량은 params의 서보 표(e-manual·판매가)."""
    P = walk.robot_params()
    from sim.stage3.model import servo_kind

    def total(o):
        opt = P.stage3.options[o]
        kinds = [dict(opt.servos).get(j.split("_", 1)[1] if j[:2] in ("l_", "r_") else j, opt.default) for j in P.joint_ranges]
        return sum(float(P.actuators[k].price) for k in kinds), sum(float(P.actuators[k].mass) for k in kinds), len(kinds)
    c, m, n = total(option)
    c0, m0, _n = total("R3")
    return {"servos": n, "price_usd": round(c, 2), "mass_g": round(m, 1), "price_diff_usd": round(c - c0, 2), "mass_diff_g": round(m - m0, 1)}


def table(summary=None, v: str = "0.30") -> dict:
    """W3 조합 표: 평가 요약(sim.walk.w2 summary — 조합 정책도 같은 틀로 모인다)에서 조합마다 명령 v의 지표·가장 빠른 걸음·밀림 회복·무작위 넘어짐 + 서보 값·질량 차,
    그리고 요인(서보 구성·발·발 간격)마다의 평균(주 효과) → docs/reports/walk_w3/summary.json."""
    import re
    S = json.loads((ROOT / "docs" / "reports" / "walk_w2" / "summary.json").read_text(encoding="utf-8")) if summary is None else summary
    rows = {}
    for g, e in S["groups"].items():
        m = re.fullmatch(COMBO, g)
        if not m:
            continue
        foot, sp, opt = m.group(1), m.group(2) or "83", m.group(3)
        a = e["by_speed"].get(v) or {}
        row = {"foot": foot, "spacing_mm": int(sp), "option": opt, "seeds": len(e.get("runs", [])), "top_speed": e.get("top_speed"), "top_actual": e.get("top_actual"), "fell": a.get("fell"), "n": a.get("n")}
        row.update({k: a[k][0] for k, _n, _s, _d in KEYS if k in a})
        rb = (S.get("robust") or {}).get(g)
        if rb:
            row["robust_fell_ratio"] = rb["fell_ratio"]
        for key, name in (("push", "push_min_ns"), ("stand", "stand_min_ns")):
            pu = (S.get(key) or {}).get(g)
            if pu:
                row[name] = min(pu[d][0] for d in ("front", "back", "left", "right") if d in pu)
        row.update(servo_cost(opt))
        rows[g] = row
    eff = {}
    for fac in ("option", "foot", "spacing_mm"):
        for lv in sorted({r[fac] for r in rows.values()}, key=lambda x: -x if isinstance(x, int) else str(x)):      # 발 간격은 지금 값(83 mm) 먼저
            rr = [r for r in rows.values() if r[fac] == lv]
            mean = lambda k: round(sum(r[k] for r in rr if r.get(k) is not None) / max(sum(1 for r in rr if r.get(k) is not None), 1), 4) if any(r.get(k) is not None for r in rr) else None
            eff[f"{fac}={lv}"] = {"n": len(rr), **{k: mean(k) for k in ("top_actual", "top_speed", "speed", "cot", "face_w_rms_dps", "phone_n", "midstance_knee_deg", "robust_fell_ratio", "push_min_ns")}}
    out = {"speed": v, "combos": rows, "main_effects": eff, "squat": json.loads((REP / "walk_w3_squat.json").read_text(encoding="utf-8")) if (REP / "walk_w3_squat.json").exists() else None}
    if summary is None:
        dst = ROOT / "docs" / "reports" / "walk_w3" / "summary.json"
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"[w3] 조합 {len(rows)}개 → {dst}")
    return out


def table_md(T: dict) -> str:
    """조합 표와 주 효과 표(md)."""
    from sim.walk.report_page import FOOT_KO
    from sim.walk.w2_report import md_table
    f = lambda x, d=2: "–" if x is None else f"{x:.{d}f}"
    head = ["서보 구성", "발", "발 간격 (mm)", "씨앗", "넘어지지 않고 낸 가장 빠른 속도 (m/s)", "명령의 90%를 따라간 가장 큰 명령 (m/s)"] + [n for _k, n, _s, _d in KEYS] + ["무작위 넘어짐 (%)", "밀림 회복 최소 (N·s)", "서보 값 차 (USD)", "서보 질량 차 (g)"]
    rows = []
    for g, r in sorted(T["combos"].items(), key=lambda kv: (kv[1]["option"], -kv[1]["spacing_mm"], kv[1]["foot"])):
        rows.append([r["option"], FOOT_KO.get(r["foot"], r["foot"]), r["spacing_mm"], r["seeds"], f(r.get("top_actual")), f(r.get("top_speed"))]
                    + [f(r[k] * sc, dg) if r.get(k) is not None else "–" for k, _n, sc, dg in KEYS]
                    + [f(100 * r["robust_fell_ratio"], 1) if r.get("robust_fell_ratio") is not None else "–", f(r.get("push_min_ns")), f(r["price_diff_usd"], 0), f(r["mass_diff_g"], 0)])
    out = [f"### 조합마다(명령 {T['speed']} m/s)", "", md_table(head, rows), "", f"### 요인마다 평균(명령 {T['speed']} m/s일 때)", ""]
    names = {"option": "서보 구성", "foot": "발", "spacing_mm": "발 간격"}
    er = []
    for k, e in T["main_effects"].items():
        fac, lv = k.split("=")
        er.append([names[fac], FOOT_KO.get(lv, lv), e["n"], f(e.get("top_actual")), f(e["top_speed"]), f(e["speed"], 3), f(e["cot"]), f(e["face_w_rms_dps"], 1), f(e["phone_n"]), f(e["midstance_knee_deg"], 1),
                   f(100 * e["robust_fell_ratio"], 1) if e.get("robust_fell_ratio") is not None else "–", f(e["push_min_ns"])])
    out.append(md_table(["요인", "수준", "조합 수", "넘어지지 않고 낸 가장 빠른 속도 (m/s)", "명령의 90%를 따라간 가장 큰 명령 (m/s)", "실제 속도 (m/s)", "이동 비용", "얼굴 각속도 (°/s)", "폰 하중 (N)", "지지 중간 무릎 (°)", "무작위 넘어짐 (%)", "밀림 회복 최소 (N·s)"], er))
    return "\n".join(out)


def g1(summary=None) -> dict:
    """문서의 관문 G1 기준(가상에서 0.30 m/s · 지지 중간 무릎 10° 이하 · 옆 흔들림 9 mm 이하 · 판정 모델 넘어짐 0 — 값은 params targets)을 조합마다 읽는다.
    '0.30 m/s'는 두 가지로 적는다: 명령이 0.30 m/s일 때(cmd), 그리고 실제 속도(씨앗 평균)가 0.30 m/s 이상이 되는 가장 작은 명령에서(act — 없으면 None).
    '넘어짐 0'도 둘이다: 무작위화 없는 속도 스윕의 모든 속도(기어 백래시를 넣은 판은 따로 적는다), 그리고 무작위 1,000회(밀기·무작위화. 기어 모형을 넣지 않은 실행의 수를 따로).
    통과(pass) = 속도·무릎·옆 흔들림(act에서) + 스윕 넘어짐 0. 무작위까지 넘어짐 0이면 pass_robust도 참이다."""
    import re
    S = json.loads((ROOT / "docs" / "reports" / "walk_w2" / "summary.json").read_text(encoding="utf-8")) if summary is None else summary
    C = walk.cfg()
    T = C["targets"]
    v_goal, knee_max, sway_max = float(T["speed"]), float(T["midstance_knee_deg_max"]), float(T["sway_L_max"]) * float(C["robot"]["leg_m"])
    out = {}
    for g, e in S["groups"].items():
        m = re.fullmatch(COMBO, g)
        if not m:
            continue
        bs = e["by_speed"]

        def at(v):
            a = bs.get(v) or {}
            if not a.get("speed"):
                return None
            return {"cmd": float(v), "speed": a["speed"][0], "knee": a["midstance_knee_deg"][0], "knee_sd": a["midstance_knee_deg"][1], "sway": a["sway"][0] if a.get("sway") else None,
                    "fell": a.get("fell", 0), "n": a.get("n")}
        need = next((v for v in sorted(bs, key=float) if bs[v].get("speed") and not bs[v].get("fell") and bs[v]["speed"][0] >= v_goal), None)
        act = at(need) if need else None
        rb = (S.get("robust") or {}).get(g) or {}
        row = {"foot": m.group(1), "spacing_mm": int(m.group(2) or "83"), "option": m.group(3), "seeds": len(e.get("runs", [])), "cmd": at(f"{v_goal:.2f}"), "act": act,
               "sweep_fell": sum(a.get("fell", 0) for a in bs.values()), "sweep_n": sum(a.get("n", 0) for a in bs.values()),
               "sweep_bl_fell": sum(a.get("bl_fell", 0) or 0 for a in bs.values()),
               "robust_n": rb.get("n"), "robust_fell": rb.get("fell"),
               "robust_n_nogear": rb["n"] - rb.get("n_backlash", 0) if rb.get("n") is not None else None,
               "robust_fell_nogear": rb["fell"] - rb.get("fell_backlash", 0) if rb.get("fell") is not None else None}
        ok = {"speed": act is not None, "knee": bool(act and act["knee"] <= knee_max), "sway": bool(act and act["sway"] is not None and act["sway"] <= sway_max),
              "fell_sweep": row["sweep_fell"] == 0}
        row["ok"] = ok
        row["pass"] = all(ok.values())
        row["pass_robust"] = bool(row["pass"] and rb.get("fell") == 0)
        out[g] = row
    return {"goal": {"speed": v_goal, "knee_deg_max": knee_max, "sway_mm_max": round(1000 * sway_max, 1)}, "combos": out}


def stage4(summary: dict, group: str | None = None) -> dict:
    """4단계 보행(가상)의 완료 기준과 정책 묶음 하나를 견준다 — 관문 G1의 기준에 사용자 결정 둘을 넣은 것(값은 params targets):
    실제 0.30 m/s 이상(그 속도를 내는 가장 작은 명령에서 무릎·옆 흔들림을 읽는다) · 지지 중간 무릎 10° 이하 · 옆 흔들림 0.05 L 이하 · 속도 스윕 넘어짐 0 ·
    밀고 흔든 1,000회에서 robust_push_max_ns 아래로 밀린 실행의 넘어짐 0(2026-11-20) · 걸으며 180° 방향 전환 turn_180_s_max 이하(2026-11-17).
    반환: {"group", "seeds", "rows": [{"key", "name", "value", "limit", "ok"}], "pass", "above": 그 세기 위로 밀린 실행의 [넘어짐, 실행 수]}."""
    C = walk.cfg()
    T = C["targets"]
    v_goal, knee_max, sway_max = float(T["speed"]), float(T["midstance_knee_deg_max"]), float(T["sway_L_max"]) * float(C["robot"]["leg_m"])
    push_max, turn_max = float(T["robust_push_max_ns"]), float(T["turn_180_s_max"])
    g = group or next(k for k in summary["groups"] if not k.startswith("B0"))
    e, rb = summary["groups"][g], summary["robust"][g]
    bs = e["by_speed"]
    need = next((v for v in sorted(bs, key=float) if bs[v].get("speed") and not bs[v].get("fell") and bs[v]["speed"][0] >= v_goal), None)
    a = bs[need] if need else None
    under, above = [0, 0], [0, 0]
    for k, (fell, n) in rb["fell_by_push_ns"].items():
        lo, hi = (float(x) for x in k.split("~"))
        assert hi <= push_max + 1e-9 or lo >= push_max - 1e-9, f"밀기 구간 {k}이 기준 {push_max} N·s에 걸친다"
        tgt = under if hi <= push_max + 1e-9 else above
        tgt[0] += fell
        tgt[1] += n
    turn = (summary.get("turn") or {}).get(f"{g}@0.15@1.2") or {}
    sweep_fell, sweep_n = sum(x.get("fell", 0) for x in bs.values()), sum(x.get("n", 0) for x in bs.values())
    rows = [
        {"key": "speed", "name": f"실제 속도 {v_goal:.2f} m/s 이상", "value": None if a is None else round(a["speed"][0], 3), "limit": v_goal, "cmd": None if need is None else float(need),
         "ok": a is not None},
        {"key": "knee", "name": f"그때 지지 중간 무릎 {knee_max:.0f}° 이하", "value": None if a is None else round(a["midstance_knee_deg"][0], 1), "limit": knee_max,
         "ok": bool(a and a["midstance_knee_deg"][0] <= knee_max)},
        {"key": "sway", "name": f"그때 옆 흔들림 {1000 * sway_max:.1f} mm 이하", "value": None if a is None else round(1000 * a["sway"][0], 1), "limit": round(1000 * sway_max, 1),
         "ok": bool(a and a["sway"][0] <= sway_max)},
        {"key": "sweep", "name": "속도 스윕 넘어짐 0", "value": sweep_fell, "n": sweep_n, "limit": 0, "ok": sweep_fell == 0},
        {"key": "robust", "name": f"밀고 흔든 {rb['n']:,}회에서 {push_max:g} N·s 아래로 밀린 실행의 넘어짐 0", "value": under[0], "n": under[1], "limit": 0, "ok": under[0] == 0 and under[1] > 0},
        {"key": "turn", "name": f"걸으며 180° 방향 전환 {turn_max:g}초 이하", "value": turn.get("t_180"), "limit": turn_max, "ok": bool(turn.get("t_180") is not None and turn["t_180"] <= turn_max)},
    ]
    return {"group": g, "seeds": len(e.get("runs", [])), "rows": rows, "pass": all(r["ok"] for r in rows), "above": above,
            "targets": {"speed": v_goal, "knee_deg_max": knee_max, "sway_mm_max": round(1000 * sway_max, 1), "robust_push_max_ns": push_max, "turn_180_s_max": turn_max}}


def stage4_md(R: dict) -> str:
    L = ["| 기준 | 값 | 판정 |", "| --- | --- | --- |"]
    for r in R["rows"]:
        v = "–" if r["value"] is None else (f"{r['value']}/{r['n']}" if "n" in r else f"{r['value']}")
        if r["key"] == "speed" and r.get("cmd") is not None:
            v += f" m/s(명령 {r['cmd']:.2f} m/s)"
        L.append(f"| {r['name']} | {v} | {'통과' if r['ok'] else '미달'} |")
    L.append(f"| (적기만) {R['targets']['robust_push_max_ns']:g} N·s 위로 밀린 실행의 넘어짐 | {R['above'][0]}/{R['above'][1]} | – |")
    return "\n".join(L)


def g1_md(G: dict) -> str:
    """관문 G1 기준 표(md)."""
    from sim.walk.report_page import FOOT_KO
    from sim.walk.w2_report import md_table
    f = lambda x, d=2: "–" if x is None else f"{x:.{d}f}"
    cell = lambda a: "–" if a is None else f"{f(a['speed'], 3)} · {f(a['knee'], 1)} ± {f(a['knee_sd'], 1)} · {f(None if a['sway'] is None else 1000 * a['sway'], 1)}"
    yes = lambda b: "예" if b else "아니오"
    head = ["서보 구성", "발", "발 간격 (mm)", "씨앗", "명령 0.30 m/s일 때: 실제 속도 (m/s) · 지지 중간 무릎 (°) · 옆 흔들림 (mm)", "실제 0.30 m/s를 내는 가장 작은 명령 (m/s)",
            "그 명령에서: 실제 속도 · 무릎 · 옆 흔들림", "속도 스윕 넘어짐 (백래시 0.25° 판)", "무작위 1,000회 넘어짐 (백래시 없는 실행만)", "G1 기준(속도·무릎·옆 흔들림·스윕 넘어짐 0)", "무작위까지 넘어짐 0"]
    rows = []
    for g, r in sorted(G["combos"].items(), key=lambda kv: (kv[1]["option"], -kv[1]["spacing_mm"], kv[1]["foot"])):
        rb = "–" if r["robust_fell"] is None else f"{r['robust_fell']}/{r['robust_n']} ({r['robust_fell_nogear']}/{r['robust_n_nogear']})"
        miss = [n for k, n in (("speed", "속도"), ("knee", "무릎"), ("sway", "옆 흔들림"), ("fell_sweep", "넘어짐")) if not r["ok"][k] and (r["act"] or k in ("speed", "fell_sweep"))]   # 속도를 못 내면 무릎·옆 흔들림은 읽을 자리가 없다
        rows.append([r["option"], FOOT_KO.get(r["foot"], r["foot"]), r["spacing_mm"], r["seeds"], cell(r["cmd"]), f(r["act"]["cmd"]) if r["act"] else "없음(0.45까지)", cell(r["act"]),
                     f"{r['sweep_fell']}/{r['sweep_n']} ({r['sweep_bl_fell']})", rb, "통과" if r["pass"] else "미달 — " + "·".join(miss), "–" if r["robust_fell"] is None else yes(r["pass_robust"])])
    q = G["goal"]
    return (f"기준: 실제 속도 {q['speed']:.2f} m/s 이상 · 지지 중간 무릎 {q['knee_deg_max']:.0f}° 이하 · 옆 흔들림 9 mm 이하(다리 길이의 0.05배 = {q['sway_mm_max']:.1f} mm로 본다) · 넘어짐 0. "
            "값은 씨앗 평균(무릎은 ± 씨앗 표준편차).\n\n"
            + md_table(head, rows))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("squat", "table", "stage4"))
    ap.add_argument("--speed", default="0.30")
    ap.add_argument("--summary", default=None)               # 평가 요약 파일(없으면 docs/reports/walk_w2/summary.json) — W3 평가를 따로 합친 요약을 줄 때
    a = ap.parse_args()
    if a.cmd == "squat":
        squat()
    elif a.cmd == "stage4":                                      # 4단계 완료 기준과 견줌: --summary <마지막 정책의 평가 요약> → docs/reports/walk_final/criteria.json
        R = stage4(json.loads(open(a.summary, encoding="utf-8").read()))
        R["summary"] = Path(a.summary).name
        dst = ROOT / "docs" / "reports" / "walk_final" / "criteria.json"
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_text(json.dumps(R, ensure_ascii=False, indent=1), encoding="utf-8")
        print(stage4_md(R))
        print(f"[w3] 4단계 완료 기준: {'통과' if R['pass'] else '미달'} → {dst}")
    else:
        S = json.loads(open(a.summary, encoding="utf-8").read()) if a.summary else None
        T = table(S, v=a.speed)
        G = g1(S)
        if S is not None:                                        # 요약을 따로 준 때에도 W3 요약을 남긴다
            dst = ROOT / "docs" / "reports" / "walk_w3" / "summary.json"
            dst.parent.mkdir(parents=True, exist_ok=True)
            dst.write_text(json.dumps({**T, "g1": G}, ensure_ascii=False, indent=1), encoding="utf-8")
            print(f"[w3] 조합 {len(T['combos'])}개 → {dst}")
        (REP / "walk_w3_tables.md").write_text("## 관문 G1 기준으로\n\n" + g1_md(G) + "\n\n## 조합 표\n\n" + table_md(T) + "\n", encoding="utf-8")
        print(f"[w3] 표 → {REP / 'walk_w3_tables.md'}")


if __name__ == "__main__":
    main()
