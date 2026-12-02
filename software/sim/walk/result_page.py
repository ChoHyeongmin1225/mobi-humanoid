"""보행 결과 보고서 페이지(Artifact) — 조건 B0~B5·변형·W3(하드웨어 조합)를 '무엇 · 설계 · 결과 · 영상'으로, 진행한 순서대로 정리한 읽기용 페이지.

    python -m sim.walk.result_page          # → out/walk_result/index.html (+ vid/, files.json, preview.html)

원본(글·모양·동작)은 web/walk_result/index.html이다. 숫자는 여기서 W2 요약(docs/reports/walk_w2/summary.json)과 속도 스윕 결과
(out/reports/walk_w2_sweep.json — 씨앗마다의 값)에서 뽑아 원본의 {{이름}} 자리에 끼운다 — 숫자를 손으로 옮겨 치지 않는다.
W3 단계와 관문 G1 표는 docs/reports/walk_w3/summary.json(python -m sim.walk.w3 table)과 effects.json(python -m sim.walk.w3_report)에서 온다.
영상은 '보행 개발 보고' 페이지가 찍어 둔 것(out/walk_report/vid, python -m sim.walk.video)에서 고른 것만 복사한다.
사용자 요청(2026-11-16): '보행 개발 보고는 보기 힘들다 — B0는 무엇이고, 어떻게 설계했고, 결과는 무엇이고, 영상으로는 이렇게 확인한다'를 순서대로.
"""
from __future__ import annotations

import html
import json
import re
import shutil
import time
from pathlib import Path

from cad import ROOT

SRC = ROOT / "software" / "web" / "walk_result" / "index.html"
OUT = ROOT / "out" / "walk_result"
SUMMARY = ROOT / "docs" / "reports" / "walk_w2" / "summary.json"
SWEEP = ROOT / "out" / "reports" / "walk_w2_sweep.json"
VID = ROOT / "out" / "walk_report" / "vid"
W3_SUMMARY = ROOT / "docs" / "reports" / "walk_w3" / "summary.json"      # 조합 표 + 관문 G1 기준(조합 평균)
W3_EFFECTS = ROOT / "docs" / "reports" / "walk_w3" / "effects.json"      # 정책 하나하나의 값 + 요인 효과(씨앗 차이와 견준 것)
REPORTS = ROOT / "docs" / "reports"                                    # 관문 G1 뒤 단계의 표는 보고서 md에서 그대로 가져온다({{md:walk_final#3:1}})
FINAL = ROOT / "out" / "reports" / "walk_w2_summary_final_B5_plate_R3.json"     # 마지막 정책(설계 발판, 기본 조건)의 평가 요약

# 짧은 이름 → 요약의 묶음 이름. 글의 {{b5r.knee030}} 같은 자리가 이 이름을 쓴다
ALIAS = {"b0s": "B0_flat_spec", "b0": "B0_flat_sysid", "b1": "B1_flat_R3",
         "b2f": "B2_flat_R3", "b2r": "B2_rocker_R3", "b3f": "B3_flat_R3", "b3r": "B3_rocker_R3",
         "b4f": "B4_flat_R3", "b4r": "B4_rocker_R3", "b5f": "B5_flat_R3", "b5r": "B5_rocker_R3",
         "h3m": "B4_rocker_R3_h3m1", "h3p": "B4_rocker_R3_h3p1", "h5a": "B3_flat_R3_h5x08", "h5b": "B3_flat_R3_h5x06",
         "facer": "B5_rocker_R3_facew1", "facef": "B3_flat_R3_facew1", "armc": "B5_rocker_R3_armc"}
LABEL = {"b0s": "B0 · 사양서 값 서보", "b0": "B0 · 실물 값 서보", "b1": "B1 · 평발", "b2f": "B2 · 평발", "b2r": "B2 · 굴림 발", "b3f": "B3 · 평발", "b3r": "B3 · 굴림 발",
         "b4f": "B4 · 평발", "b4r": "B4 · 굴림 발", "b5f": "B5 · 평발", "b5r": "B5 · 굴림 발"}
COND = {"b0s": "b0", "b0": "b0", "b1": "b1", "b2f": "b2", "b2r": "b2", "b3f": "b3", "b3r": "b3", "b4f": "b4", "b4r": "b4", "b5f": "b5", "b5r": "b5"}
# 견주기 그림의 지표: (요약의 열, 이름, 단위, 곱, 소수 자리, 좋은 쪽)
METRICS = (("speed", "실제 속도", "m/s", 1.0, 2, "명령한 속도에 가까울수록"), ("midstance_knee_deg", "지지 중간 무릎", "°", 1.0, 1, "10° 아래가 편 무릎"),
           ("cot", "이동 비용", "", 1.0, 2, "작을수록 적은 에너지"), ("fall_ratio", "낙하 비율", "", 1.0, 2, "사람은 0.49"),
           ("face_w_rms_dps", "얼굴 각속도", "°/s", 1.0, 1, "작을수록 화면이 덜 흔들림"), ("sway", "옆 흔들림", "mm", 1000.0, 1, "관문 기준 9 mm 아래"))
STRAIGHT_DEG = 10.0                    # '편 무릎'의 문턱(문서의 H2 조건)
H2_SPEEDS = (0.20, 0.25, 0.30)         # H2를 읽는 명령 속도
DIRS = ("front", "back", "left", "right")
# W3: 조합 그림과 요인 표에 쓰는 값 — (effects.json의 열쇠, 이름, 단위, 소수 자리, 풀이). 속도에 따라 바뀌는 값은 실제 0.30 m/s 자리에서 읽은 것
W3_METRICS = (("top", "가장 빠른 속도", "m/s", 3, "넘어지지 않고 낸 가장 빠른 실제 속도. 클수록 좋다"), ("cot", "이동 비용", "", 2, "실제 0.30 m/s에서. 작을수록 적은 에너지로 간다"),
              ("knee", "지지 중간 무릎", "°", 1, "실제 0.30 m/s에서. 10° 아래가 편 무릎"), ("face_a", "얼굴 가속도", "m/s²", 2, "실제 0.30 m/s에서 머리(폰)가 받는 가속도의 RMS. 작을수록 덜 흔들린다"),
              ("fell_pct", "무작위 넘어짐", "%", 1, "밀고 흔든 실행 가운데 넘어진 비율"), ("push_min", "밀림 회복", "N·s", 2, "걷는 중 가장 약한 방향에서 버티는 충격량. 클수록 잘 버틴다"),
              ("rms_hip_pitch", "고관절 피치 부하", "", 2, "실제 0.30 m/s에서 고관절 피치 서보의 토크 RMS ÷ 연속 한도. 1 아래여야 오래 걸어도 달아오르지 않는다(한도는 스톨의 20%로 둔 가정)"),
              ("rms_ankle_pitch", "발목 피치 부하", "", 2, "실제 0.30 m/s에서 발목 피치 서보의 토크 RMS ÷ 연속 한도. 1 아래여야 오래 걸어도 달아오르지 않는다(한도는 가정)"))
W3_OPTIONS, W3_FEET, W3_SPACINGS = ("R3", "W1", "W2"), ("flat", "rocker", "toe"), (83, 66)
W3_OPT_KO = {"R3": "R3 지금 서보", "W1": "W1 고관절 피치를 빠른 서보로", "W2": "W2 무릎까지 빠른 서보로"}
W3_FOOT_KO = {"flat": "평발", "rocker": "굴림 발", "toe": "앞꿈치 굴림"}
W3_CONTRAST = {("option", "W1"): "W1", ("option", "W2"): "W2", ("foot", "rocker"): "rocker", ("foot", "toe"): "toe", ("spacing", 66): "s66"}     # 차의 짧은 이름({{w3.top.d.W1}})


def _f(x, d=2):
    return "–" if x is None else f"{x:.{d}f}"


def _signed(x, d=2):
    return "–" if x is None else f"{x:+.{d}f}".replace("-", "−")


def collect() -> tuple[dict, dict]:
    """(그림에 쓰는 자료 D, 글 자리에 끼우는 값 V)."""
    S = json.loads(SUMMARY.read_text(encoding="utf-8"))
    rows = [r for r in json.loads(SWEEP.read_text(encoding="utf-8"))["rows"] if r["model"] == "judge"]
    per = {}
    for r in rows:
        per.setdefault(r["group"], {}).setdefault(r["run"], {})[round(float(r["vx"]), 2)] = r
    G, R, P, ST, T = S["groups"], S.get("robust") or {}, S.get("push") or {}, S.get("stand") or {}, S.get("turn") or {}
    D = {"metrics": [{"key": k, "name": n, "unit": u, "digits": dg, "hint": h} for k, n, u, _sc, dg, h in METRICS], "groups": {}, "seeds": {}}
    V = {"stamp": time.strftime("%Y-%m-%d %H:%M"), "walk_version": str(S.get("walk_version"))}
    for a, g in ALIAS.items():
        e = G[g]
        bs = e["by_speed"]

        def at(v, key, scale=1.0, bs=bs):
            x = (bs.get(f"{v:.2f}") or {}).get(key)
            return None if not x else x[0] * scale
        V[f"{a}.n"] = str(len(e.get("runs") or []) or 1)
        V[f"{a}.top"] = _f(max((x["speed"][0] for x in bs.values() if x.get("speed") and not x.get("fell")), default=None), 2)    # 넘어지지 않고 낸 가장 빠른 실제 속도(씨앗 평균)
        for v in (0.10, 0.15, 0.20, 0.25, 0.30, 0.35, 0.40, 0.45):
            t = f"{int(round(v * 100)):03d}"
            V[f"{a}.v{t}"] = _f(at(v, "speed"), 2)
            V[f"{a}.v{t}_3"] = _f(at(v, "speed"), 3)
            V[f"{a}.knee{t}"] = _f(at(v, "midstance_knee_deg"), 1)
            V[f"{a}.knee{t}_0"] = _f(at(v, "midstance_knee_deg"), 0)
            V[f"{a}.swing{t}"] = _f(at(v, "swing_knee_peak_deg"), 0)
            V[f"{a}.cot{t}"] = _f(at(v, "cot"), 2)
            V[f"{a}.fall{t}"] = _f(at(v, "fall_ratio"), 2)
            V[f"{a}.fall{t}_3"] = _f(at(v, "fall_ratio"), 3)
            V[f"{a}.face{t}"] = _f(at(v, "face_w_rms_dps"), 1)
            V[f"{a}.sway{t}"] = _f(at(v, "sway", 1000.0), 1)
            V[f"{a}.sway{t}_0"] = _f(at(v, "sway", 1000.0), 0)
            V[f"{a}.roll{t}"] = _f(at(v, "trunk_roll_amp_deg"), 2)
            V[f"{a}.steplen{t}"] = _f(at(v, "step_length_L"), 2)
            V[f"{a}.steptime{t}"] = _f(at(v, "step_time"), 2)
            V[f"{a}.armlag{t}"] = _f(at(v, "arm_lag_ratio", 100.0), 0)
            V[f"{a}.armamp{t}"] = _f(at(v, "arm_amp_deg"), 0)
        rb = R.get(g)
        V[f"{a}.fell"] = "–" if not rb else str(rb["fell"])
        V[f"{a}.fell_bl"] = "–" if not rb else str(rb.get("fell_backlash", 0))
        pp = P.get(g)
        weak = None if not pp else min(pp[d][0] for d in DIRS)
        V[f"{a}.weak"] = _f(weak, 2)
        for d in DIRS:
            V[f"{a}.push_{d}"] = _f(pp[d][0] if pp else None, 2)
            V[f"{a}.pushmed_{d}"] = _f(pp[d][1] if pp else None, 2)
            V[f"{a}.stand_{d}"] = _f(ST[g][d][0] if g in ST else None, 2)
        tt = T.get(f"{g}@0.15@1.2")
        V[f"{a}.turn"] = _f(tt["t_180"] if tt else None, 1)
        # 씨앗마다: H2를 읽는 속도에서의 지지 중간 무릎
        seeds = []
        for run in sorted(per.get(g, {})):
            m = re.search(r"_s(\d+)", run)
            d = per[g][run]
            ks = [d[v]["midstance_knee_deg"] for v in H2_SPEEDS if v in d and not d[v]["fell"] and d[v].get("midstance_knee_deg") is not None]
            if not m or len(ks) < len(H2_SPEEDS):
                continue
            seeds.append({"seed": int(m.group(1)), "lo": round(min(ks), 1), "hi": round(max(ks), 1), "mid": round(sum(ks) / len(ks), 1), "straight": max(ks) <= STRAIGHT_DEG,
                          "v040": round(d[0.40]["speed"], 3) if 0.40 in d and not d[0.40]["fell"] else None})
        if seeds:
            k = sum(1 for s in seeds if s["straight"])
            V[f"{a}.straight"] = f"{k}/{len(seeds)}"
            V[f"{a}.straight_k"] = str(k)
            V[f"{a}.v040_lo"] = _f(min(s["v040"] for s in seeds if s["v040"] is not None), 2)
            V[f"{a}.v040_hi"] = _f(max(s["v040"] for s in seeds if s["v040"] is not None), 2)
            V[f"{a}.knee_lo"] = _f(min(s["lo"] for s in seeds), 0)
            V[f"{a}.knee_hi"] = _f(max(s["hi"] for s in seeds), 0)
        if a in LABEL:
            D["groups"][a] = {"label": LABEL[a], "cond": COND[a], "foot": e["foot"], "n": len(e.get("runs") or []) or 1,
                              "by": {k: [[float(v), round(x[k][0] * sc, 4), round(x[k][1] * sc, 4)] for v, x in sorted(bs.items(), key=lambda q: float(q[0])) if k in x and not x.get("fell")]
                                     for k, _n, _u, sc, _d, _h in METRICS}}
            if seeds and COND[a] in ("b2", "b3", "b4", "b5"):
                D["seeds"][a] = seeds
    for c in ("b2", "b3", "b4", "b5"):                        # 조건마다(두 발 합쳐) 무릎을 편 씨앗 수
        k = sum(int(V[f"{c}{f}.straight_k"]) for f in "fr")
        n = sum(len(D["seeds"][f"{c}{f}"]) for f in "fr")
        V[f"{c}.straight"] = f"{k}/{n}"
    V["n_policies"] = str(sum(len(e.get("runs") or []) for g, e in G.items() if "@" not in g and not g.startswith("B0")))
    V["n_robust"] = f"{sum(r['n'] for r in R.values()):,}"
    V["b5r.cot_vs_b5f"] = f"{100 * (G['B5_flat_R3']['by_speed']['0.30']['cot'][0] / G['B5_rocker_R3']['by_speed']['0.30']['cot'][0] - 1):.0f}"
    V["b4r.cot_vs_b4f"] = f"{100 * (G['B4_flat_R3']['by_speed']['0.30']['cot'][0] / G['B4_rocker_R3']['by_speed']['0.30']['cot'][0] - 1):.0f}"
    collect_w3(D, V)
    collect_final(V)
    return D, V


def _w3() -> tuple[dict, dict]:
    return json.loads(W3_SUMMARY.read_text(encoding="utf-8")), json.loads(W3_EFFECTS.read_text(encoding="utf-8"))


def collect_w3(D: dict, V: dict) -> None:
    """W3(하드웨어 조합): 그림 자료 D["w3"](조합마다 씨앗 하나하나의 값)와 글 자리 값 V["w3.…"](요인의 수준 평균, 기준 수준과의 차와 95% 반폭, G1 통과 수)."""
    S3, E = _w3()
    P, EF = E["policies"], E["effects"]
    combos = []
    for f in W3_FEET:
        for s in W3_SPACINGS:
            for o in W3_OPTIONS:
                ps = sorted((p for p in P.values() if (p["option"], p["foot"], p["spacing"]) == (o, f, s)), key=lambda p: p["seed"])
                combos.append({"o": o, "f": f, "s": s, "seeds": [{"seed": p["seed"], **{k: round(p[k], 4) for k, *_ in W3_METRICS if p.get(k) is not None}} for p in ps]})
    D["w3"] = {"metrics": [{"key": k, "name": n, "unit": u, "digits": d, "hint": h} for k, n, u, d, h in W3_METRICS], "combos": combos,
               "names": {"o": W3_OPT_KO, "f": W3_FOOT_KO}}
    V["w3.n_policies"] = str(len(P))
    V["w3.n_new"] = str(sum(1 for c in combos if len(c["seeds"]) <= 2 for _ in c["seeds"]))
    V["w3.n_combos"] = str(sum(1 for c in combos if c["seeds"]))
    for key, e in EF.items():
        if not e:
            continue
        d = next((dg for k, _n, _u, dg, _h in W3_METRICS if k == key), 2)
        V[f"w3.{key}.seed_sd"] = _f(e.get("seed_sd"), d)
        for fac, lv in e["levels"].items():
            for name, x in lv.items():
                V[f"w3.{key}.{name}"] = _f((x or {}).get("mean"), d)
        for c in e["contrasts"]:
            cid = W3_CONTRAST.get((c["factor"], c["level"]))
            if cid:
                V[f"w3.{key}.d.{cid}"] = _signed(c["diff"], d)
                V[f"w3.{key}.h.{cid}"] = _f(c["half"], d)
    G = S3["g1"]["combos"]
    V["w3.g1_pass"] = f"{sum(1 for r in G.values() if r['pass'])}/{len(G)}"
    V["w3.g1_robust"] = f"{sum(1 for r in G.values() if r['pass_robust'])}/{len(G)}"
    V["w3.robust_n"] = f"{sum(r['robust_n'] or 0 for r in G.values()):,}"
    V["w3.robust_fell"] = str(sum(r["robust_fell"] or 0 for r in G.values()))
    V["w3.robust_fell_nogear"] = str(sum(r["robust_fell_nogear"] or 0 for r in G.values()))
    cost = {o: next((r for r in S3["combos"].values() if r["option"] == o), {}) for o in W3_OPTIONS}
    V["w3.cost_usd"] = _f(cost["W1"].get("price_diff_usd"), 0)
    V["w3.goal_sway"] = _f(S3["g1"]["goal"]["sway_mm_max"], 1)


def _w3_cell(e: dict | None, fac: str, lv, digits: int) -> str:
    """요인 표의 한 칸: 수준 평균 + (기준 수준이 아니면) 기준과의 차. 차가 95% 반폭보다 크면 굵게."""
    if not e:
        return "<td>–</td>"
    x = (e["levels"][fac].get(str(lv)) or {}).get("mean")
    c = next((c for c in e["contrasts"] if c["factor"] == fac and str(c["level"]) == str(lv)), None)
    small = "" if c is None else f'<small class="d{" sig" if c["beyond_seed"] else ""}">{_signed(c["diff"], digits)}</small>'
    return f"<td>{_f(x, digits)}{small}</td>"


def w3_levels_table() -> str:
    """요인의 수준마다 평균(조합 평균을 같은 무게로) + 기준 수준과의 차."""
    _S3, E = _w3()
    EF = E["effects"]
    hd = '<th scope="col"></th>' + "".join(f'<th scope="col">{html.escape(n)}<small>{html.escape(u) if u else "÷ 연속 한도" if k.startswith("rms_") else "&nbsp;"}</small></th>' for k, n, u, _d, _h in W3_METRICS)
    body = []
    rows = (("option", "서보 구성", W3_OPTIONS, {"R3": ("R3", "지금 서보 · 기준"), "W1": ("W1", "고관절 피치를 빠른 서보로"), "W2": ("W2", "무릎까지 빠른 서보로")}),
            ("foot", "발", W3_FEET, {"flat": ("평발", "지금 발 · 기준"), "rocker": ("굴림 발", "뒤꿈치·앞꿈치 둥글림"), "toe": ("앞꿈치 굴림", "앞꿈치만 둥글림")}),
            ("spacing", "발 간격", W3_SPACINGS, {83: ("83 mm", "지금 · 기준"), 66: ("66 mm", "발판을 안쪽으로")}))
    for fac, title, lvs, names in rows:
        body.append(f'<tr class="grp"><th scope="colgroup" colspan="{len(W3_METRICS) + 1}">{title}</th></tr>')
        for lv in lvs:
            body.append(f'<tr><th scope="row">{html.escape(names[lv][0])}<small>{html.escape(names[lv][1])}</small></th>' + "".join(_w3_cell(EF.get(k), fac, lv, d) for k, _n, _u, d, _h in W3_METRICS) + "</tr>")
    return f'<div class="scroll"><table class="res eff"><thead><tr>{hd}</tr></thead><tbody>{"".join(body)}</tbody></table></div>'


def w3_g1_table() -> str:
    """관문 G1 기준을 조합마다: 실제 0.30 m/s를 내는 가장 작은 명령에서의 무릎·옆 흔들림, 넘어짐(속도 스윕 / 무작위 1,000회), 통과 여부."""
    S3, _E = _w3()
    G = S3["g1"]["combos"]
    head = (("", ""), ("씨앗", ""), ("0.30 m/s를 내는 명령", "m/s"), ("지지 중간 무릎", "그 명령에서, °"), ("옆 흔들림", "그 명령에서, mm"), ("넘어짐", "속도 스윕"), ("넘어짐", "밀고 흔든 1,000회"), ("속도·무릎·옆 흔들림", "+ 스윕 넘어짐 0"))
    body = []
    for o in W3_OPTIONS:
        for s in W3_SPACINGS:
            for f in W3_FEET:
                r = next((x for x in G.values() if (x["option"], x["foot"], x["spacing_mm"]) == (o, f, s)), None)
                if r is None:
                    continue
                a = r["act"]
                miss = [n for k, n in (("speed", "속도"), ("knee", "무릎"), ("sway", "옆 흔들림"), ("fell_sweep", "넘어짐")) if not r["ok"][k] and (a or k in ("speed", "fell_sweep"))]
                verdict = '<span class="tag done">통과</span>' if r["pass"] else f'<span class="tag bad">미달</span> {html.escape("·".join(miss))}'
                cells = [str(r["seeds"]), "없음" if not a else _f(a["cmd"], 2), "–" if not a else _f(a["knee"], 1).replace("-", "−"), "–" if not a or a["sway"] is None else _f(1000 * a["sway"], 1),
                         f"{r['sweep_fell']}/{r['sweep_n']}", "–" if r["robust_fell"] is None else f"{r['robust_fell']}/{r['robust_n']}"]
                if r["robust_fell"] == 0:                              # 밀고 흔든 1,000회에서도 한 번도 넘어지지 않은 조합은 표시한다
                    cells[-1] = f'<span class="tag done">{cells[-1]}</span>'
                body.append(f'<tr><th scope="row">{o} · {W3_FOOT_KO[f]} · {s} mm</th>' + "".join(f"<td>{c}</td>" for c in cells) + f'<td class="v">{verdict}</td></tr>')
    hd = "".join(f'<th scope="col">{html.escape(h)}{f"<small>{html.escape(u)}</small>" if u else ""}</th>' for h, u in head)
    return f'<div class="scroll"><table class="res g1"><thead><tr>{hd}</tr></thead><tbody>{"".join(body)}</tbody></table></div>'


# ---------------------------------------------------------------- 결과 표(단계마다 같은 칸)
def _dots(txt: str, cond: str) -> str:
    """'4/5' → 채운 점 넷 + 빈 점 하나(씨앗마다 하나)."""
    if "/" not in txt:
        return "–"
    k, n = (int(x) for x in txt.split("/"))
    return f'<span class="seeds" aria-hidden="true">{"".join(f"""<i class="{"on " if i < k else ""}c-{cond}"></i>""" for i in range(n))}</span><span class="num">{k}/{n}</span>'


def result_table(V: dict, rows: list) -> str:
    """rows = [(짧은 이름, 줄 이름, 읽는 명령 속도)] → 단계의 '결과' 표. 칸은 모든 단계가 같다."""
    head = ("", "가장 빠른 속도", "지지 중간 무릎", "무릎을 편 씨앗", "이동 비용", "낙하 비율", "얼굴 각속도", "1,000회 중 넘어짐", "밀림 회복")
    unit = ("", "m/s", "°", "", "", "", "°/s", "번", "N·s")
    body = []
    for a, name, v in rows:
        t = f"{int(round(v * 100)):03d}"
        cells = [V[f"{a}.top"], V[f"{a}.knee{t}"], _dots(V.get(f"{a}.straight", "–"), COND.get(a, "base")), V[f"{a}.cot{t}"], V[f"{a}.fall{t}"], V[f"{a}.face{t}"], V[f"{a}.fell"], V[f"{a}.weak"]]
        body.append(f'<tr><th scope="row"><span class="dot c-{COND.get(a, "base")}"></span>{html.escape(name)}<small>명령 {v:.2f} m/s에서</small></th>' + "".join(f"<td>{c}</td>" for c in cells) + "</tr>")
    hd = "".join(f'<th scope="col">{html.escape(h)}{f""" <span class="u">({html.escape(u)})</span>""" if u else ""}</th>' for h, u in zip(head, unit))
    return f'<div class="scroll"><table class="res"><thead><tr>{hd}</tr></thead><tbody>{"".join(body)}</tbody></table></div>'


def collect_final(V: dict) -> None:
    """마지막 정책(설계 발판 · 조건 B5 · 기본 조건)의 값: {{fin.top}} 등. 요약이 없으면(평가 전) 넣지 않는다 — 원본이 그 값을 쓰면 build가 알려 준다."""
    if not FINAL.exists():
        return
    S = json.loads(FINAL.read_text(encoding="utf-8"))
    g = next(k for k in S["groups"] if not k.startswith("B0"))
    e, rb, pp, st = S["groups"][g], S["robust"][g], S["push"][g], S["stand"][g]
    bs = e["by_speed"]
    V["fin.n"] = str(len(e["runs"]))
    V["fin.top"] = _f(e["top_actual"], 2)
    for v in (0.20, 0.30, 0.35, 0.45):
        t, x = f"{int(round(v * 100)):03d}", bs[f"{v:.2f}"]
        V[f"fin.v{t}"] = _f(x["speed"][0], 2)
        V[f"fin.v{t}_3"] = _f(x["speed"][0], 3)
        V[f"fin.knee{t}"] = _f(x["midstance_knee_deg"][0], 1)
        V[f"fin.sway{t}"] = _f(1000.0 * x["sway"][0], 1)
        V[f"fin.cot{t}"] = _f(x["cot"][0], 2)
        V[f"fin.fall{t}"] = _f(x["fall_ratio"][0], 2)
    V["fin.fell"] = str(rb["fell"])
    V["fin.fell_n"] = f"{rb['n']:,}"
    bp = rb.get("fell_by_push_ns") or {}
    V["fin.fell_under"] = str(sum(v[0] for k, v in bp.items() if float(k.split("~")[1]) <= 0.8 + 1e-9))
    V["fin.n_under"] = str(sum(v[1] for k, v in bp.items() if float(k.split("~")[1]) <= 0.8 + 1e-9))
    V["fin.weak"] = _f(min(pp[d][0] for d in DIRS), 2)
    V["fin.push_back"] = _f(pp["back"][0], 2)
    V["fin.stand_min"] = _f(min(st[d][0] for d in DIRS), 2)
    V["fin.turn"] = _f((S["turn"].get(f"{g}@0.15@1.2") or {}).get("t_180"), 2)
    V["fin.turn0"] = _f((S["turn"].get(f"{g}@0.00@1.2") or {}).get("t_180"), 2)


# ---------------------------------------------------------------- 보고서 md의 표·그림
def _md_inline(t: str) -> str:
    t = html.escape(t.strip())
    t = re.sub(r"\*\*(.+?)\*\*", r"<b>\1</b>", t)
    return re.sub(r"`([^`]+)`", r"<code>\1</code>", t)


def md_table(ref: str, cls: str = "res") -> str:
    """보고서 md의 표 하나를 HTML로. ref = '<보고서 이름>#<절 번호>:<그 절 안에서 몇 번째 표>'(예: walk_foot_plate#11:2, walk_final#3-1:1).
    숫자를 페이지 원본에 옮겨 적지 않고 보고서의 것을 그대로 쓴다(보고서를 고치면 페이지도 바뀐다)."""
    name, rest = ref.split("#")
    sec, idx = rest.split(":")
    cur, k, rows, intab = None, 0, None, False
    for ln in (REPORTS / f"{name}.md").read_text(encoding="utf-8").split("\n"):
        m = re.match(r"^#{2,3} ([0-9]+(?:-[0-9]+)?)\.", ln)
        if m:
            cur, k = m.group(1), 0
        t = ln.strip().startswith("|")
        if t and not intab:
            k += 1
            if cur == sec and k == int(idx):
                rows = []
        if t and rows is not None and cur == sec and k == int(idx):
            rows.append([c for c in ln.strip().strip("|").split("|")])
        intab = t
    assert rows and len(rows) >= 3, f"표를 못 찾음: {ref}"
    head, body = rows[0], rows[2:]
    hd = "".join(f'<th scope="col">{_md_inline(c)}</th>' for c in head)
    bd = "".join("<tr>" + f'<th scope="row">{_md_inline(r[0])}</th>' + "".join(f"<td>{_md_inline(c)}</td>" for c in r[1:]) + "</tr>" for r in body)
    return f'<div class="scroll"><table class="{cls}"><thead><tr>{hd}</tr></thead><tbody>{bd}</tbody></table></div>'


TABLES = {"b0": [("b0", "실물 값 서보", 0.10), ("b0s", "사양서 값 서보", 0.10)], "b1": [("b1", "평발", 0.30)],
          "b2": [("b2f", "평발", 0.30), ("b2r", "굴림 발", 0.30)], "b3": [("b3f", "평발", 0.30), ("b3r", "굴림 발", 0.30)],
          "b4": [("b4f", "평발", 0.30), ("b4r", "굴림 발", 0.30)], "b5": [("b5f", "평발", 0.30), ("b5r", "굴림 발", 0.30)]}
TABLES["all"] = [(a, LABEL[a], 0.10 if a.startswith("b0") else 0.30) for a in ("b0", "b0s", "b1", "b2f", "b2r", "b3f", "b3r", "b4f", "b4r", "b5f", "b5r")]


# ---------------------------------------------------------------- 영상
def clip(name: str, caption: str | None = None) -> str:
    """찍어 둔 영상 하나의 <figure>. 영상 파일과 포스터는 build가 out/walk_result/vid로 복사한다."""
    d = json.loads((VID / f"{name}.json").read_text(encoding="utf-8"))
    if d.get("stage") == "4-1":                               # 단계 4-1 영상(sim.sil.video): 속도 칸 없이 설명만
        return (f'<figure class="clip" data-clip="{html.escape(name)}"><video controls preload="none" playsinline muted loop poster="vid/{html.escape(d["poster"])}" src="vid/{html.escape(d["file"])}"></video>'
                f'<figcaption><span class="dot c-b5"></span><b>{html.escape(caption or d.get("caption") or d["title"])}</b></figcaption></figure>')
    cap = caption or f"명령 {d['vx']:.2f} m/s"
    mf = re.fullmatch(r"(flat|rocker|toe)(\d+)?", str(d.get("foot") or ""))
    if mf:
        foot = W3_FOOT_KO[mf.group(1)] + (f" · {mf.group(2)} mm" if mf.group(2) else "")
    else:                                                     # 설계 발판·발판 후보(관문 G1 뒤)
        from sim.walk import video
        foot = video.FOOT_KO.get(str(d.get("foot") or ""), "")
    real = "" if d.get("wz") else f'<span class="num">실제 {d["speed"]:.2f} m/s</span>'
    return (f'<figure class="clip" data-clip="{html.escape(name)}"><video controls preload="none" playsinline muted loop poster="vid/{html.escape(d["poster"])}" src="vid/{html.escape(d["file"])}"></video>'
            f'<figcaption><span class="dot c-{str(d.get("cond", "base")).lower()}"></span><b>{html.escape(cap)}</b><span class="foot">{foot}</span>{real}</figcaption></figure>')


def build() -> Path:
    D, V = collect()
    page = SRC.read_text(encoding="utf-8")
    used = []

    def put_clip(m):
        used.append(m.group(1))
        return clip(m.group(1), m.group(2))
    page = re.sub(r"\{\{clip:([A-Za-z0-9_]+)(?:\|([^}]*))?\}\}", put_clip, page)
    page = re.sub(r"\{\{md:([a-z0-9_]+#[0-9-]+:[0-9]+)(?:\|([a-z ]+))?\}\}", lambda m: md_table(m.group(1), m.group(2) or "res"), page)
    imgs = []

    def put_img(m):
        src = REPORTS / m.group(1)
        imgs.append(src)
        return f'<figure class="shot"><img src="img/{src.name}" alt="{html.escape(m.group(2) or "")}" loading="lazy"></figure>'
    page = re.sub(r"\{\{img:([A-Za-z0-9_./-]+)(?:\|([^}]*))?\}\}", put_img, page)
    custom = {"w3levels": w3_levels_table, "w3g1": w3_g1_table}
    page = re.sub(r"\{\{table:([a-z0-9]+)\}\}", lambda m: custom[m.group(1)]() if m.group(1) in custom else result_table(V, TABLES[m.group(1)]), page)
    page = page.replace("{{DATA}}", json.dumps(D, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/"))
    missing = sorted({k for k in re.findall(r"\{\{([^{}]+)\}\}", page) if k not in V})
    assert not missing, f"원본이 모르는 값을 쓴다: {missing}"
    page = re.sub(r"\{\{([^{}]+)\}\}", lambda m: html.escape(V[m.group(1)]), page)
    (OUT / "vid").mkdir(parents=True, exist_ok=True)
    files = []
    for n in sorted(set(used)):
        d = json.loads((VID / f"{n}.json").read_text(encoding="utf-8"))
        for f in (d["file"], d["poster"]):
            shutil.copy2(VID / f, OUT / "vid" / f)
            files.append(f"vid/{f}")
    for p in (OUT / "vid").iterdir():                         # 고르지 않은 영상은 지운다(다시 올릴 목록과 맞춘다)
        if f"vid/{p.name}" not in files:
            p.unlink()
    (OUT / "img").mkdir(parents=True, exist_ok=True)
    for src in imgs:                                          # 보고서의 그림(docs/reports/…)
        shutil.copy2(src, OUT / "img" / src.name)
        files.append(f"img/{src.name}")
    (OUT / "index.html").write_text(page, encoding="utf-8")
    (OUT / "files.json").write_text(json.dumps(files, ensure_ascii=False, indent=1), encoding="utf-8")
    (OUT / "preview.html").write_text('<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">'
                                      "<style>body{margin:0;font:14px system-ui}img{max-width:100%}[hidden]{display:none!important}</style></head><body>" + page + "</body></html>", encoding="utf-8")
    size = sum((OUT / f).stat().st_size for f in files) + len(page.encode())
    print(f"[result] {OUT / 'index.html'} — 영상 {len(set(used))}개, 파일 {len(files) + 1}개, 합계 {size / 1e6:.1f} MB")
    return OUT / "index.html"


if __name__ == "__main__":
    build()
