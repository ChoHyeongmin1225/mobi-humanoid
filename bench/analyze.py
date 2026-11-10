"""벤치 결과 모으기 → 시뮬 params에 넣을 값 제안(bench/results/summary.md).

    python -m bench.analyze

- 발열: 60 °C에서 버틸 연속 토크(1차 온도 모델로 어림) ÷ 기준 전압 스톨 = actuation.continuous_frac 후보(모델별).
  XL430은 연속 한도 C(실온 25 °C 환산)와 bench/sim_ref.json(단계 3.3 R0) 판단 토크로 사용자 답 1(SPEC v1.4 10장)의
  판단을 한 줄로 내고, 무릎 토크마다 60 °C까지 걸리는 시간도 낸다.
- 속도: 전압마다 무부하 rpm → 전압 비례 가정(시뮬)과의 차, 부하 점으로 어림한 그 전압의 스톨.
- 백래시·정확도: wiggle·flip의 백래시, accuracy의 최대 오차·히스테리시스.
"""
from __future__ import annotations

import json
import statistics
from collections import defaultdict

from bench.common import RESULTS
from bench.servo_bus import MODELS, model_ref


def knee_decision(items, model):
    """사용자 답 1(SPEC v1.4 10장)의 판단을 한 줄로: 정지 버티기 결과의 연속 한도 C(실온 25 °C 환산, 가장 작은 값)와
    sim_ref.json 판단 토크(무게중심 오차 0 예측 90%)로."""
    import math
    from bench.heat import sim_ref, time_to_limit
    ref = sim_ref()
    j = ref.get("judge")
    if model != "xl430" or not j:
        return None
    hold = [(n, d) for n, d in items if d.get("duty", 1.0) >= 1.0 and d.get("cont_c_nm") and d.get("fit_tau_s")]
    if not hold:
        return None
    name, d = min(hold, key=lambda nd: nd[1]["cont_c_nm"])
    C, tau = d["cont_c_nm"], d["fit_tau_s"]
    k = (d["fit_tinf_c"] - d["ambient_c"]) / d["rms_nm"] ** 2           # °C/(N·m)²
    Jg, Jl, Js = j["gate_gait_nm"], j["low_gait_nm"], j["stand_nm"]
    margin = j["max_temp_c"] - j["ambient_ref_c"]
    t1 = time_to_limit(k * Jg ** 2, tau, Jg, Jg, margin)               # ① 25 °C에서 게이트 걸음새로 계속 걸을 때 60 °C까지
    ok1 = t1 is None or t1 >= j["walk_minutes_min"] * 60
    jeq = math.sqrt(j["walk_share"] * Jg ** 2 + (1 - j["walk_share"]) * Js ** 2)
    T2 = j["ambient_hot_c"] + k * jeq ** 2                            # ② 걷기 20%·서기 80%, 실온 30 °C 정상 온도
    ok2 = T2 < j["max_temp_c"]
    if C >= Jg:
        verdict = "무릎 XL430 + 게이트 걸음새(무릎 40°)"
    elif C >= Jl:
        verdict = "무릎 XL430 + 무릎 낮춘 걸음새(35°), 버틴 수는 단계 4 균형 제어로 61/64 이상"
    elif ok1 and ok2:
        verdict = "무릎 XL430 + 펌웨어 온도 감시(EVENT 4)로 보행 시간 제한"
    else:
        verdict = "무릎을 바꾼다(후보 XC430-W240 → XM430-W210 → W350, 사용자가 고름)"
    t1s = "계속 가능" if t1 is None else f"{t1 / 60:.1f}분"
    return (f"판단: C = {C:.3f} N·m({name}, 실온 25 °C 환산) — 게이트 {Jg:.3f}·낮춘 {Jl:.3f} N·m → **{verdict}** "
            f"(① 게이트 걸음새 계속 25 °C→60 °C {t1s}{' ✓' if ok1 else ' ✗'}, ② 걷기 20%·서기 80% 실온 30 °C 정상 {T2:.1f} °C"
            f"{' ✓' if ok2 else ' ✗'})")


def knee_table(items, model):
    """XL430 발열 결과마다: 연속 한도 C(25 °C 환산), R0 무릎 토크(sim_ref.json)를 계속 걸 때 실온에서 60 °C까지 시간."""
    from bench.heat import sim_eval_torques, time_to_limit
    pts = sim_eval_torques(model)
    if not pts:
        return [], []
    out = ["", "무릎 판단 재료(1차 온도 모델, 시험 시작 온도에서 60 °C까지 — 정지 버티기와 걸음처럼 결과를 따로):", "",
           "| 파일 | 방식 | 실온 | C(25 °C 환산) | " + " | ".join(f"{n} {x:.3f} N·m" for n, x in pts) + " |",
           "| --- | --- | --- | --- | " + " | ".join("---" for _ in pts) + " |"]
    for n, d in items:
        if not d.get("fit_tau_s") or d.get("fit_tinf_c") is None or d.get("temp_start_c") is None:
            continue
        rise = d["fit_tinf_c"] - d["temp_start_c"]
        margin = d["max_temp_c"] - d["temp_start_c"]
        cells = []
        for name, x in pts:
            tt = time_to_limit(rise, d["fit_tau_s"], d["rms_nm"], x, margin)
            cells.append("계속 가능" if tt is None else f"{tt / 60:.1f}분")
        kind = "정지" if d.get("duty", 1.0) >= 1.0 else f"걸음처럼(duty {d['duty']})"
        out.append(f"| {n} | {kind} | {d.get('ambient_c')} | {d.get('cont_c_nm')} | " + " | ".join(cells) + " |")
    line = knee_decision(items, model)
    sugg = [line] if line else []
    if line:
        out += ["", line]
    return out, sugg


def main():
    rows = defaultdict(list)
    for p in sorted(RESULTS.glob("*.json")):
        d = json.loads(p.read_text(encoding="utf-8"))
        rows[(d.get("test", p.name.split("_")[0]), d.get("model"))].append((p.name, d))
    out = ["# 벤치 결과 요약(자동 생성 — python -m bench.analyze)", ""]
    sugg = []
    for (test, model), items in sorted(rows.items(), key=lambda kv: (str(kv[0][1]), str(kv[0][0]))):
        out.append(f"## {model} — {test}")
        out.append("")
        if test == "heat":
            out.append("| 파일 | 토크(RMS) | 전압 | 60 °C까지 | 시작→끝 °C | 맞춘 정상 °C | 연속 토크 어림 | ÷ 기준 스톨 |")
            out.append("| --- | --- | --- | --- | --- | --- | --- | --- |")
            fr = []
            for n, d in items:
                out.append(f"| {n} | {d['rms_nm']} | {d['volt_v']} | {d['t_to_max_s']} s | {d['temp_start_c']}→{d['temp_end_c']} | "
                           f"{d['fit_tinf_c']} | {d['cont_torque_nm']} | {d['cont_frac_of_ref_stall']} |")
                if d.get("cont_frac_of_ref_stall"):
                    fr.append(d["cont_frac_of_ref_stall"])
            if fr:
                sugg.append(f"{model}: 연속(10초 RMS) 한도 비 actuation.continuous_frac ≈ {min(fr):.2f}(가장 낮은 값, 시뮬 지금 0.20)")
            kt, ks = knee_table(items, model)
            out += kt
            sugg += ks
        elif test == "speed":
            out.append("| 파일 | 종류 | 전압 | rpm | 시뮬(전압 비례) rpm | 토크 | 스톨 어림 | 시뮬 스톨 |")
            out.append("| --- | --- | --- | --- | --- | --- | --- | --- |")
            for n, d in items:
                out.append(f"| {n} | {d['what']} | {d['volt_v']} | {d['rpm']} | {d.get('model_rpm_at_volt')} | {d.get('torque_nm', '')} | "
                           f"{d.get('stall_est_nm', '')} | {d.get('model_stall_at_volt', '')} |")
            nl = [(d["volt_v"], d["rpm"]) for _, d in items if d["what"] == "noload" and d.get("rpm")]
            if len(nl) >= 2:
                k = statistics.mean(r / v for v, r in nl)
                ref = MODELS[model]["no_load_ref"]
                sugg.append(f"{model}: 무부하 rpm/V 평균 {k:.2f}(시뮬 {ref[0] / ref[1]:.2f}) — 다르면 actuators.{model}.no_load_rpm을 고친다")
        elif test == "backlash":
            out.append("| 파일 | 종류 | 결과 |")
            out.append("| --- | --- | --- |")
            for n, d in items:
                keep = {k: v for k, v in d.items() if k not in ("model", "id", "label", "what")}
                out.append(f"| {n} | {d['what']} | {keep} |")
            bl = [d["backlash_deg"] for _, d in items if d.get("what") == "flip" and d.get("backlash_deg") is not None]
            if bl:
                sugg.append(f"{model}: 백래시 {max(bl):.2f}°(시뮬 (B) 감속 0.5°는 벨트 쪽 값 — 서보 안 백래시는 따로)")
        out.append("")
    out += ["## 시뮬에 넣을 값 제안", ""] + [f"- {s}" for s in sugg] + [""]
    RESULTS.mkdir(parents=True, exist_ok=True)
    (RESULTS / "summary.md").write_text("\n".join(out), encoding="utf-8")
    print("\n".join(out))


if __name__ == "__main__":
    main()
