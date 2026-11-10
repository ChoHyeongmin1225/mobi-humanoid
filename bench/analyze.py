"""벤치 결과 모으기 → 시뮬 params에 넣을 값 제안(bench/results/summary.md).

    python -m bench.analyze

- 발열: 60 °C에서 버틸 연속 토크(1차 온도 모델로 어림) ÷ 기준 전압 스톨 = actuators.cont_frac 후보(모델별).
- 속도: 전압마다 무부하 rpm → 전압 비례 가정(시뮬)과의 차, 부하 점으로 어림한 그 전압의 스톨.
- 백래시·정확도: wiggle·flip의 백래시, accuracy의 최대 오차·히스테리시스.
"""
from __future__ import annotations

import json
import statistics
from collections import defaultdict

from bench.common import RESULTS
from bench.servo_bus import MODELS, model_ref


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
                sugg.append(f"{model}: 연속(10초 RMS) 한도 비 cont_frac ≈ {min(fr):.2f}(가장 낮은 값, 시뮬 지금 0.20)")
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
