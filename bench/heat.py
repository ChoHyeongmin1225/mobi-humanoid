"""발열 시험: 팔과 추로 시뮬의 RMS 토크를 걸고 1초마다 온도를 적는다. 60 °C에 닿거나 온도 상승이 분당 0.2 °C 아래로
줄 때까지(최대 40분, SPEC v1.4 10장 '서보 벤치').

    python -m bench.heat --model xl430 --port /dev/cu.usbserial-XXXX --id 1 --ambient-c 24.5 \
        --arm-mm 100 --mass-g 500 --arm-mass-g 25 --arm-com-mm 50 --torque 0.30 --label knee_hold

- 서보는 출력한 무릎 받침(out/bench/knee_holder.stl — 실제 무릎 브래킷과 같은 벽 두께)에 나사로 고정하고 받침의
  손잡이를 바이스에 문다. 금속 바이스로 서보 몸통을 직접 물면 열이 빠져 한도가 높게 나온다. 혼에 팔(길이 arm-mm,
  끝에 추)을 단다. 팔이 수평일 때 토크가 가장 크다(추 + 팔 자체). 목표 토크가 걸리는 각도(수평 위)로 들고 버틴다:
  cos θ = 목표 ÷ 수평 토크. 실온(--ambient-c, 온도계로 잰 값)을 꼭 적는다.
- --duty·--cycle-s를 주면 '걸음처럼' 그 각도(짐)와 팔을 세운 각도(짐 없음)를 오간다. 발열은 RMS(√duty × 토크)로 본다.
- 끝: 60 °C(--max-temp), 또는 5분 지난 뒤 마지막 3분 온도 상승이 분당 0.2 °C(--min-rate) 아래, 또는 40분(--max-min).
  1차 온도 모델로 정상 상태 온도를 맞추고 연속 한도 C(실온 25 °C에서 정상 온도가 60 °C인 토크, 사용자 답 1)를 낸다
  (온도 상승 ∝ 토크²). 시뮬 params actuation.continuous_frac을 고칠 때도 쓴다(bench.analyze).
- --eval-nm(쉼표로 여러 개)을 주면 같은 모델로 그 RMS 토크를 계속 걸 때 시작 온도에서 60 °C까지 걸리는 시간을 낸다
  (못 오르면 '계속 가능'). XL430이고 bench/sim_ref.json이 있으면 R0 무릎 값(보행·서기)을 저절로 넣는다.
- 걸음처럼 모드는 매 순환 팔 각도를 읽어 실제로 걸린 토크의 RMS·평균을 적는다(팔이 오가는 동안의 토크까지).
- 시뮬 기준 토크: 단계 3.2 보고서 stage32.md '벤치에 걸 토크' 표와 bench/sim_ref.json(1호기 R0 무릎).
"""
from __future__ import annotations

import math
import time

from bench.common import Recorder, ask, base_args, open_bus, safe_stop
from bench.servo_bus import MODELS, angle_for_torque, gravity_torque, model_ref


def calibrate(bus, a):
    """팔이 수평일 때 위치(deg)와 '팔이 올라가는' 회전 부호."""
    bus.torque(a.id, False)
    ask("토크를 껐습니다. 팔을 수평(수준기)으로 맞추고 손으로 잡은 채", a)
    ref = bus.pos_deg(a.id)
    bus.write(a.id, "goal_pos", bus.read(a.id, "pos"))
    bus.torque(a.id, True)
    bus.goto_deg(a.id, ref + 10)
    time.sleep(0.8)
    up = ask("팔을 +10° 돌렸습니다. 팔이 올라갔으면 Enter, 내려갔으면 n", a).strip().lower() != "n"
    sign = 1 if up else -1
    bus.goto_deg(a.id, ref)
    time.sleep(0.8)
    return ref, sign


def fit_first_order(ts, temps):
    """T(t) = Tinf − (Tinf − T0)·exp(−t/τ) 최소제곱(τ 격자 + Tinf 닫힌 식). 반환 (Tinf, τ) 또는 None."""
    if len(ts) < 20 or temps[-1] - temps[0] < 1.0:
        return None
    best = None
    T0 = temps[0]
    for tau in [10 * 1.15 ** k for k in range(60)]:
        e = [math.exp(-t / tau) for t in ts]
        # T − T0·e = Tinf·(1 − e)
        num = sum((T - T0 * ei) * (1 - ei) for T, ei in zip(temps, e))
        den = sum((1 - ei) ** 2 for ei in e)
        if den <= 0:
            continue
        tinf = num / den
        err = sum((tinf - (tinf - T0) * ei - T) ** 2 for T, ei in zip(temps, e))
        if best is None or err < best[0]:
            best = (err, tinf, tau)
    return None if best is None else (best[1], best[2])


def rate_per_min(ts, temps, window_s: float) -> float:
    """마지막 window_s 동안 온도 기울기(°C/분, 최소제곱). 표본이 모자라면 무한대."""
    pts = [(t, T) for t, T in zip(ts, temps) if t >= ts[-1] - window_s] if ts else []
    if len(pts) < 10:
        return math.inf
    n = len(pts)
    mt = sum(t for t, _ in pts) / n
    mT = sum(T for _, T in pts) / n
    den = sum((t - mt) ** 2 for t, _ in pts)
    return 60.0 * sum((t - mt) * (T - mT) for t, T in pts) / den if den > 0 else math.inf


def cont_c(tinf: float, ambient: float, rms: float, max_temp: float = 60.0, ref: float = 25.0) -> float:
    """연속 한도 C: 실온 ref(25 °C)에서 정상 온도가 max_temp인 토크. 상승 ∝ 토크² → C = rms × √((max − ref) ÷ (Tinf − 실온))."""
    rise = tinf - ambient
    return rms * math.sqrt(max(0.0, max_temp - ref) / rise) if rise > 0 else math.inf


def time_to_limit(rise_test: float, tau: float, rms_test: float, rms_x: float, margin: float):
    """1차 온도 모델(상승 ∝ 토크²): rms_x를 계속 걸 때 시작 온도에서 margin(°C) 오르는 시간(s). 못 오르면 None."""
    if rms_test <= 0 or rise_test <= 0:
        return None
    rise_x = rise_test * (rms_x / rms_test) ** 2
    if rise_x <= margin:
        return None
    return -tau * math.log(1.0 - margin / rise_x)


def sim_ref() -> dict:
    """bench/sim_ref.json(단계 3.3 R0 시뮬) — 없으면 빈 사전."""
    import json
    from pathlib import Path
    p = Path(__file__).resolve().parent / "sim_ref.json"
    return json.loads(p.read_text(encoding="utf-8")) if p.exists() else {}


def sim_eval_torques(model: str):
    """sim_ref.json의 무릎 토크: (이름, RMS N·m) 목록. XL430에만. 판단 토크(무게중심 오차 0 예측 90%)를 앞에."""
    d = sim_ref()
    if model != "xl430" or not d:
        return []
    out = []
    j = d.get("judge", {})
    for k, name in (("gate_gait_nm", "판단: 게이트 걸음새 90%"), ("low_gait_nm", "판단: 무릎 낮춘 걸음새 90%"),
                    ("stand_nm", "판단: 서기 20° 90%")):
        if j.get(k) is not None:
            out.append((name, float(j[k])))
    for k, name in (("fwd_10", "이름값: 게이트 걸음새"), ("knee_10", "이름값: 무릎 낮춘 0.10"), ("knee_08", "이름값: 0.08 m/s"),
                    ("knee_side40", "이름값: 옆걸음 40")):
        v = d.get(k)
        if v:
            out.append((name, float(v["rms10_nm"])))
    return out


def main():
    ap = base_args(__doc__.splitlines()[0])
    ap.add_argument("--arm-mm", type=float, required=True)
    ap.add_argument("--mass-g", type=float, required=True, help="추 질량")
    ap.add_argument("--arm-mass-g", type=float, default=0.0)
    ap.add_argument("--arm-com-mm", type=float, default=0.0, help="팔 자체 무게중심(혼 축에서)")
    ap.add_argument("--torque", type=float, required=True, help="걸 토크 N·m(걸음 모드면 짐 걸린 때 값)")
    ap.add_argument("--duty", type=float, default=1.0, help="걸음처럼 오갈 때 짐 비율(1 = 계속)")
    ap.add_argument("--cycle-s", type=float, default=0.8, help="오가는 주기 s")
    ap.add_argument("--max-temp", type=float, default=60.0)
    ap.add_argument("--max-min", type=float, default=40.0)
    ap.add_argument("--min-rate", type=float, default=0.2, help="온도 상승이 이보다 작으면(°C/분, 5분 뒤 마지막 3분) 끝")
    ap.add_argument("--ambient-c", type=float, required=True, help="실온 °C(온도계) — 연속 한도 C를 25 °C로 환산할 때 쓴다")
    ap.add_argument("--period", type=float, default=1.0, help="기록 간격 s")
    ap.add_argument("--eval-nm", default="", help="이 RMS 토크들(쉼표)을 계속 걸 때 60 °C까지 시간을 어림")
    a = ap.parse_args()
    bus = open_bus(a)
    safe_stop(bus, a.id)
    if a.dry_run:
        bus.fake.ext_torque_frac = a.torque / model_ref(a.model, 11.1)[0]
        a.max_min = min(a.max_min, 0.05)
    full = gravity_torque(a.mass_g, a.arm_mm, a.arm_mass_g, a.arm_com_mm, 0.0)
    theta = angle_for_torque(a.torque, a.mass_g, a.arm_mm, a.arm_mass_g, a.arm_com_mm)
    print(f"수평 토크 {full:.3f} N·m → 목표 {a.torque:.3f} N·m는 수평 위 {theta:.1f}°")
    ref, sign = calibrate(bus, a)
    loaded, unloaded = ref + sign * theta, ref + sign * 90.0
    rec = Recorder("heat", a, f"{a.torque:.2f}Nm")
    bus.goto_deg(a.id, loaded)
    t0 = time.monotonic()
    t_next = t0
    reached = None
    temps, ts = [], []
    st0 = bus.read_state(a.id)
    acc = {"t": 0.0, "sq": 0.0, "abs": 0.0, "last": None, "goal": None}

    def sample_torque(now):
        """걸음처럼: 매 순환 각도를 읽어 실제 중력 토크를 시간으로 적분(RMS·평균)."""
        ang = (bus.pos_deg(a.id) - ref) * sign
        tq = gravity_torque(a.mass_g, a.arm_mm, a.arm_mass_g, a.arm_com_mm, ang)
        if acc["last"] is not None:
            dt_ = now - acc["last"]
            acc["t"] += dt_
            acc["sq"] += tq * tq * dt_
            acc["abs"] += abs(tq) * dt_
        acc["last"] = now
    try:
        while True:
            now = time.monotonic()
            el = now - t0
            if a.duty < 1.0:
                phase = (el % a.cycle_s) / a.cycle_s
                goal = loaded if phase < a.duty else unloaded
                if goal != acc["goal"]:
                    bus.goto_deg(a.id, goal)
                    acc["goal"] = goal
                sample_torque(time.monotonic())
            if now >= t_next:
                st = bus.read_state(a.id)
                ang = (st["pos_deg"] - ref) * sign
                tq = gravity_torque(a.mass_g, a.arm_mm, a.arm_mass_g, a.arm_com_mm, ang)
                rec.row(t_s=round(el, 2), temp_c=st["temp_c"], volt_v=round(st["volt_v"], 2), current_a=st.get("current_a"),
                        load_pct=round(st["load_pct"], 1), angle_deg=round(ang, 2), torque_nm=round(tq, 4))
                temps.append(st["temp_c"])
                ts.append(el)
                cur = "" if st.get("current_a") is None else "%.2f A" % st["current_a"]
                print("%6.0f s  %5.1f °C  %5.2f V  각 %6.1f°  %s" % (el, st["temp_c"], st["volt_v"], ang, cur))
                if st["temp_c"] >= a.max_temp:
                    reached = el
                    break
                if el >= 300 and rate_per_min(ts, temps, 180.0) < a.min_rate:
                    print("온도 상승이 분당 %.2f °C 아래 — 끝" % a.min_rate)
                    break
                t_next += a.period
            if el >= a.max_min * 60:
                break
            time.sleep(0.01)
    finally:
        bus.torque(a.id, False)
    rms = rms_plan = a.torque * math.sqrt(a.duty)
    rms_meas = mean_meas = None
    if a.duty < 1.0 and acc["t"] > 0:
        rms_meas = math.sqrt(acc["sq"] / acc["t"])
        mean_meas = acc["abs"] / acc["t"]
        print(f"걸음처럼: 계획 RMS {rms:.3f} N·m, 팔 각도로 잰 RMS {rms_meas:.3f} N·m(평균 {mean_meas:.3f})")
        rms = rms_meas                                   # 1차 모델은 실제로 걸린 RMS로
    fit = fit_first_order(ts, temps)
    cont = c25 = None
    evals = []
    if fit:
        tinf, tau = fit
        rise = tinf - temps[0]
        if rise > 0:
            cont = rms * math.sqrt(max(0.0, a.max_temp - temps[0]) / rise)
            c25 = cont_c(tinf, a.ambient_c, rms, a.max_temp)
            print(f"연속 한도 C(실온 25 °C 환산) = {c25:.3f} N·m  (맞춘 정상 온도 {tinf:.1f} °C, 시간 상수 {tau:.0f} s, 실온 {a.ambient_c} °C)")
            pts = [("지정", float(x)) for x in a.eval_nm.split(",") if x.strip()] + sim_eval_torques(a.model)
            for name, x in pts:
                tt = time_to_limit(rise, tau, rms, x, a.max_temp - temps[0])
                evals.append({"name": name, "rms_nm": round(x, 3), "time_to_max_s": None if tt is None else round(tt, 0)})
                print("  %s %.3f N·m: %s" % (name, x, "계속 가능(정상 온도 < %.0f °C)" % a.max_temp if tt is None
                                             else "%.1f분이면 %.0f °C" % (tt / 60, a.max_temp)))
    stall, _ = model_ref(a.model, st0["volt_v"] or 11.1)
    rec.save({"test": "heat", "model": a.model, "id": a.id, "torque_nm": a.torque, "duty": a.duty, "rms_nm": round(rms, 4), "rms_planned_nm": round(rms_plan, 4),
              "volt_v": st0["volt_v"], "t_to_max_s": reached, "max_temp_c": a.max_temp, "temp_start_c": temps[0] if temps else None,
              "temp_end_c": temps[-1] if temps else None, "duration_s": round(ts[-1], 1) if ts else 0,
              "fit_tinf_c": None if not fit else round(fit[0], 1), "fit_tau_s": None if not fit else round(fit[1], 0),
              "cont_torque_nm": None if cont is None else round(cont, 3),
              "cont_frac_of_ref_stall": None if cont is None else round(cont / MODELS[a.model]["stall_ref"][0], 3),
              "stall_at_volt_nm": round(stall, 3), "cycle_s": a.cycle_s if a.duty < 1.0 else None,
              "rms_measured_nm": None if rms_meas is None else round(rms_meas, 4),
              "mean_measured_nm": None if mean_meas is None else round(mean_meas, 4), "eval": evals,
              "ambient_c": a.ambient_c, "cont_c_nm": None if c25 is None else round(c25, 4),
              "fit_k_c_per_nm2": None if not fit or rms <= 0 else round((fit[0] - a.ambient_c) / rms ** 2, 2),
              "stop": "60C" if reached else ("rate" if ts and ts[-1] < a.max_min * 60 - 2 else "time")})


if __name__ == "__main__":
    main()
