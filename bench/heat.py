"""발열 시험: 팔과 추로 시뮬의 RMS 토크를 걸고 1초마다 온도를 적어 60 °C까지 걸리는 시간을 잰다(최대 15분).

    python -m bench.heat --model sts3215 --port /dev/cu.usbserial-XXXX --id 1 \
        --arm-mm 100 --mass-g 600 --arm-mass-g 25 --arm-com-mm 50 --torque 0.55 --label hiproll

- 서보 몸통을 책상에 단단히 고정하고, 혼에 팔(길이 arm-mm, 끝에 추)을 단다. 팔이 수평일 때 토크가 가장 크다
  (추 + 팔 자체). 목표 토크가 걸리는 각도(수평 위)로 들고 버틴다: cos θ = 목표 ÷ 수평 토크.
- --duty·--cycle-s를 주면 '걸음처럼' 그 각도(짐)와 팔을 세운 각도(짐 없음)를 오간다. 발열은 RMS(√duty × 토크)로 본다.
- 끝: 60 °C(--max-temp) 또는 15분(--max-min). 1차 온도 모델로 정상 상태 온도를 맞추고, 60 °C에서 버틸 수 있는
  연속 토크를 어림한다(온도 상승 ∝ 토크²). 시뮬 params actuators.cont_frac을 고칠 때 쓴다(bench.analyze).
- 시뮬 기준 토크(단계 3.1, 0.10 m/s 보행 10초 RMS): 고관절 롤 약 0.55, 무릎 약 0.4 N·m — 보고서 stage31.md 표를 본다.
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
    ap.add_argument("--max-min", type=float, default=15.0)
    ap.add_argument("--period", type=float, default=1.0, help="기록 간격 s")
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
    try:
        while True:
            now = time.monotonic()
            el = now - t0
            if a.duty < 1.0:
                phase = (el % a.cycle_s) / a.cycle_s
                bus.goto_deg(a.id, loaded if phase < a.duty else unloaded)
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
                t_next += a.period
            if el >= a.max_min * 60:
                break
            time.sleep(0.01)
    finally:
        bus.torque(a.id, False)
    rms = a.torque * math.sqrt(a.duty)
    fit = fit_first_order(ts, temps)
    cont = None
    if fit:
        tinf, tau = fit
        rise = tinf - temps[0]
        if rise > 0:
            cont = rms * math.sqrt(max(0.0, a.max_temp - temps[0]) / rise)
    stall, _ = model_ref(a.model, st0["volt_v"] or 11.1)
    rec.save({"test": "heat", "model": a.model, "id": a.id, "torque_nm": a.torque, "duty": a.duty, "rms_nm": round(rms, 4),
              "volt_v": st0["volt_v"], "t_to_max_s": reached, "max_temp_c": a.max_temp, "temp_start_c": temps[0] if temps else None,
              "temp_end_c": temps[-1] if temps else None, "duration_s": round(ts[-1], 1) if ts else 0,
              "fit_tinf_c": None if not fit else round(fit[0], 1), "fit_tau_s": None if not fit else round(fit[1], 0),
              "cont_torque_nm": None if cont is None else round(cont, 3),
              "cont_frac_of_ref_stall": None if cont is None else round(cont / MODELS[a.model]["stall_ref"][0], 3),
              "stall_at_volt_nm": round(stall, 3)})


if __name__ == "__main__":
    main()
