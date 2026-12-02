"""속도 시험: 무부하 속도(팔 없이, PWM 100%)와 부하 속도(팔과 추를 수평 지나며 들어 올릴 때)를 잰다.

    python -m bench.speed --model sts3215hs --port /dev/cu.usbserial-XXXX --id 1 --what noload --label 10.2V
    python -m bench.speed --model sts3215hs --port … --id 1 --what loaded --arm-mm 100 --mass-g 300 --label 10.2V

전원 공급기를 10.2 · 11.1 · 12 V로 바꿔 가며 같은 시험을 한다(대본은 서보가 잰 전압을 같이 적는다).
- 무부하: 팔을 떼고, 열린 PWM 100%로 3초 돌린 위치 변화로 rpm. Feetech는 PWM 모드(2), XL430은 PWM 모드(16).
- 부하: 위치 모드, 최대 속도로 수평 −swing → +swing을 '들어 올리는 쪽'으로 오간다. 수평 ±10° 안에서 속도를 재고, 그때
  중력 토크(추 + 팔)와 짝 지어 속도-토크 직선(무부하 점과 함께)으로 그 전압의 스톨을 어림한다.
시뮬은 스톨·무부하 속도를 전압에 비례해 줄인다(단계 3.1 사용자 답 1). 이 시험으로 그 가정을 확인한다.
"""
from __future__ import annotations

import time

from bench.common import Recorder, ask, base_args, open_bus, safe_stop
from bench.heat import calibrate
from bench.servo_bus import gravity_torque, model_ref


def unwrap_deg(samples, steps_deg):
    """한 바퀴 위치(0~360)를 이어 붙인다."""
    out, off, prev = [], 0.0, None
    for t, d in samples:
        if prev is not None:
            if d - prev > 180:
                off -= 360
            elif d - prev < -180:
                off += 360
        out.append((t, d + off))
        prev = d
    return out


def noload(bus, a, rec):
    ask("팔·추를 떼었는지 확인. 서보가 계속 돕니다", a)
    feet = bus.model["proto"] == "feetech"
    bus.set_mode(a.id, "pwm")
    bus.torque(a.id, True)
    bus.write(a.id, "goal_pwm", 1000 if feet else bus.model["units"]["pwm_full"])
    time.sleep(1.0)
    samples = []
    volts = []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0:
        samples.append((time.monotonic(), bus.pos_deg(a.id) % 360 if feet else bus.pos_deg(a.id)))
        volts.append(bus.read(a.id, "volt") * bus.model["units"]["volt"])
    bus.write(a.id, "goal_pwm", 0)
    bus.torque(a.id, False)
    bus.set_mode(a.id, "position")
    s = unwrap_deg(samples, 1) if feet else samples
    rpm = abs(s[-1][1] - s[0][1]) / (s[-1][0] - s[0][0]) / 360 * 60
    v = sum(volts) / len(volts)
    for (t, d) in s:
        rec.row(t_s=round(t - s[0][0], 4), angle_deg=round(d, 2))
    return {"what": "noload", "rpm": round(rpm, 1), "volt_v": round(v, 2), "model_rpm_at_volt": round(model_ref(a.model, v)[1], 1)}


def loaded(bus, a, rec, swing=60.0, reps=3):
    ref, sign = calibrate(bus, a)
    full = gravity_torque(a.mass_g, a.arm_mm, a.arm_mass_g, a.arm_com_mm, 0.0)
    bus.write(a.id, "acc", 0) if "acc" in bus.model["regs"] else None
    speeds, volts = [], []
    for r in range(reps):
        bus.goto_deg(a.id, ref - sign * swing)          # 아래에서
        time.sleep(1.5)
        samples = []
        bus.goto_deg(a.id, ref + sign * swing)          # 들어 올리기
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.0:
            samples.append((time.monotonic(), (bus.pos_deg(a.id) - ref) * sign))
        volts.append(bus.read(a.id, "volt") * bus.model["units"]["volt"])
        mid = [(t, d) for t, d in samples if -10 <= d <= 10]
        if len(mid) >= 2:
            speeds.append(abs(mid[-1][1] - mid[0][1]) / max(mid[-1][0] - mid[0][0], 1e-3) / 360 * 60)
        for t, d in samples:
            rec.row(rep=r, t_s=round(t - t0, 4), angle_deg=round(d, 2))
    bus.goto_deg(a.id, ref)
    time.sleep(1.0)
    bus.torque(a.id, False)
    v = sum(volts) / len(volts)
    rpm = sum(speeds) / len(speeds) if speeds else None
    return {"what": "loaded", "torque_nm": round(full, 4), "rpm": None if rpm is None else round(rpm, 1), "reps": speeds,
            "volt_v": round(v, 2), "model_stall_at_volt": round(model_ref(a.model, v)[0], 3),
            "model_rpm_at_volt": round(model_ref(a.model, v)[1], 1)}


def main():
    ap = base_args(__doc__.splitlines()[0])
    ap.add_argument("--what", choices=("noload", "loaded"), required=True)
    ap.add_argument("--arm-mm", type=float, default=100.0)
    ap.add_argument("--mass-g", type=float, default=0.0)
    ap.add_argument("--arm-mass-g", type=float, default=0.0)
    ap.add_argument("--arm-com-mm", type=float, default=0.0)
    ap.add_argument("--noload-rpm", type=float, default=None, help="같은 전압의 무부하 결과(있으면 스톨을 어림)")
    a = ap.parse_args()
    bus = open_bus(a)
    safe_stop(bus, a.id)
    rec = Recorder("speed", a, a.what)
    try:
        out = noload(bus, a, rec) if a.what == "noload" else loaded(bus, a, rec)
    finally:
        bus.torque(a.id, False)
    if a.what == "loaded" and a.noload_rpm and out["rpm"]:
        # 속도-토크 직선: rpm = 무부하 × (1 − τ/스톨) → 스톨 = τ / (1 − rpm/무부하)
        frac = 1 - out["rpm"] / a.noload_rpm
        out["stall_est_nm"] = round(out["torque_nm"] / frac, 3) if frac > 0.02 else None
    out.update({"model": a.model, "id": a.id, "label": a.label})
    print(out)
    rec.save(out)


if __name__ == "__main__":
    main()
