"""백래시·위치 정확도 시험.

    python -m bench.backlash --model sts3215 --port /dev/cu.usbserial-XXXX --id 1 --what accuracy
    python -m bench.backlash --model sts3215 --port … --id 1 --what wiggle
    python -m bench.backlash --model sts3215 --port … --id 1 --what flip --arm-mm 100 --mass-g 600 --mass2-g 200

- accuracy(팔 없이): 가운데 기준 −60…+60°를 15°씩 갔다가 돌아오며, 멈춘 뒤 엔코더 값과 목표의 차(평균 5번).
  가는 길·오는 길 차이 = 히스테리시스(데드존·백래시가 섞인 값).
- wiggle: 위치를 잡은 채 15초 동안 손으로 팔 끝을 살살 앞뒤로 민다. 엔코더(출력축)가 움직인 폭 = 백래시 + 약간의 처짐.
- flip(정량): 팔을 수평으로 두고 추가 한쪽으로 당길 때와 반대쪽(팔을 180° 돌려 다시 수평)일 때 '목표 − 엔코더' 차 Δ를 잰다.
  Δ = 2τ/k + b(k 서보 강성, b 백래시). 추 두 개(mass, mass2)로 두 번 재서 b와 k를 푼다.
시뮬 (B) 감속안의 백래시 0.5°, 서보 강성 가정(P 850)을 이 값으로 고친다.
"""
from __future__ import annotations

import statistics
import time

from bench.common import Recorder, ask, base_args, open_bus, safe_stop
from bench.servo_bus import gravity_torque


def settle_read(bus, sid, n=5, wait=0.7):
    time.sleep(wait)
    return statistics.mean(bus.pos_deg(sid) for _ in range(n))


def accuracy(bus, a, rec):
    ask("팔을 떼었는지 확인", a)
    c = bus.pos_deg(a.id)
    bus.write(a.id, "goal_pos", bus.read(a.id, "pos"))
    bus.torque(a.id, True)
    targets = [c + d for d in range(-60, 61, 15)]
    errs = {}
    for direction, seq in (("up", targets), ("down", list(reversed(targets)))):
        for tgt in seq:
            bus.goto_deg(a.id, tgt)
            got = settle_read(bus, a.id)
            e = tgt - got
            errs.setdefault(round(tgt - c), {})[direction] = e
            rec.row(direction=direction, target_deg=round(tgt - c, 1), error_deg=round(e, 3))
    bus.goto_deg(a.id, c)
    time.sleep(0.5)
    bus.torque(a.id, False)
    allv = [abs(v) for d in errs.values() for v in d.values()]
    hyst = [abs(d["up"] - d["down"]) for d in errs.values() if "up" in d and "down" in d]
    return {"what": "accuracy", "max_abs_error_deg": round(max(allv), 3), "mean_abs_error_deg": round(statistics.mean(allv), 3),
            "max_hysteresis_deg": round(max(hyst), 3), "step_deg": round(360 / bus.model["steps"], 3)}


def wiggle(bus, a, rec, seconds=15.0):
    bus.write(a.id, "goal_pos", bus.read(a.id, "pos"))
    bus.torque(a.id, True)
    ask(f"위치를 잡았습니다. Enter 뒤 {seconds:.0f}초 동안 팔 끝을 손으로 살살 앞뒤로 미세요(세게 밀지 말 것)", a)
    t0 = time.monotonic()
    ps = []
    while time.monotonic() - t0 < seconds:
        p = bus.pos_deg(a.id)
        ps.append(p)
        rec.row(t_s=round(time.monotonic() - t0, 3), pos_deg=round(p, 3))
    bus.torque(a.id, False)
    return {"what": "wiggle", "peak_to_peak_deg": round(max(ps) - min(ps), 3), "samples": len(ps)}


def flip_once(bus, a, mass_g, rec, tag):
    out = []
    for side in ("+", "−"):
        bus.torque(a.id, False)
        ask(f"[{tag} {mass_g:.0f} g] 팔을 {'한쪽' if side == '+' else '반대쪽(180° 돌려)'} 수평으로 두고 손으로 잡은 채", a)
        bus.write(a.id, "goal_pos", bus.read(a.id, "pos"))
        bus.torque(a.id, True)
        goal = bus.read(a.id, "goal_pos") / bus.steps_per_deg()
        ask("손을 놓고 추가 매달린 채로 두세요", a)
        got = settle_read(bus, a.id, n=10, wait=1.5)
        out.append(goal - got)
        rec.row(mass_g=mass_g, side=side, goal_minus_pos_deg=round(goal - got, 3))
    bus.torque(a.id, False)
    return abs(out[0] - out[1])


def flip(bus, a, rec):
    t1 = gravity_torque(a.mass_g, a.arm_mm, a.arm_mass_g, a.arm_com_mm, 0.0)
    t2 = gravity_torque(a.mass2_g, a.arm_mm, a.arm_mass_g, a.arm_com_mm, 0.0)
    d1 = flip_once(bus, a, a.mass_g, rec, "추 1")
    d2 = flip_once(bus, a, a.mass2_g, rec, "추 2")
    # Δ = 2τ/k + b 두 식
    if abs(t1 - t2) < 1e-6:
        raise SystemExit("추 두 개의 토크가 같다")
    inv_k = (d1 - d2) / (2 * (t1 - t2))
    b = d1 - 2 * t1 * inv_k
    return {"what": "flip", "torque1_nm": round(t1, 4), "torque2_nm": round(t2, 4), "delta1_deg": round(d1, 3),
            "delta2_deg": round(d2, 3), "backlash_deg": round(b, 3),
            "stiffness_nm_per_deg": None if inv_k <= 0 else round(1 / inv_k, 4)}


def main():
    ap = base_args(__doc__.splitlines()[0])
    ap.add_argument("--what", choices=("accuracy", "wiggle", "flip"), required=True)
    ap.add_argument("--arm-mm", type=float, default=100.0)
    ap.add_argument("--mass-g", type=float, default=600.0)
    ap.add_argument("--mass2-g", type=float, default=200.0)
    ap.add_argument("--arm-mass-g", type=float, default=0.0)
    ap.add_argument("--arm-com-mm", type=float, default=0.0)
    a = ap.parse_args()
    bus = open_bus(a)
    safe_stop(bus, a.id)
    rec = Recorder("backlash", a, a.what)
    try:
        out = {"accuracy": accuracy, "wiggle": wiggle, "flip": flip}[a.what](bus, a, rec)
    finally:
        bus.torque(a.id, False)
    out.update({"model": a.model, "id": a.id, "label": a.label})
    print(out)
    rec.save(out)


if __name__ == "__main__":
    main()
