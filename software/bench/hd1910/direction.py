"""서보가 세는 방향 — 위치 값을 조금 늘려 보고 혼이 어느 쪽으로 돌았는지 묻는다 → servos.yaml `ccw_positive`.

    python -m bench.hd1910.direction --port /dev/ttyUSB0 --id 1
    python -m bench.hd1910.direction --dry-run [--dry-truth ccw_positive=0]

| 차례 | 하는 일 |
| --- | --- |
| 1 | 지금 자리를 목표로 두고 토크를 켠다(P 16) |
| 2 | 목표를 +100걸음(8.8°) 옮기며 위치 · 현재 속도를 읽는다 |
| 3 | 혼 쪽(출력축 쪽)에서 보아 **반시계(c)인지 시계(w)인지** 묻는다 — 혼에 테이프 한 조각을 붙이면 잘 보인다 |
| 4 | 되돌리고 토크를 끈다 |

답: 반시계면 `ccw_positive: true`(지금 가정), 시계면 false — servos.yaml 그 한 줄만 바꾸고 `python -m sim.v2.fw.gen_servo`.
같이 보는 것: 위치가 느는 동안 현재 속도(58)의 부호가 +인가(hd1910.yaml은 그렇게 가정), 1눈금이 50걸음/s인가.
"""
from __future__ import annotations

from bench.hd1910.common import ask, base_args, save, servo_table, table
from bench.hd1910.port import open_port
from sim.v2.fw.bus import REGS

SPEED_UNIT = REGS["present_speed"]["scale"]        # 걸음/s per 눈금(가정 50)


def probe(port, cli, sid: int, steps: int = 100, p_gain: int = 16) -> dict:
    cli.torque(sid, False)
    p0 = cli.hold_here(sid, p_gain)
    port.sleep(0.2)
    cli.goal(sid, p0 + steps)
    samples = []
    t0 = port.now()
    while port.now() - t0 < 0.6:
        st = cli.state(sid)
        samples.append((st["t"], st["present_position"], st["present_speed"]))
    p1 = cli.get(sid, "present_position")
    ans = ask(port, "혼 쪽에서 보아 혼이 어느 쪽으로 돌았나? 반시계 = c, 시계 = w, 못 봄 = x", key="horn_turn", sid=sid, before=p0).lower()[:1]
    cli.goal(sid, p0)
    port.sleep(0.5)
    cli.torque(sid, False)
    # 현재 속도의 부호와 눈금: 위치의 기울기와 견준다
    pairs = []
    for (ta, pa, _), (tb, pb, sb) in zip(samples, samples[1:]):
        if tb > ta and abs(sb) >= 2:
            pairs.append(((pb - pa) / (tb - ta), sb))
    same = sum(1 for v, s in pairs if v * s > 0)
    ratio = None
    if pairs:
        num = sum(v * s for v, s in pairs)
        den = sum(s * s for _, s in pairs)
        ratio = abs(num / den) if den else None
    return {"p0": p0, "p1": p1, "moved_steps": p1 - p0, "answer": ans, "speed_pairs": len(pairs), "speed_same_sign": same,
            "speed_steps_per_count": ratio, "samples": samples}


def verdict(r: dict, yaml_ccw: bool) -> dict:
    out = {}
    if r["answer"] in ("c", "w") and abs(r["moved_steps"]) > 20:
        ccw = r["answer"] == "c"
        out["ccw_positive"] = ccw
        out["matches_yaml"] = ccw == yaml_ccw
        out["text"] = (f"ccw_positive: {str(ccw).lower()} — servos.yaml과 " + ("같다" if ccw == yaml_ccw else "다르다: servos.yaml의 ccw_positive를 바꾸고 python -m sim.v2.fw.gen_servo"))
    else:
        out["ccw_positive"] = None
        out["text"] = "판정 못 함 — 서보가 움직였는지, 답(c · w)을 본다"
    n = r["speed_pairs"]
    if n:
        s = r["speed_same_sign"] / n
        out["speed_sign"] = 1 if s > 0.8 else (-1 if s < 0.2 else 0)
        out["speed_text"] = {1: "현재 속도의 부호: 위치가 느는 쪽이 +(가정과 같다)", -1: "현재 속도의 부호가 반대다 — 펌웨어 servo.cpp의 속도 부호를 뒤집는다",
                             0: "현재 속도의 부호가 섞여 나온다 — 부호 비트(15)를 본다"}[out["speed_sign"]]
        out["speed_unit_text"] = f"현재 속도 1눈금 ≈ {r['speed_steps_per_count']:.1f}걸음/s(가정 {SPEED_UNIT})"
    else:
        out["speed_sign"] = None
        out["speed_text"] = "현재 속도가 0만 읽혔다 — 주소 58을 본다"
    return out


def main(argv=None):
    ap = base_args(__doc__.splitlines()[0])
    ap.add_argument("--steps", type=int, default=100, help="옮길 걸음(100 = 8.8°)")
    a = ap.parse_args(argv)
    port, cli = open_port(a)
    if not cli.ping(a.id):
        raise SystemExit(f"ID {a.id} 답 없음")
    yaml_ccw = bool(servo_table()["Y"]["ccw_positive"])
    r = probe(port, cli, a.id, a.steps)
    v = verdict(r, yaml_ccw)
    print(table([["움직인 걸음", r["moved_steps"]], ["답", r["answer"]], ["ccw_positive", v["ccw_positive"]], ["servos.yaml", yaml_ccw]], ["항목", "값"]))
    print(v["text"])
    print(v["speed_text"])
    if v.get("speed_unit_text"):
        print(v["speed_unit_text"])
    save("direction", a, {**{k: x for k, x in r.items() if k != "samples"}, **v})
    port.close()
    return {**r, **v}


if __name__ == "__main__":
    main()
