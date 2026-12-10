"""가운데 맞추기(명령 0x0B) — 조립 영점 자세에서 서보가 가운데 값을 읽게 하고 다시 읽어 확인한다.

    python -m bench.hd1910.centre --port /dev/ttyUSB0 --id 18             # 서보 하나(영점 지그에 끼운 채)
    python -m bench.hd1910.centre --port /dev/ttyUSB0 --ids all          # 다 조립한 로봇: 영점 자세로 받쳐 놓고 20개
    python -m bench.hd1910.centre --port /dev/ttyUSB0 --id 18 --target 2048   # 목표를 주는 가운데 맞추기(runtime · jerrycheng 형식)
    python -m bench.hd1910.centre --dry-run

| 차례 | 하는 일 |
| --- | --- |
| 1 | 토크를 끈다(토크가 켜진 채 보내면 어떻게 되는지 모른다 — hd1910.yaml unknown) |
| 2 | 사람이 관절을 영점 자세로 둔다(조립 설명서의 영점 지그) |
| 3 | 0x0B를 보낸다 → 서보가 offset(31)을 고친다 |
| 4 | 위치 · offset을 다시 읽는다 → **가운데가 2047인지 2048인지**(공개 자료가 갈린다) |
| 5 | 그 값과 servos.yaml `centre_steps`(2048)의 차가 2°(23걸음) 안인가 — 걷기 정책이 버티는 서보 영점 오차 |

결과에 따라 고칠 곳: 가운데가 2047이면 servos.yaml `centre_steps`를 2047로(그리고 `python -m sim.v2.fw.gen_servo`), 또는 `--target 2048`로 다시 맞춘다.
"""
from __future__ import annotations

from bench.hd1910.common import ask, base_args, ids_arg, save, servo_table, table
from bench.hd1910.port import open_port
from sim.v2.fw.bus import PROTO

STEPS_2DEG = round(2.0 / 360 * PROTO["steps_per_rev"])         # 23걸음 — 가운데 맞추기가 제대로 됐는가(걷기 정책은 영점 3° 안이면 된다 — 스스로 정한 것 206)


def centre_one(cli, sid: int, target: int | None) -> dict:
    cli.torque(sid, False)
    before = {"position": cli.get(sid, "present_position"), "offset": cli.get(sid, "offset")}
    cli.calibrate(sid, target)
    after = {"position": cli.get(sid, "present_position"), "offset": cli.get(sid, "offset")}
    return {"id": sid, "before": before, "after": after, "target": target}


def judge(rows: list, centre_yaml: int) -> dict:
    pos = [r["after"]["position"] for r in rows]
    kind = sorted(set(pos))
    out = {"centre_read": kind, "servos_yaml_centre": centre_yaml, "hd1910_yaml_centre": PROTO["centre_steps"]}
    for r in rows:
        r["error_steps"] = r["after"]["position"] - centre_yaml
        r["error_deg"] = r["error_steps"] * 360 / PROTO["steps_per_rev"]
        r["within_2deg"] = abs(r["error_steps"]) <= STEPS_2DEG
    if kind == [2048]:
        out["verdict"] = "가운데 = 2048 — servos.yaml(2048)과 같다. 고칠 것 없음"
    elif kind == [2047]:
        out["verdict"] = "가운데 = 2047(runtime 값) — servos.yaml centre_steps를 2047로 바꾸거나 --target 2048로 다시 맞춘다"
    else:
        out["verdict"] = f"가운데 값이 {kind} — 2047 · 2048 어느 쪽도 아니다. 0x0B의 형식(매개변수) · offset 부호를 본다"
    out["all_within_2deg"] = all(r["within_2deg"] for r in rows)
    return out


def main(argv=None):
    ap = base_args(__doc__.splitlines()[0])
    ap.add_argument("--ids", default=None, help="여럿: '1,2,3' 또는 all(servos.yaml 20개)")
    ap.add_argument("--target", type=int, default=None, help="목표를 주는 가운데 맞추기(예: 2048). 없으면 매개변수 없는 0x0B")
    ap.add_argument("--verify", action="store_true", help="전원을 껐다 켠 뒤 다시 읽어 남았는지 본다")
    ap.add_argument("--dry-cal-mid", type=int, default=None, help="가짜 서보의 0x0B 목표(2047로 두면 다른 경우를 본다)")
    a = ap.parse_args(argv)
    ids = ids_arg(a.ids) or [a.id]
    a.dry_ids_list = ids
    port, cli = open_port(a, ids=ids)
    T = servo_table()
    centre = int(T["Y"]["centre_steps"])
    if a.dry_run:
        if a.dry_cal_mid is not None:
            port.bus.cal_mid = a.dry_cal_mid
        for k, sid in enumerate(ids):
            port.rig(sid=sid, enc=centre + 37 - 11 * k)            # 조립하며 가운데에서 비켜난 자리
    missing = [i for i in ids if not cli.ping(i)]
    if missing:
        raise SystemExit(f"답 없는 서보: {missing}")
    ask(port, "토크를 끕니다. 관절(서보 혼)을 영점 자세로 두고(영점 지그) 손을 뗀 뒤 Enter")
    rows = [centre_one(cli, i, a.target) for i in ids]
    J = judge(rows, centre)
    print(table([[r["id"], T["by_id"].get(r["id"], {}).get("joint", "—"), r["before"]["position"], r["before"]["offset"],
                  r["after"]["position"], r["after"]["offset"], f"{r['error_deg']:+.2f}", "예" if r["within_2deg"] else "아니오"] for r in rows],
                ["번호", "관절", "전 위치", "전 offset", "뒤 위치", "뒤 offset", "servos.yaml 가운데와 차(°)", "2° 안"]))
    print(J["verdict"])
    if not J["all_within_2deg"]:
        print("2°를 넘는 서보가 있다 — 혼을 한 톱니 옮기거나 servos.yaml offset 칸에 넣는다")
    if a.verify:
        ask(port, "서보 전원을 껐다 켠 뒤 Enter")
        for r in rows:
            r["after_power"] = cli.get(r["id"], "present_position")
        lost = [r["id"] for r in rows if abs(r["after_power"] - r["after"]["position"]) > 2]
        print("전원을 다시 넣어도 남았다" if not lost else f"남지 않은 서보 {lost} — 잠금(55)을 풀고 다시 해 본다")
    save("centre", a, {"rows": rows, **J})
    port.close()
    return {"rows": rows, **J}


if __name__ == "__main__":
    main()
