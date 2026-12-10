"""관절에 맞는 서보 설정 쓰기(servos.yaml의 묶음 P · D + 보호 값) — `--check`면 읽어서 대조만.

    python -m bench.hd1910.config --port /dev/ttyUSB0 --joint l_knee          # 그 관절의 번호(18) 서보에 쓴다
    python -m bench.hd1910.config --port /dev/ttyUSB0 --ids all --check      # 다 조립한 버스의 20개를 대조만
    python -m bench.hd1910.config --table                                    # 무엇을 쓰는지 표만
    python -m bench.hd1910.config --dry-run --joint l_knee

| 레지스터 | 값 | 출처 |
| --- | --- | --- |
| 모드(33) | 0 = 각도 | kissqy · notes |
| 보호 조건(19) | 13 = 전압 · 과열 · 과전류 | runtime |
| 보호 전류(28) | 308 = 2 A(6.5 mA/눈금 가정) | runtime |
| KP · KD(21 · 22, 저장) | 묶음 값: 다리 5 · 10, 팔과 목 16 · 10 | servos.yaml groups |
| KI(23) | 0 | kissqy |
| 임시 KP · KD(50 · 51) | 같은 값 | 펌웨어가 켤 때마다 다시 쓴다(core/servo.cpp) — 여기서는 바로 시험하려고 |
| 토크 상한(48) | 1000 — 대조만 | kissqy |

EEPROM 값은 잠금(55)을 풀고 쓴 뒤 다시 잠근다. 모두 공개 자료의 값이고 실물 확인 전이다.
"""
from __future__ import annotations

from bench.hd1910.common import base_args, ids_arg, save, servo_table, table
from bench.hd1910.port import BusError, open_port

FIXED = [("mode", 0), ("protect", 13), ("protect_current", 308), ("ki", 0)]
CHECK_ONLY = [("torque_limit", 1000)]


def wanted(row: dict, groups: dict) -> list:
    g = groups[row["group"]]
    return FIXED + [("kp", g["kp"]), ("kd", g["kd"]), ("kp_ram", g["kp"]), ("kd_ram", g["kd"])]


def write_one(cli, sid: int, items: list):
    cli.torque(sid, False)
    cli.unlock(sid)
    try:
        for name, v in items:
            cli.put(sid, name, v)
    finally:
        cli.lock(sid)


def check_one(cli, sid: int, items: list) -> list:
    out = []
    for name, v in items + CHECK_ONLY + [("id", sid), ("baud", 0)]:
        try:
            got = cli.get(sid, name)
        except BusError:
            got = None
        out.append({"id": sid, "name": name, "want": v, "got": got, "ok": got == v})
    return out


def main(argv=None):
    ap = base_args(__doc__.splitlines()[0])
    ap.add_argument("--joint", default=None, help="servos.yaml의 관절 이름 — 그 번호의 서보")
    ap.add_argument("--ids", default=None, help="여럿: '15,16' 또는 all")
    ap.add_argument("--check", action="store_true", help="쓰지 않고 읽어서 대조만")
    ap.add_argument("--table", action="store_true", help="관절마다 쓸 값 표만 찍는다")
    a = ap.parse_args(argv)
    T = servo_table()
    if a.table:
        print(table([[r["joint"], r["id"], r["group"]] + [v for _, v in wanted(r, T["groups"])] for r in T["joints"]],
                    ["관절", "번호", "묶음"] + [n for n, _ in wanted(T["joints"][0], T["groups"])]))
        return None
    if a.joint:
        ids = [int(T["by_joint"][a.joint]["id"])]
    else:
        ids = ids_arg(a.ids) or [a.id]
    unknown = [i for i in ids if i not in T["by_id"]]
    if unknown:
        raise SystemExit(f"servos.yaml에 없는 번호 {unknown} — 먼저 setid로 관절 번호를 준다")
    a.dry_ids_list = ids
    a.id = ids[0] if len(ids) == 1 else None
    port, cli = open_port(a, ids=ids)
    rows, absent = [], []
    for sid in ids:
        if not cli.ping(sid):
            absent.append(sid)
            continue
        items = wanted(T["by_id"][sid], T["groups"])
        if not a.check:
            write_one(cli, sid, items)
        rows += check_one(cli, sid, items)
    bad = [r for r in rows if not r["ok"]]
    print(table([[r["id"], T["by_id"][r["id"]]["joint"], r["name"], r["want"], r["got"], "같음" if r["ok"] else "다름"] for r in rows],
                ["번호", "관절", "레지스터", "원하는 값", "읽은 값", "판정"]))
    if absent:
        print(f"답 없는 서보: {absent}")
    print("모두 같다" if not bad and not absent else f"다른 값 {len(bad)}개 · 답 없음 {len(absent)}개")
    save("config_check" if a.check else "config", a, {"rows": rows, "absent": absent, "ok": not bad and not absent})
    port.close()
    return {"rows": rows, "absent": absent, "bad": bad}


if __name__ == "__main__":
    main()
