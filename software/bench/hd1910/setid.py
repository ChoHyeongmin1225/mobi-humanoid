"""서보 하나의 번호 바꾸기 — EEPROM 잠금(55)을 풀고 번호(5)를 쓴 뒤 새 번호로 다시 잠근다.

    python -m bench.hd1910.setid --port /dev/ttyUSB0 --from 1 --joint l_knee     # servos.yaml의 번호(18)로
    python -m bench.hd1910.setid --port /dev/ttyUSB0 --from 1 --to 18
    python -m bench.hd1910.setid --dry-run --from 1 --to 18

**버스에는 서보를 하나만 꽂는다** — 출고 번호가 모두 1이라 둘이면 답이 섞인다.
순서: 핑(옛 번호) → 새 번호가 비었는가 → 토크 끔 → 잠금 풂 → 번호 씀 → 새 번호로 잠금 → 핑 · 번호 다시 읽기.
전원을 껐다 켠 뒤에도 남는지는 `--verify`로(묻고 다시 읽는다). 잠금 순서는 공개 코드(notes · jerrycheng)의 것 — 실물 확인 전.
"""
from __future__ import annotations

from bench.hd1910.common import ask, base_args, save, servo_table
from bench.hd1910.port import BusError, open_port
from sim.v2.fw.bus import REGS, reg_encode


def set_id(cli, old: int, new: int) -> dict:
    if not cli.ping(old):
        raise SystemExit(f"ID {old} 답 없음 — python -m bench.hd1910.scan으로 먼저 찾는다")
    if old != new and cli.ping(new, tries=0):
        raise SystemExit(f"ID {new}이(가) 이미 답한다 — 버스에 서보를 하나만 꽂는다")
    cli.torque(old, False)
    cli.unlock(old)
    cli.write_raw(old, REGS["id"]["addr"], reg_encode("id", new), reply=False)   # 답이 옛 번호로 올지 새 번호로 올지 모른다 — 기다리지 않고 핑으로 본다
    cli.port.sleep(0.05)
    if not cli.ping(new):
        raise SystemExit(f"번호를 썼는데 새 번호 {new}이(가) 답하지 않는다 — scan으로 다시 찾는다")
    cli.lock(new)
    got = cli.get(new, "id")
    lock = cli.get(new, "lock")
    return {"old": old, "new": new, "read_id": got, "lock": lock, "ok": got == new and lock == 1}


def main(argv=None):
    ap = base_args(__doc__.splitlines()[0], need_id=False)
    ap.add_argument("--from", dest="old", type=int, default=1, help="지금 번호(출고 1)")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--to", type=int)
    g.add_argument("--joint", help="servos.yaml의 관절 이름(예: l_knee)")
    ap.add_argument("--verify", action="store_true", help="전원을 껐다 켠 뒤 새 번호가 남았는지 본다")
    a = ap.parse_args(argv)
    new = a.to if a.to is not None else int(servo_table()["by_joint"][a.joint]["id"])
    if not 0 <= new <= 253:
        raise SystemExit("번호는 0~253")
    a.id = a.old
    port, cli = open_port(a)
    res = set_id(cli, a.old, new)
    print(f"번호 {a.old} → {new}: 다시 읽은 번호 {res['read_id']}, 잠금 {res['lock']} — {'됨' if res['ok'] else '확인 필요'}")
    if a.verify:
        ask(port, "서보 전원을 껐다 켠 뒤 Enter")
        try:
            res["after_power"] = cli.get(new, "id")
        except BusError:
            res["after_power"] = None
        print(f"전원을 다시 넣은 뒤 번호: {res['after_power']}" + ("" if res["after_power"] == new else " — 남지 않았다(EEPROM 잠금 순서를 본다)"))
    a.id = new
    save("setid", a, res)
    port.close()
    return res


if __name__ == "__main__":
    main()
