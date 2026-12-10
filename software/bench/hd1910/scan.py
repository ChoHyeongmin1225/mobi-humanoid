"""서보 찾기 — 통신 속도마다 번호 0~253에 핑을 보내 답하는 서보를 적는다.

    python -m bench.hd1910.scan --port /dev/ttyUSB0                # 1 Mbps만(출고 값이라는 곳이 많다)
    python -m bench.hd1910.scan --port /dev/ttyUSB0 --all-bauds    # 8가지 속도 모두(1 Mbps에 없을 때)
    python -m bench.hd1910.scan --dry-run

찾은 서보마다 위치 · 전압 · 온도를 한 번 읽어 같이 적는다. 어댑터가 보낸 바이트를 되돌려 주는지(에코)도 알려 준다.
"""
from __future__ import annotations

from bench.hd1910.common import base_args, ids_arg, save, table
from bench.hd1910.port import BAUDS, BusError, open_port


def scan(port, cli, bauds, ids=range(0, 254), stop_on_found: bool = True) -> list:
    found = []
    for b in bauds:
        port.set_baud(b)
        for sid in ids:
            if cli.ping(sid, tries=0):
                row = {"baud": b, "id": sid}
                try:
                    st = cli.state(sid)
                    row.update(position=st["present_position"], volts=st["present_voltage"] / 10, temp_c=st["present_temperature"])
                except BusError:
                    pass
                found.append(row)
        if found and stop_on_found:
            break
    return found


def main(argv=None):
    ap = base_args(__doc__.splitlines()[0], need_id=False)
    ap.add_argument("--all-bauds", action="store_true", help="찾아도 멈추지 않고 8가지 속도를 모두 본다")
    ap.add_argument("--max-id", type=int, default=253)
    ap.add_argument("--dry-ids", default="1", help="가짜 버스의 서보 번호(예: 1 · 1,2 · all)")
    ap.add_argument("--dry-baud-index", type=int, default=0, help="가짜 서보의 통신 속도 레지스터 값(0 = 1 Mbps)")
    a = ap.parse_args(argv)
    a.dry_ids_list = ids_arg(a.dry_ids)
    port, cli = open_port(a)
    if a.dry_run and a.dry_baud_index:
        for s in port.bus.servos.values():
            s.put("baud", a.dry_baud_index)
    bauds = [a.baud] + [b for b in BAUDS if b != a.baud]          # 1 Mbps에 없으면 다음 속도로
    found = scan(port, cli, bauds, range(0, a.max_id + 1), stop_on_found=not a.all_bauds)
    port.set_baud(a.baud)
    print(table([[r["baud"], r["id"], r.get("position"), r.get("volts"), r.get("temp_c")] for r in found],
                ["통신 속도", "번호", "위치(걸음)", "전압(V)", "온도(°C)"]) if found else "답하는 서보가 없다 — 전원 · 케이블 방향(신호 핀) · 어댑터를 본다")
    if port.echo_seen:
        print("어댑터가 보낸 바이트를 되돌려 준다(에코) — 스크립트가 알아서 떼어 낸다")
    ids = [r["id"] for r in found]
    if len(ids) != len(set(ids)):
        print("같은 번호가 여러 속도에서 답했다 — 서보를 하나씩 꽂는다")
    save("scan", a, {"found": found, "echo": port.echo_seen})
    port.close()
    return found


if __name__ == "__main__":
    main()
