"""레지스터 표 전체 읽기 → hd1910.yaml과 대조. 다른 값과 yaml에 없는 주소를 모두 적는다.

    python -m bench.hd1910.dump --port /dev/ttyUSB0 --id 1            # 0~95번 주소
    python -m bench.hd1910.dump --dry-run

| 무엇 | 어떻게 본다 |
| --- | --- |
| 쓰는 레지스터(access rw) | yaml의 default(출고 값 · 가짜 버스의 처음 값)와 같은가. default에 출처가 없는 것도 있다 — 표의 '출처' 칸 |
| 읽기만 하는 레지스터(access r) | 지금 값이 말이 되는가(전압 4~9 V · 온도 0~80 °C · 위치 0~4095 · 멈춘 채 속도 0 근처) |
| yaml에 없는 주소 | 모두 적는다. 0이 아니면 '값 있음'(모델 번호 · 펌웨어 판 · 각도 한계 · 데드존일 수 있다) |
| 읽히지 않는 주소 | 묶음 읽기가 안 되면 한 바이트씩 다시 — 그래도 안 되면 '읽기 안 됨' |

토크는 끈 채로, 서보는 가만히 둔다. 결과의 `raw`(주소마다 바이트)를 `hd1910.yaml`을 고칠 때 쓴다.
"""
from __future__ import annotations

from bench.hd1910.common import base_args, save, table
from bench.hd1910.port import BusError, open_port
from sim.v2.fw.bus import MAP, reg_decode

PLAUSIBLE = {                                   # 읽기만 하는 값의 말이 되는 범위(레지스터 단위, 서보가 멈춰 있을 때)
    "present_position": (0, 4095),
    "present_speed": (-2, 2),
    "present_load": (-50, 50),
    "present_voltage": (40, 90),
    "present_temperature": (0, 80),
    "moving": (0, 0),
    "present_current": (-50, 50),
}


def read_all(cli, sid: int, end: int, block: int = 16) -> dict:
    """주소 → 바이트(읽히지 않으면 None)."""
    raw = {}
    for a0 in range(0, end, block):
        n = min(block, end - a0)
        try:
            d = cli.read_raw(sid, a0, n)
            raw.update({a0 + k: d[k] for k in range(n)})
        except BusError:
            for a in range(a0, a0 + n):
                try:
                    raw[a] = cli.read_raw(sid, a, 1)[0]
                except BusError:
                    raw[a] = None
    return raw


def compare(raw: dict) -> dict:
    """yaml과 대조 → {'rows': 레지스터마다, 'mismatch': [...], 'missing': [...], 'unreadable': [...]}."""
    rows, mismatch, covered = [], [], set()
    for r in MAP["registers"]:
        name, addr, size = r["name"], r["addr"], r["size"]
        covered.update(range(addr, addr + size))
        b = [raw.get(addr + k) for k in range(size)]
        if any(x is None for x in b):
            rows.append({"name": name, "addr": addr, "value": None, "verdict": "읽기 안 됨"})
            mismatch.append({"name": name, "addr": addr, "why": "읽기 안 됨"})
            continue
        v = reg_decode(name, bytes(b))
        if r["access"] == "r":
            lo, hi = PLAUSIBLE.get(name, (None, None))
            ok = lo is None or lo <= v <= hi
            why = None if ok else f"값 {v}이(가) {lo}~{hi} 밖 — 주소 · 크기 · 부호 · 눈금을 본다"
            exp = f"{lo}~{hi}" if lo is not None else "—"
        else:
            ok = v == r["default"]
            why = None if ok else f"yaml default {r['default']} ≠ 읽은 값 {v}"
            exp = r["default"]
        rows.append({"name": name, "addr": addr, "value": v, "expect": exp, "verdict": "같음" if ok else "다름", "src": ",".join(r.get("src", []))})
        if not ok:
            mismatch.append({"name": name, "addr": addr, "value": v, "expect": exp, "why": why})
    missing = [{"addr": a, "value": raw[a], "nonzero": bool(raw[a])} for a in sorted(raw) if a not in covered and raw[a] is not None]
    unreadable = [a for a in sorted(raw) if raw[a] is None]
    return {"rows": rows, "mismatch": mismatch, "missing": missing, "unreadable": unreadable}


def main(argv=None):
    ap = base_args(__doc__.splitlines()[0])
    ap.add_argument("--end", type=int, default=96, help="이 주소 앞까지 읽는다")
    ap.add_argument("--dry-poke", default="", help="가짜 서보의 메모리를 바꿔 둔다(시험용): '22=25,24=7' = 주소=바이트")
    a = ap.parse_args(argv)
    port, cli = open_port(a)
    if a.dry_run and a.dry_poke:
        s = port.bus.servos[a.id]
        for item in a.dry_poke.split(","):
            k, v = item.split("=")
            s.mem[int(k)] = int(v)
    if not cli.ping(a.id):
        raise SystemExit(f"ID {a.id} 답 없음 — 먼저 python -m bench.hd1910.scan")
    raw = read_all(cli, a.id, a.end)
    res = compare(raw)
    print(table([[r["addr"], r["name"], r["value"], r.get("expect"), r["verdict"], r.get("src")] for r in res["rows"]],
                ["주소", "이름", "읽은 값", "yaml(기대)", "판정", "출처"]))
    print()
    if res["mismatch"]:
        print(f"다른 값 {len(res['mismatch'])}개:")
        for m in res["mismatch"]:
            print(f"  - {m['addr']} {m['name']}: {m['why']}")
    nz = [m for m in res["missing"] if m["nonzero"]]
    print(f"yaml에 없는 주소 {len(res['missing'])}개(그 가운데 값이 0이 아닌 것 {len(nz)}개):")
    print("  " + " ".join(f"{m['addr']}={m['value']}" + ("*" if m["nonzero"] else "") for m in res["missing"]))
    if nz:
        print("  * = 값 있음 — 뜻을 모른다. 서보 자료 · 공개 코드에서 찾아 hd1910.yaml에 더한다")
    if res["unreadable"]:
        print(f"읽기 안 됨: {res['unreadable']}")
    save("dump", a, {"raw": {str(k): v for k, v in raw.items()}, **res})
    port.close()
    return res


if __name__ == "__main__":
    main()
