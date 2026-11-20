"""서보 설정 스크립트(단계 4-1) — 조립하기 전에 서보를 하나씩 U2D2(또는 OpenCR의 USB–DXL 통로)에 꽂고 조립 설명서 2장의 표대로 설정한다.

    python -m bench.servo_config --port /dev/ttyUSB0 --joint l_knee        # 공장 값(ID 1 · 57,600 bps) 서보 하나를 왼 무릎으로
    python -m bench.servo_config --port /dev/ttyUSB0 --id 18               # 같은 일을 ID로
    python -m bench.servo_config --port /dev/ttyUSB0 --check               # 다 조립한 버스(2 Mbps)의 20개를 표와 대조만(쓰지 않는다)
    python -m bench.servo_config --dry-run --joint l_knee                  # 하드웨어 없이(가짜 서보) 무엇을 쓰는지 본다
    python -m bench.servo_config --table                                   # 표만 찍는다

하는 일: ① 서보 찾기(공장 값 → 이미 설정된 값 순서로) ② 모델이 그 관절의 서보인지 확인(다르면 멈춘다) ③ 토크 끄기 ④ EEPROM 쓰기 —
Return Delay Time → Drive Mode → Operating Mode → Temperature Limit → PWM Limit → (XM430) Current Limit → Max/Min Position Limit → ID → Baud Rate.
Drive Mode를 위치 한계보다 먼저 쓴다(반대 비트를 켜면 위치 값의 방향이 뒤집힌다 — 스스로 정한 것 124). ⑤ 새 ID·2 Mbps로 다시 읽어 대조.
표는 펌웨어의 부팅 대조(firmware/gen/servo_data.h)와 같은 원본이다(sim.sil.gen.servo_table = cad.docs51.servo_rows).
서보는 **하나씩만** 꽂는다 — 공장 값은 모두 ID 1이라 둘을 같이 꽂으면 답이 섞인다. 실물 시험 전이라 --dry-run과 tests/test_servo_config.py로만 확인했다.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

from bench.servo_bus import dxl_packet, dxl_parse, le_bytes, le_int

HERE = Path(__file__).resolve().parent
LOG = HERE / "results" / "servo_config.json"
BAUD = {0: 9600, 1: 57600, 2: 115200, 3: 1_000_000, 4: 2_000_000, 5: 3_000_000, 6: 4_000_000}
FACTORY = (57600, 1)
# 쓰는 순서대로 (이름, 주소, 바이트 수)
ITEMS = [("return_delay", 9, 1), ("drive_mode", 10, 1), ("op_mode", 11, 1), ("temp_limit", 31, 1), ("pwm_limit", 36, 2), ("current_limit", 38, 2),
         ("max_pos", 48, 4), ("min_pos", 52, 4)]


class SerialPort:
    def __init__(self, port: str, baud: int, echo: bool = False):
        import serial                                         # pyserial
        self.ser = serial.Serial(port, baud, timeout=0.02)
        self.echo = echo

    def set_baud(self, bps: int):
        self.ser.baudrate = int(bps)
        time.sleep(0.05)

    def xfer(self, pkt: bytes, expect: bool = True, timeout: float = 0.1):
        self.ser.reset_input_buffer()
        self.ser.write(pkt)
        if self.echo:
            self.ser.read(len(pkt))
        if not expect:
            return None
        buf, t0 = b"", time.monotonic()
        while time.monotonic() - t0 < timeout:
            buf += self.ser.read(64)
            r = dxl_parse(buf)
            if r:
                return r
        return None


class SimPort:
    """가짜 버스(sim.sil.bus.SimBus) — --dry-run과 시험용."""

    def __init__(self, bus):
        self.bus = bus

    def set_baud(self, bps: int):
        self.bus.set_baud(bps)

    def xfer(self, pkt: bytes, expect: bool = True, timeout: float = 0.1):
        self.bus.write(pkt)
        if not expect:
            return None
        buf = self.bus.read(256, int(timeout * 1e6))
        return dxl_parse(buf) if buf else None


def ping(port, sid: int):
    """→ (모델 번호, 펌웨어 버전) 또는 None."""
    r = port.xfer(dxl_packet(sid, 0x01))
    if not r or r[0] != sid or len(r[2]) < 3:
        return None
    return r[2][0] | (r[2][1] << 8), r[2][2]


def read(port, sid: int, addr: int, size: int) -> int:
    r = port.xfer(dxl_packet(sid, 0x02, (*le_bytes(addr, 2), *le_bytes(size, 2))))
    if not r or r[1] & 0x7F or len(r[2]) != size:
        raise IOError(f"ID {sid} 주소 {addr} 읽기 실패" + (f"(오류 0x{r[1]:02x})" if r else "(답 없음)"))
    return le_int(r[2])


def write(port, sid: int, addr: int, size: int, value: int, expect: bool = True):
    r = port.xfer(dxl_packet(sid, 0x03, (*le_bytes(addr, 2), *le_bytes(int(value) & ((1 << (8 * size)) - 1), size))), expect)
    if expect and (not r or r[1] & 0x7F):
        raise IOError(f"ID {sid} 주소 {addr}에 {value} 쓰기 실패" + (f"(오류 0x{r[1]:02x})" if r else "(답 없음)"))


def wanted(row: dict, common: dict) -> dict:
    """그 관절의 서보가 가져야 할 EEPROM 값."""
    w = {"return_delay": common["return_delay"], "drive_mode": row["reverse"], "op_mode": row["op_mode"], "temp_limit": common["temp_limit"],
         "pwm_limit": row["pwm_limit"], "max_pos": row["max_pos"], "min_pos": row["min_pos"]}
    if row["current_limit"]:
        w["current_limit"] = row["current_limit"]
    return w


def find(port, row: dict, common: dict, log=print):
    """서보를 찾는다: 공장 값(57,600 bps · ID 1) → 이미 설정된 값(2 Mbps · 그 관절의 ID) → 2 Mbps · ID 1 → 57,600 · 그 ID. → (통신 속도, ID, 모델, 펌웨어)."""
    for bps, sid in (FACTORY, (common["baud_bps"], row["id"]), (common["baud_bps"], 1), (FACTORY[0], row["id"])):
        port.set_baud(bps)
        r = ping(port, sid)
        if r:
            log(f"찾음: {bps:,} bps · ID {sid} · 모델 {r[0]} · 펌웨어 {r[1]}")
            return bps, sid, r[0], r[1]
    raise IOError("서보가 답하지 않는다 — 전원·케이블, 그리고 서보를 하나만 꽂았는지 확인")


def configure(port, row: dict, common: dict, log=print) -> dict:
    """서보 하나를 row(서보 설정 표의 한 줄)대로 설정하고 다시 읽어 대조한다. → 기록 사전."""
    bps, sid, model, fwv = find(port, row, common, log)
    if model != row["model"]:
        raise ValueError(f"모델이 다르다: 이 관절({row['joint']})은 {row['model_name']}(모델 번호 {row['model']})인데 꽂힌 서보는 {model}")
    write(port, sid, 64, 1, 0)                                # 토크 끄기(EEPROM은 토크가 꺼져 있을 때만 쓴다)
    W = wanted(row, common)
    changed = []
    for name, addr, size in ITEMS:
        if name not in W:
            continue
        cur = read(port, sid, addr, size)
        want = W[name] if name != "drive_mode" else (cur & ~1) | W[name]      # Drive Mode는 0번 비트(방향)만 바꾼다
        if cur != want:
            write(port, sid, addr, size, want)
            changed.append((name, cur, want))
    if sid != row["id"]:
        write(port, sid, 7, 1, row["id"])
        changed.append(("id", sid, row["id"]))
        sid = row["id"]
    if bps != common["baud_bps"]:
        write(port, sid, 8, 1, common["baud_code"], expect=False)            # 통신 속도를 바꾸면 답이 새 속도로 올 수 있어 기다리지 않는다
        changed.append(("baud", bps, common["baud_bps"]))
        port.set_baud(common["baud_bps"])
    bad = verify(port, row, common)
    for name, cur, want in changed:
        log(f"  {name}: {cur} → {want}")
    log("대조: " + ("모두 맞음" if not bad else f"다름 {bad}"))
    return {"id": row["id"], "joint": row["joint"], "model": model, "firmware": fwv, "changed": [c[0] for c in changed], "ok": not bad, "bad": bad}


def verify(port, row: dict, common: dict) -> list:
    """설정된 통신 속도·ID로 읽어 표와 다른 항목 [(이름, 읽은 값, 바라는 값)]. 답이 없으면 [("ping", None, ID)]."""
    port.set_baud(common["baud_bps"])
    r = ping(port, row["id"])
    if not r:
        return [("ping", None, row["id"])]
    bad = [("model", r[0], row["model"])] if r[0] != row["model"] else []
    W = wanted(row, common)
    for name, addr, size in ITEMS:
        if name in W:
            cur = read(port, row["id"], addr, size)
            cur = cur & 1 if name == "drive_mode" else cur
            if cur != W[name]:
                bad.append((name, cur, W[name]))
    return bad


def check_all(port, rows: list, common: dict, log=print) -> dict:
    """다 조립한 버스의 서보 20개를 표와 대조만 한다(펌웨어의 부팅 대조와 같은 항목 + Return Delay Time·Temperature Limit)."""
    out = {}
    for row in rows:
        bad = verify(port, row, common)
        out[row["id"]] = bad
        log(f"ID {row['id']:2d} {row['joint']:18s} " + ("맞음" if not bad else f"다름 {bad}"))
    return out


def table_text(rows, common) -> str:
    L = [f"공통: 통신 속도 {common['baud_bps']:,} bps(값 {common['baud_code']}), Return Delay Time {common['return_delay']}, Temperature Limit {common['temp_limit']}, PWM Limit 885",
         "ID  관절                모델            방향  모드  위치 한계(최소~최대)  전류 제한"]
    for r in rows:
        L.append(f"{r['id']:2d}  {r['joint']:18s}  {r['model_name']:14s}  {'반대' if r['reverse'] else '정  '}  {r['op_mode']}     {r['min_pos']:4d} ~ {r['max_pos']:4d}          {r['current_limit'] or '–'}")
    return "\n".join(L)


def main(argv=None):
    from sim.sil import gen
    ap = argparse.ArgumentParser(description="서보 설정(조립 설명서 2장의 표대로)")
    ap.add_argument("--port")
    ap.add_argument("--joint")
    ap.add_argument("--id", type=int)
    ap.add_argument("--check", action="store_true", help="다 조립한 버스의 20개를 표와 대조만")
    ap.add_argument("--dry-run", action="store_true", help="가짜 서보로(하드웨어 없이)")
    ap.add_argument("--table", action="store_true")
    ap.add_argument("--echo", action="store_true", help="보낸 바이트가 되돌아오는 어댑터")
    a = ap.parse_args(argv)
    rows, common = gen.servo_table(), gen.SERVO_COMMON
    if a.table:
        print(table_text(rows, common))
        return 0
    if a.check:
        if a.dry_run:
            from sim.sil.bus import SimBus
            port = SimPort(SimBus(rows, common))
        else:
            port = SerialPort(a.port, common["baud_bps"], a.echo)
        bad = check_all(port, rows, common)
        return 1 if any(bad.values()) else 0
    row = next((r for r in rows if r["joint"] == a.joint or r["id"] == a.id), None)
    if row is None:
        ap.error("--joint 관절 이름이나 --id 번호를 준다(--table로 표를 본다)")
    if a.dry_run:
        from sim.sil.bus import factory_bus
        port = SimPort(factory_bus(row))
    else:
        port = SerialPort(a.port, FACTORY[0], a.echo)
    print(f"{row['joint']}(ID {row['id']}, {row['model_name']})로 설정한다")
    rec = configure(port, row, common)
    if not a.dry_run:
        LOG.parent.mkdir(parents=True, exist_ok=True)
        hist = json.loads(LOG.read_text(encoding="utf-8")) if LOG.exists() else []
        hist.append({**rec, "time": time.strftime("%Y-%m-%d %H:%M:%S")})
        LOG.write_text(json.dumps(hist, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"서보 몸체에 ID {row['id']}를 적어 둔다. 기록: {LOG}")
    return 0 if rec["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
