"""PC 시험 도구(SPEC 6장: '앱이 나오기 전에는 PC 시험 도구가 같은 프레임을 OpenCR USB 시리얼이나 PC 블루투스로 보낸다') — 폰 대신 명령 프레임을 보내고
STATE·EVENT를 찍는다. 프레임과 UART 틀은 protocol/ble.yaml 그대로(sim/sil/harness.py의 Phone — SIL 시험에 쓰는 것과 같은 코드).

    python -m bench.phone_tool --port /dev/ttyACM0 stand wait:5 walk:0.2 wait:5 stop wait:3 off     # OpenCR USB 시리얼로
    python -m bench.phone_tool --sil stand wait:5 walk:0.2 wait:5 stop wait:3                       # 하드웨어 없이(펌웨어 SIL에)
    python -m bench.phone_tool --tcp 127.0.0.1:47600 stand wait:5 gesture:wave:1 wait:6             # 실시간 디지털 트윈(python -m sim.twin.server)에

명령: stand · sit · walk[:vx[:vy[:wz]]](걷기 모드 + 속도 m/s·m/s·rad/s) · cmd:vx[:vy[:wz]](속도만) · gaze:pan:tilt[:speed](deg, °/s) · stop(걷기를 멈추고 서기)
· gesture:이름[:side[:speed]](wave·point·hug·bow·nod·talk, side 0 두 팔·1 오른팔·2 왼팔, speed %)
· freeze(지금 자세 고정) · off(끄기 순서) · wait:초. 하트비트(5 Hz)와 WALK(20 Hz)는 저절로 보낸다. 실물로는 아직 써 보지 않았다.
"""
from __future__ import annotations

import argparse
import sys
import time

MODE_KO = {0: "끄기", 1: "앉기", 2: "서기", 3: "보행"}


class SerialBoard:
    """시리얼 포트를 Phone이 쓰는 꼴(link_in = 보낼 바이트, link_out = 받은 바이트)로 감싼다."""

    def __init__(self, port: str, baud: int):
        import serial                                         # pyserial
        self.ser = serial.Serial(port, baud, timeout=0)
        self.link_in, self.link_out = bytearray(), bytearray()

    def pump(self):
        if self.link_in:
            self.ser.write(bytes(self.link_in))
            self.link_in.clear()
        self.link_out += self.ser.read(4096)


class TcpBoard:
    """TCP 소켓(실시간 디지털 트윈의 프레임 포트 — 시리얼과 같은 바이트가 흐른다)을 같은 꼴로 감싼다."""

    def __init__(self, addr: str):
        import socket
        host, _, port = addr.rpartition(":")
        self.sock = socket.create_connection((host or "127.0.0.1", int(port)), timeout=5.0)
        self.sock.setblocking(False)
        self.link_in, self.link_out = bytearray(), bytearray()

    def pump(self):
        if self.link_in:
            try:
                n = self.sock.send(bytes(self.link_in))
                del self.link_in[:n]
            except (BlockingIOError, InterruptedError):
                pass
        try:
            data = self.sock.recv(65536)
            if data:
                self.link_out += data
        except (BlockingIOError, InterruptedError):
            pass


def apply(phone, word: str):
    """명령 한 낱말 → 프레임. wait이면 기다릴 초를 돌려준다."""
    name, *a = word.split(":")
    f = [float(x) for x in a] if name != "gesture" else []
    if name == "wait":
        return f[0] if f else 1.0
    if name in ("stand", "sit", "off"):
        phone.set_mode({"stand": "STAND", "sit": "SIT", "off": "OFF"}[name])
    elif name == "walk":
        phone.set_mode("WALK")
        phone.walk(*(f + [0.0, 0.0, 0.0])[:3])
    elif name == "cmd":
        phone.walk(*(f + [0.0, 0.0, 0.0])[:3])
    elif name == "gaze":
        phone.gaze(f[0], f[1], int(f[2]) if len(f) > 2 else 0)
    elif name == "gesture":
        phone.gesture(a[0] if not a[0].isdigit() else int(a[0]), int(a[1]) if len(a) > 1 else 0, int(a[2]) if len(a) > 2 else 0)
    elif name == "stop":
        phone.walk(0.0)
        phone.stop(0)
    elif name == "freeze":
        phone.stop(1)
    else:
        raise ValueError(f"모르는 명령: {word}")
    return 0.0


def run(words, port=None, baud=1_000_000, sil=False, log=print, tcp=None) -> dict:
    """명령 줄을 차례로 보낸다. → {"states": […], "events": […]}(마지막에 본 것까지)."""
    from sim.sil.harness import Phone
    s = None
    if sil:
        from sim.sil.harness import Sil
        s = Sil()
        board, now = s.board, (lambda: s.bus.t)
    else:
        board = TcpBoard(tcp) if tcp else SerialBoard(port, baud)
        t0 = time.monotonic()
        now = lambda: time.monotonic() - t0
    phone = Phone(board)
    seen = {"ev": 0, "t_print": -1.0}

    def spin(seconds):
        t_end = now() + seconds
        while now() < t_end:
            if s is not None:
                s.phone = phone
                s.run(0.01)
            else:
                phone.tick(now())
                board.pump()
                time.sleep(0.005)
            for e in phone.events[seen["ev"]:]:
                log(f"[{e['t']:7.2f}] EVENT {e['name']} arg={e['arg']}")
            seen["ev"] = len(phone.events)
            if phone.states and now() - seen["t_print"] >= 1.0:
                st = phone.states[-1]
                seen["t_print"] = now()
                log(f"[{st['t']:7.2f}] 모드 {MODE_KO.get(st['mode'], st['mode'])} flags 0x{st['flags']:04x} 배터리 {st['batt_mv'] / 1000:.1f} V 기울기 {st['roll']:+.1f} {st['pitch']:+.1f}° 목 {st['neck_pan']:+.0f} {st['neck_tilt']:+.0f}° 최고 온도 {st['max_temp']} °C(ID {st['max_temp_id']})")
    spin(0.5)
    if phone.info:
        log(f"INFO {phone.info}")
    for w in words:
        log(f"> {w}")
        spin(max(apply(phone, w), 0.05))
    return {"states": phone.states, "events": phone.events, "info": phone.info}


def main(argv=None):
    ap = argparse.ArgumentParser(description="폰 대신 명령 프레임을 보내는 PC 시험 도구")
    ap.add_argument("--port")
    ap.add_argument("--baud", type=int, default=1_000_000)
    ap.add_argument("--sil", action="store_true", help="하드웨어 없이 펌웨어 SIL에")
    ap.add_argument("--tcp", help="실시간 디지털 트윈의 프레임 포트(host:port)")
    ap.add_argument("words", nargs="+")
    a = ap.parse_args(argv)
    if not a.sil and not a.port and not a.tcp:
        ap.error("--port, --tcp 또는 --sil")
    run(a.words, a.port, a.baud, a.sil, tcp=a.tcp)
    return 0


if __name__ == "__main__":
    sys.exit(main())
