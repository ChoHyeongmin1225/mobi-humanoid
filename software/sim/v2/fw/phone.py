"""가짜 폰(PC 시험) — v2 펌웨어 코어(software/firmware/v2/core/proto.*)와 같은 규약의 바이트를 만들고 푼다. 파이썬만 쓴다.

규약은 software/protocol/ble.yaml(메시지 · 모드 · 비트 · 사건)과 gestures.yaml(몸짓 번호)에서 읽는다 — 이 파일에 번호를 적지 않는다.
틀: 프레임 [ver u8][type u8][seq u16][payload], 선 위에서는 [0xAA][0x55][len u8][프레임][crc16 u16](리틀 엔디언).
펌웨어와 따로 구현했다(서로 확인하려고). gen.py가 헤더를 만들 때도 spec()을 쓴다.

    ph = Phone()
    ph.heartbeat(); ph.set_mode("STAND"); ph.walk(0.2, 0, 0.1)
    link_in = ph.take()            # 로봇 쪽(리눅스 다리 → 코어)으로 보낼 바이트
    ph.feed(link_out)              # 로봇이 보낸 바이트 → ph.states · ph.events · ph.info

단위(ble.yaml 주석): 걷기 m/s · rad/s(선 위 mm/s · mrad/s), 각은 도(선 위 0.01°), 배터리 mV, 온도 °C — 폰 앱과 v1 가짜 폰과 같게 도로 둔다.
"""
from __future__ import annotations

import json
import math
import struct
import zlib
from pathlib import Path

import yaml

PROTOCOL = Path(__file__).resolve().parents[3] / "protocol"
BLE = PROTOCOL / "ble.yaml"
GESTURES = PROTOCOL / "gestures.yaml"
TYPES = {"u8": "B", "i8": "b", "u16": "H", "i16": "h"}

# 칸마다 선 위 값 1이 뜻하는 크기(폰 쪽 단위) — ble.yaml 주석의 단위. 여기 없는 칸은 선 위 값 그대로(번호 · 비트 · mV · °C · °/s · %)
SCALE = {
    "WALK": {"vx": (1e-3, "m/s"), "vy": (1e-3, "m/s"), "wz": (1e-3, "rad/s")},
    "GAZE": {"pan": (0.01, "deg"), "tilt": (0.01, "deg")},
    "JOINT_DEBUG": {"q": (0.01, "deg")},
    "STATE": {"roll": (0.01, "deg"), "pitch": (0.01, "deg"), "neck_pan": (0.01, "deg"), "neck_tilt": (0.01, "deg")},
}


def crc16(data: bytes, crc: int = 0) -> int:
    """CRC-16(다항식 0x8005, 반사 없음 — 서보 버스 DYNAMIXEL 2.0과 같은 식). ble.yaml uart.crc."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def gesture_hash(gestures: dict) -> int:
    """몸짓 목록의 해시(INFO gesture_hash) — v1(sim.sil.gen)과 같은 식."""
    return zlib.crc32(json.dumps({k: v["id"] for k, v in sorted(gestures.items())}, sort_keys=True).encode()) & 0xFFFF


def spec(ble=BLE, gestures=GESTURES) -> dict:
    """ble.yaml · gestures.yaml → 메시지마다 번호 · 방향 · 칸(이름, 형, 개수, 자리) · 크기, 그리고 나머지 표."""
    Y = yaml.safe_load(Path(ble).read_text(encoding="utf-8"))
    G = yaml.safe_load(Path(gestures).read_text(encoding="utf-8"))["gestures"]
    c = Y["uart"]["crc"]
    assert int(c["poly"]) == 0x8005 and int(c["init"]) == 0 and c["over"] == "frame", "CRC 식이 crc16()과 다르다"
    msgs = {}
    for name, (typ, direction, fields) in Y["messages"].items():
        fl, at = [], 0
        for f in fields:
            n, t = f.split(":")
            cnt = 1
            if "x" in t:
                t, cnt = t.split("x")
            assert t in TYPES, f"{name}.{n}: 모르는 형 {t}"
            fl.append((n, t, int(cnt), at))
            at += struct.calcsize("<" + TYPES[t]) * int(cnt)
        msgs[name] = {"type": int(typ), "dir": direction, "fields": fl, "size": at}
    assert len({m["type"] for m in msgs.values()}) == len(msgs), "메시지 번호가 겹친다"
    assert max(m["size"] for m in msgs.values()) <= int(Y["uart"]["max_frame"]) - 4, "max_frame에 들어가지 않는 메시지가 있다"
    for name, cols in SCALE.items():
        names = {n for n, *_ in msgs[name]["fields"]}
        assert set(cols) <= names, f"SCALE의 {name} 칸이 ble.yaml에 없다: {sorted(set(cols) - names)}"
    return {"Y": Y, "gestures": G, "messages": msgs, "gesture_hash": gesture_hash(G)}


S = spec()
Y = S["Y"]
MSG = {k: m["type"] for k, m in S["messages"].items()}
MSG_NAME = {v: k for k, v in MSG.items()}
MODES = {k: int(v) for k, v in Y["modes"].items()}
FLAGS = {k: 1 << int(v) for k, v in Y["flags"].items()}
EVENTS = {k: int(v) for k, v in Y["events"].items()}
EVENT_NAME = {v: k for k, v in EVENTS.items()}
GESTURE = {k: int(v["id"]) for k, v in S["gestures"].items()}
GEST_RESULT = {int(v): k.lower() for k, v in Y["gesture_results"].items()}     # EVENT GESTURE_DONE arg의 윗바이트
VERSION = int(Y["version"])
SYNC = bytes(int(b) for b in Y["uart"]["sync"])
MAX_FRAME = int(Y["uart"]["max_frame"])


def _raw(name: str, field: str, v) -> int:
    """폰 쪽 값 → 선 위 정수. 반올림은 0에서 먼 쪽으로(펌웨어의 lroundf와 같게 — 파이썬 round는 짝수 쪽)."""
    k = SCALE.get(name, {}).get(field)
    if not k:
        return int(v)
    x = v / k[0]
    return int(math.copysign(math.floor(abs(x) + 0.5), x))


def _limit(t: str, x: int) -> int:
    """선 위 형의 범위로 자른다(넘치면 끝 값)."""
    bits = 8 if t in ("u8", "i8") else 16
    lo, hi = (-(1 << (bits - 1)), (1 << (bits - 1)) - 1) if t[0] == "i" else (0, (1 << bits) - 1)
    return min(max(x, lo), hi)


def encode(name: str, **values) -> bytes:
    """메시지 payload: 칸 값(폰 쪽 단위, 배열은 목록) → 바이트. 빠진 칸은 0."""
    out = b""
    for n, t, cnt, _at in S["messages"][name]["fields"]:
        v = values.get(n, [0] * cnt if cnt > 1 else 0)
        vs = list(v) if cnt > 1 else [v]
        assert len(vs) == cnt, f"{name}.{n}: {cnt}개여야 한다"
        out += struct.pack("<" + TYPES[t] * cnt, *(_limit(t, _raw(name, n, x)) for x in vs))
    return out


def decode(name: str, payload: bytes) -> dict:
    """payload → 칸 값(폰 쪽 단위). 크기가 모자라면 ValueError."""
    m = S["messages"][name]
    if len(payload) < m["size"]:
        raise ValueError(f"{name}: payload {len(payload)}바이트 < {m['size']}")
    out = {}
    for n, t, cnt, at in m["fields"]:
        vs = struct.unpack_from("<" + TYPES[t] * cnt, payload, at)
        k = SCALE.get(name, {}).get(n)
        vs = [x * k[0] for x in vs] if k else list(vs)
        out[n] = vs if cnt > 1 else vs[0]
    return out


def wire(type_: int, seq: int, payload: bytes = b"") -> bytes:
    """프레임 하나를 선 위 바이트로."""
    frame = struct.pack("<BBH", VERSION, type_, seq & 0xFFFF) + bytes(payload)
    assert len(frame) <= MAX_FRAME
    return SYNC + bytes([len(frame)]) + frame + struct.pack("<H", crc16(frame))


class Stream:
    """선 위 바이트 → 프레임(type, seq, payload). 깨진 것은 세고 버린다 — 펌웨어 Link와 같은 다시 맞추기(동기 바이트 하나만 버리고 다시 찾음)."""

    def __init__(self):
        self.buf = bytearray()
        self.n_rx = self.n_bad = 0

    def _ok(self, i: int) -> bool:
        b = self.buf
        if len(b) < i + 3 or b[i:i + 2] != SYNC:
            return False
        n = b[i + 2]
        if n < 4 or n > MAX_FRAME or len(b) < i + 5 + n:
            return False
        fr = bytes(b[i + 3:i + 3 + n])
        return fr[0] == VERSION and crc16(fr) == b[i + 3 + n] | (b[i + 4 + n] << 8)

    def feed(self, data: bytes) -> list:
        self.buf += data
        b, out = self.buf, []
        while True:
            i = b.find(SYNC)
            if i < 0:
                del b[:max(0, len(b) - 1) if b[-1:] == SYNC[:1] else len(b)]
                return out
            del b[:i]
            if len(b) < 3:
                return out
            n = b[2]
            if n < 4 or n > MAX_FRAME:
                del b[:1]
                self.n_bad += 1
                continue
            if len(b) < 5 + n:                       # 덜 왔다 — 뒤에 온전한 프레임이 있으면 이것은 잘린 것
                j = next((j for j in range(1, len(b) - 1) if self._ok(j)), 0)
                if not j:
                    return out
                del b[:j]
                self.n_bad += 1
                continue
            if not self._ok(0):
                del b[:1]
                self.n_bad += 1
                continue
            fr = bytes(b[3:3 + n])
            del b[:5 + n]
            self.n_rx += 1
            out.append((fr[1], fr[2] | (fr[3] << 8), fr[4:]))


class Phone:
    """폰 쪽: 보낼 바이트를 쌓고(take로 꺼냄), 로봇이 보낸 바이트를 풀어 모은다."""

    def __init__(self, seq: int = 0):
        self.seq = seq & 0xFFFF
        self.out = bytearray()
        self.rx = Stream()
        self.states, self.events, self.info, self.other = [], [], None, []

    # 보내기 — 돌려주는 값은 이번에 만든 선 위 바이트(out에도 쌓인다)
    def send(self, name: str, **values) -> bytes:
        self.seq = (self.seq + 1) & 0xFFFF
        w = wire(MSG[name], self.seq, encode(name, **values))
        self.out += w
        return w

    def heartbeat(self) -> bytes:
        return self.send("HEARTBEAT")

    def set_mode(self, mode) -> bytes:
        """mode: 'OFF' · 'SIT' · 'STAND' · 'WALK' 또는 번호."""
        return self.send("SET_MODE", mode=MODES[mode] if isinstance(mode, str) else int(mode))

    def walk(self, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0) -> bytes:
        """앞 · 옆 m/s, 돌기 rad/s."""
        return self.send("WALK", vx=vx, vy=vy, wz=wz)

    def gaze(self, pan_deg: float, tilt_deg: float, speed_dps: int = 0) -> bytes:
        """목의 관절 각(도), 속도 °/s(0 = 기본)."""
        return self.send("GAZE", pan=pan_deg, tilt=tilt_deg, speed=speed_dps)

    def gesture(self, name, side: int = 0, speed: int = 0) -> bytes:
        """몸짓: gestures.yaml의 이름(또는 번호), side 0 두 팔 · 1 오른팔 · 2 왼팔, speed %(0 = 100)."""
        return self.send("GESTURE", id=GESTURE[name] if isinstance(name, str) else int(name), side=side, speed=speed)

    def stop(self, level: int = 0) -> bytes:
        """0 걷기를 멈추고 서기, 1 지금 자세 고정."""
        return self.send("STOP", level=level)

    def joint_debug(self, q_deg) -> bytes:
        return self.send("JOINT_DEBUG", q=list(q_deg))

    def take(self) -> bytes:
        """쌓인 보낼 바이트를 꺼낸다."""
        b = bytes(self.out)
        self.out.clear()
        return b

    # 받기
    def feed(self, data: bytes, t: float | None = None) -> list:
        """로봇이 보낸 바이트 → 풀린 메시지 목록 [{'name', 'seq', 't', 칸…}]. STATE · EVENT · INFO는 states · events · info에도 둔다."""
        got = []
        for typ, seq, p in self.rx.feed(data):
            name = MSG_NAME.get(typ)
            try:
                m = {"name": name or str(typ), "seq": seq, "t": t, **(decode(name, p) if name else {"payload": p})}
            except ValueError:
                self.rx.n_bad += 1
                continue
            if name == "STATE":
                self.states.append(m)
            elif name == "EVENT":
                m["event"] = EVENT_NAME.get(m["code"], str(m["code"]))
                self.events.append(m)
            elif name == "INFO":
                self.info = m
            else:
                self.other.append(m)
            got.append(m)
        return got

    def event_names(self) -> list:
        return [e["event"] for e in self.events]

    def gesture_results(self) -> list:
        """받은 GESTURE_DONE → [(시각, 몸짓 번호, 'done' · 'refused' · 'aborted')]."""
        return [(e["t"], e["arg"] & 0xFF, GEST_RESULT.get(e["arg"] >> 8, str(e["arg"] >> 8))) for e in self.events if e["event"] == "GESTURE_DONE"]
