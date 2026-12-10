"""생성 파일 — 손으로 고치지 않는다. `python -m sim.v2.fw.gen`이 software/protocol/ble.yaml · gestures.yaml,
software/firmware/v2/servos.yaml · hd1910.yaml에서 다시 만든다(tests/test_v2_mobi_tool.py가 대조).

Mobi v2 폰 ↔ 보드 규약을 파이썬 표준 모듈만으로 — 보드(UNO Q 리눅스 쪽)에 복사해 저장소 없이 쓴다(mobi_console.py).
프레임 [ver u8][type u8][seq u16][payload], 선 위에서는 [0xAA][0x55][len u8][프레임][crc16 u16](리틀 엔디언).
칸 값의 단위는 폰 쪽(m/s · rad/s · 도 · mV · °C) — sim.v2.fw.phone(가짜 폰)과 같은 해석이다.
"""
import math
import struct

VERSION = 1
SYNC = b'\xaaU'
MAX_FRAME = 64
CRC_POLY = 0x8005
GESTURE_HASH = 0xAB7C
GATT = {'service': '7d2a0001-5c1e-4b7a-9f3d-8a6e21c4b500',
 'cmd': '7d2a0002-5c1e-4b7a-9f3d-8a6e21c4b500',
 'state': '7d2a0003-5c1e-4b7a-9f3d-8a6e21c4b500',
 'event': '7d2a0004-5c1e-4b7a-9f3d-8a6e21c4b500',
 'info': '7d2a0005-5c1e-4b7a-9f3d-8a6e21c4b500',
 'name_prefix': 'Mobi',
 'mtu': 247}
# 이름: (번호, 방향, ((칸, struct 형, 개수, 선 위 1이 뜻하는 크기 — None이면 그대로), …))
MESSAGES = {'HEARTBEAT': (1, 'to_board', ()),
 'SET_MODE': (16, 'to_board', (('mode', 'B', 1, None),)),
 'WALK': (17, 'to_board', (('vx', 'h', 1, 0.001), ('vy', 'h', 1, 0.001), ('wz', 'h', 1, 0.001))),
 'GAZE': (18, 'to_board', (('pan', 'h', 1, 0.01), ('tilt', 'h', 1, 0.01), ('speed', 'B', 1, None))),
 'GESTURE': (19, 'to_board', (('id', 'B', 1, None), ('side', 'B', 1, None), ('speed', 'B', 1, None))),
 'STOP': (20, 'to_board', (('level', 'B', 1, None),)),
 'JOINT_DEBUG': (31, 'to_board', (('q', 'h', 20, 0.01),)),
 'STATE': (32,
           'to_phone',
           (('mode', 'B', 1, None),
            ('flags', 'H', 1, None),
            ('batt_mv', 'H', 1, None),
            ('roll', 'h', 1, 0.01),
            ('pitch', 'h', 1, 0.01),
            ('neck_pan', 'h', 1, 0.01),
            ('neck_tilt', 'h', 1, 0.01),
            ('max_temp', 'B', 1, None),
            ('max_temp_id', 'B', 1, None))),
 'EVENT': (33, 'to_phone', (('code', 'B', 1, None), ('arg', 'H', 1, None))),
 'INFO': (34,
          'to_phone',
          (('proto', 'B', 1, None),
           ('fw_major', 'B', 1, None),
           ('fw_minor', 'B', 1, None),
           ('joints', 'B', 1, None),
           ('gesture_hash', 'H', 1, None)))}
MSG_NAME = {v[0]: k for k, v in MESSAGES.items()}
LIMITS = {'B': (0, 255), 'b': (-128, 127), 'H': (0, 65535), 'h': (-32768, 32767)}
MODES = {'OFF': 0, 'SIT': 1, 'STAND': 2, 'WALK': 3}
MODE_NAME = {v: k for k, v in MODES.items()}
FLAGS = {'FALLEN': 1, 'PHONE': 2, 'BATT_LOW': 4, 'HOT': 8, 'SERVO_ERROR': 16, 'GESTURE': 32, 'WALKING': 64}   # 비트 값
EVENTS = {'FALLEN': 1,
 'BATT_LOW': 2,
 'BATT_CUT': 3,
 'HOT': 4,
 'SERVO_ERROR': 5,
 'PHONE_OUT': 6,
 'GESTURE_DONE': 7,
 'RECONNECTED': 8,
 'MONITOR_BLOCK': 9,
 'COM_LIMIT': 10}
EVENT_NAME = {v: k for k, v in EVENTS.items()}
GESTURES = {'wave': 1, 'point': 2, 'hug': 3, 'bow': 4, 'nod': 5, 'talk': 6}
GESTURE_RESULTS = {0: 'DONE', 1: 'REFUSED', 2: 'ABORTED'}
# 서보 번호 → (관절, 한국어 이름) — servos.yaml
SERVOS = {1: ('neck_pan', '목 팬'),
 2: ('neck_tilt', '목 틸트'),
 3: ('r_shoulder_pitch', '오른 어깨 피치'),
 4: ('r_shoulder_roll', '오른 어깨 롤'),
 5: ('r_elbow', '오른 팔꿈치'),
 6: ('l_shoulder_pitch', '왼 어깨 피치'),
 7: ('l_shoulder_roll', '왼 어깨 롤'),
 8: ('l_elbow', '왼 팔꿈치'),
 9: ('r_hip_yaw', '오른 고관절 요'),
 10: ('r_hip_roll', '오른 고관절 롤'),
 11: ('r_hip_pitch', '오른 고관절 피치'),
 12: ('r_knee', '오른 무릎'),
 13: ('r_ankle_pitch', '오른 발목 피치'),
 14: ('r_ankle_roll', '오른 발목 롤'),
 15: ('l_hip_yaw', '왼 고관절 요'),
 16: ('l_hip_roll', '왼 고관절 롤'),
 17: ('l_hip_pitch', '왼 고관절 피치'),
 18: ('l_knee', '왼 무릎'),
 19: ('l_ankle_pitch', '왼 발목 피치'),
 20: ('l_ankle_roll', '왼 발목 롤')}
# 서보 답의 ERR 비트 → 이름 — hd1910.yaml protocol.status_error_bits(실물 확인 전)
SERVO_ERR_BITS = {1: 'voltage', 2: 'angle', 4: 'overheat', 8: 'overcurrent', 32: 'overload'}


def crc16(data, crc=0):
    """CRC-16(다항식 0x8005, 처음 값 0, 반사 없음) — 코어 proto_crc16과 같은 식."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ CRC_POLY) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def wrap(frame):
    """프레임 [ver][type][seq][payload] → 선 위의 모양 [AA 55][len][프레임][crc16 LE]."""
    return SYNC + bytes([len(frame)]) + bytes(frame) + struct.pack("<H", crc16(frame))


def _raw(scale, v):
    """폰 쪽 값 → 선 위 정수(0에서 먼 쪽으로 반올림 — 펌웨어의 lroundf와 같게), 형의 범위로 자른다는 것은 encode에서."""
    if scale is None:
        return int(v)
    x = v / scale
    return int(math.copysign(math.floor(abs(x) + 0.5), x))


def encode(name, **values):
    """메시지 payload: 칸 값(폰 쪽 단위 — m/s · rad/s · 도 · mV · °C) → 바이트. 빠진 칸은 0, 넘치는 값은 형의 끝 값."""
    out = b""
    for n, t, cnt, scale in MESSAGES[name][2]:
        v = values.get(n, [0] * cnt if cnt > 1 else 0)
        vs = list(v) if cnt > 1 else [v]
        if len(vs) != cnt:
            raise ValueError("%s.%s: %d개여야 한다" % (name, n, cnt))
        lo, hi = LIMITS[t]
        out += struct.pack("<" + t * cnt, *(min(max(_raw(scale, x), lo), hi) for x in vs))
    return out


def decode(name, payload):
    """payload → 칸 값(폰 쪽 단위). 모자라면 ValueError."""
    at, out = 0, {}
    for n, t, cnt, scale in MESSAGES[name][2]:
        k = struct.calcsize("<" + t * cnt)
        if len(payload) < at + k:
            raise ValueError("%s: payload가 짧다" % name)
        vs = struct.unpack_from("<" + t * cnt, payload, at)
        at += k
        vs = [x * scale for x in vs] if scale is not None else list(vs)
        out[n] = vs if cnt > 1 else vs[0]
    return out


def frame(name, seq, **values):
    """메시지 하나 → 프레임 [ver][type][seq u16][payload](선 위 틀은 wrap)."""
    return struct.pack("<BBH", VERSION, MESSAGES[name][0], seq & 0xFFFF) + encode(name, **values)


def parse(fr):
    """프레임 → {'name', 'seq', 칸…}. 모르는 번호면 name이 숫자 글자, 칸 대신 'payload'."""
    name = MSG_NAME.get(fr[1])
    m = {"name": name or str(fr[1]), "seq": fr[2] | (fr[3] << 8)}
    m.update(decode(name, fr[4:]) if name else {"payload": bytes(fr[4:])})
    return m


class Unwrap:
    """바이트 흐름에서 온전한 프레임을 꺼낸다(깨진 틀은 동기 바이트 하나만 버리고 다시 찾는다 — 코어 Link::poll과 같은 규칙)."""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                keep = 1 if self.buf[-1:] == SYNC[:1] else 0
                del self.buf[:len(self.buf) - keep]
                return out
            del self.buf[:i]
            if len(self.buf) < 3:
                return out
            n = self.buf[2]
            if n < 4 or n > MAX_FRAME:
                del self.buf[:1]
                self.bad += 1
                continue
            if len(self.buf) < 5 + n:
                return out
            fr = bytes(self.buf[3:3 + n])
            if fr[0] == VERSION and crc16(fr) == self.buf[3 + n] | (self.buf[4 + n] << 8):
                out.append(fr)
                del self.buf[:5 + n]
            else:
                del self.buf[:1]
                self.bad += 1
