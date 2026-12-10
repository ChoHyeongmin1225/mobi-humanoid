#!/usr/bin/env python3
"""Mobi v2 — UNO Q 리눅스 쪽 다리: 폰(BLE GATT) ↔ 마이크로컨트롤러의 펌웨어 코어(Bridge RPC). 판단은 하지 않는다.

v1의 XIAO ESP32S3 브리지(software/firmware/ble_bridge)와 같은 일을 한다. 살아 있음 감시와 안전 동작은 코어가 하므로
이 프로그램이 멈추거나 죽어도 로봇은 0.5초 뒤 걷기를 멈추고 선다.

    폰 → cmd 특성(Write Without Response, 암호화): 프레임 [ver][type][seq u16][payload]
         → 앞에 0xAA 0x55 + 길이, 뒤에 CRC-16을 붙여 → 라우터에 알림 'mobi_rx'(바이너리 하나) → 마이크로컨트롤러
    마이크로컨트롤러 → 알림 'mobi_tx'(바이트 묶음) → 틀을 다시 맞춰 STATE는 state 특성 Notify, EVENT는 event 특성 Indicate,
         INFO는 info 특성의 값(읽기, 암호화)

라우터: arduino-router(보드 이미지의 서비스)가 /var/run/arduino-router.sock에서 MessagePack-RPC를 받는다
       ([0, id, 이름, 인자] 요청 · [1, id, 오류, 값] 답 · [2, 이름, 인자] 알림, '$/register'로 이름을 맡는다).
BLE: BlueZ(bluetoothd)의 D-Bus GATT 서버 · 광고 API. 파이썬 모듈 dbus(python3-dbus)와 gi(python3-gi)가 필요하다 —
     보드 이미지에 없으면 `sudo apt install python3-dbus python3-gi` (board/README.md).
본딩(SPEC 6장, v1과 같게): 처음 본딩한 폰을 기억하고(--state 파일), 그 뒤로는 그 폰만 받는다. `--unbond`로 지운다.

    python3 bridge.py                 # 보통(서비스로 돌린다 — board/README.md)
    python3 bridge.py --unbond        # 기억한 폰과 본딩을 지운다
    python3 bridge.py --zero-tilt     # 개발 빌드: 기울기 영점 잡기를 건다(로봇을 평평한 곳에 서기 자세로 붙든 채)
    python3 bridge.py --no-ble        # BLE 없이 라우터만 — 받은 프레임을 화면에 찍는다(배선 확인용)

명령 콘솔(mobi_console.py — 폰 없이 보드의 셸에서 서기 · 걷기 · 끄기)과는 같이 돌지 않는다: 둘 다 '명령 줄 잠금'(link_lock — 추상 유닉스 소켓
'mobi-link')을 잡고, 잡혀 있으면 시작하지 않는다(폰과 콘솔이 모르는 사이에 같이 명령을 보내지 않게). --zero-tilt는 잠금 없이 RPC 하나만 부른다.
"""
from __future__ import annotations

import argparse
import json
import os
import select
import socket
import struct
import sys
import time

# ---------------------------------------------------------------- 규약 값(software/protocol/ble.yaml — tests/test_v2_fw_board.py가 대조)
SERVICE_UUID = "7d2a0001-5c1e-4b7a-9f3d-8a6e21c4b500"
CMD_UUID = "7d2a0002-5c1e-4b7a-9f3d-8a6e21c4b500"
STATE_UUID = "7d2a0003-5c1e-4b7a-9f3d-8a6e21c4b500"
EVENT_UUID = "7d2a0004-5c1e-4b7a-9f3d-8a6e21c4b500"
INFO_UUID = "7d2a0005-5c1e-4b7a-9f3d-8a6e21c4b500"
NAME_PREFIX = "Mobi"
PROTO_VERSION = 1
SYNC = b"\xAA\x55"
MAX_FRAME = 64
MSG_STATE, MSG_EVENT, MSG_INFO = 0x20, 0x21, 0x22

# 마이크로컨트롤러 스케치와 같은 RPC 이름(board/mcu/board_config.h — 테스트가 대조)
RPC_RX = "mobi_rx"
RPC_TX = "mobi_tx"
RPC_ZERO = "mobi_zero_tilt"
ROUTER_SOCK = os.environ.get("ARDUINO_ROUTER_SOCKET", "/var/run/arduino-router.sock")
STATE_FILE = os.path.expanduser("~/.local/state/mobi/bridge.json")
# 명령 줄 잠금(추상 유닉스 소켓 — 파일 권한이 없고, 프로세스가 죽으면 저절로 풀린다). 환경 변수는 시험이 이름을 따로 쓰려고
LOCK_NAME = b"\0" + os.environ.get("MOBI_LINK_LOCK", "mobi-link").encode()


def link_lock(name: bytes = LOCK_NAME):
    """코어에 명령을 보내는 프로그램은 한 번에 하나만(BLE 다리 · 명령 콘솔). 잡으면 소켓(쥐고 있어야 한다), 이미 잡혀 있으면 None."""
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        s.bind(name)
    except OSError:
        s.close()
        return None
    return s


# ---------------------------------------------------------------- CRC · 틀
def crc16(data: bytes, crc: int = 0) -> int:
    """CRC-16(다항식 0x8005, 처음 값 0, 반사 없음) — 코어 proto_crc16과 같은 식(ble.yaml uart.crc)."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def wrap(frame: bytes) -> bytes:
    """프레임 [ver][type][seq][payload] → 선 위의 모양 [AA 55][len][프레임][crc16 LE]."""
    return SYNC + bytes([len(frame)]) + frame + struct.pack("<H", crc16(frame))


class Unwrap:
    """바이트 흐름에서 온전한 프레임을 꺼낸다(깨진 틀은 동기 바이트 하나만 버리고 다시 찾는다 — 코어 Link::poll과 같은 규칙)."""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data: bytes) -> list:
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
            if fr[0] == PROTO_VERSION and crc16(fr) == self.buf[3 + n] | (self.buf[4 + n] << 8):
                out.append(fr)
                del self.buf[:5 + n]
            else:
                del self.buf[:1]
                self.bad += 1


# ---------------------------------------------------------------- MessagePack(필요한 만큼만 — 보드 이미지에 msgpack 모듈이 없어도 돈다)
def mp_pack(v) -> bytes:
    if v is None:
        return b"\xc0"
    if v is True:
        return b"\xc3"
    if v is False:
        return b"\xc2"
    if isinstance(v, int):
        if 0 <= v < 0x80:
            return bytes([v])
        if -32 <= v < 0:
            return struct.pack("b", v)
        if 0 <= v <= 0xFFFFFFFF:
            return b"\xce" + struct.pack(">I", v)
        return b"\xd3" + struct.pack(">q", v)
    if isinstance(v, float):
        return b"\xcb" + struct.pack(">d", v)
    if isinstance(v, str):
        s = v.encode()
        if len(s) < 32:
            return bytes([0xA0 | len(s)]) + s
        if len(s) < 0x100:
            return b"\xd9" + bytes([len(s)]) + s
        return b"\xda" + struct.pack(">H", len(s)) + s
    if isinstance(v, (bytes, bytearray)):
        if len(v) < 0x100:
            return b"\xc4" + bytes([len(v)]) + bytes(v)
        return b"\xc5" + struct.pack(">H", len(v)) + bytes(v)
    if isinstance(v, (list, tuple)):
        head = bytes([0x90 | len(v)]) if len(v) < 16 else b"\xdc" + struct.pack(">H", len(v))
        return head + b"".join(mp_pack(x) for x in v)
    if isinstance(v, dict):
        head = bytes([0x80 | len(v)]) if len(v) < 16 else b"\xde" + struct.pack(">H", len(v))
        return head + b"".join(mp_pack(k) + mp_pack(x) for k, x in v.items())
    raise TypeError(type(v))


class NeedMore(Exception):
    pass


def mp_unpack(b: bytes, i: int = 0):
    """b[i:]에서 값 하나 → (값, 다음 자리). 모자라면 NeedMore."""
    def take(n):
        nonlocal i
        if i + n > len(b):
            raise NeedMore
        s = b[i:i + n]
        i += n
        return s

    t = take(1)[0]
    if t < 0x80:
        return t, i
    if t >= 0xE0:
        return t - 0x100, i
    if 0x80 <= t <= 0x8F or t in (0xDE, 0xDF):
        n = t & 0x0F if t <= 0x8F else struct.unpack(">H" if t == 0xDE else ">I", take(2 if t == 0xDE else 4))[0]
        d = {}
        for _ in range(n):
            k, i = mp_unpack(b, i)
            d[k], i = mp_unpack(b, i)
        return d, i
    if 0x90 <= t <= 0x9F or t in (0xDC, 0xDD):
        n = t & 0x0F if t <= 0x9F else struct.unpack(">H" if t == 0xDC else ">I", take(2 if t == 0xDC else 4))[0]
        a = []
        for _ in range(n):
            x, i = mp_unpack(b, i)
            a.append(x)
        return a, i
    if 0xA0 <= t <= 0xBF:
        return take(t & 0x1F).decode(errors="replace"), i
    fixed = {0xC0: None, 0xC2: False, 0xC3: True}
    if t in fixed:
        return fixed[t], i
    if t in (0xC4, 0xC5, 0xC6):
        n = struct.unpack({0xC4: ">B", 0xC5: ">H", 0xC6: ">I"}[t], take({0xC4: 1, 0xC5: 2, 0xC6: 4}[t]))[0]
        return bytes(take(n)), i
    if t in (0xD9, 0xDA, 0xDB):
        n = struct.unpack({0xD9: ">B", 0xDA: ">H", 0xDB: ">I"}[t], take({0xD9: 1, 0xDA: 2, 0xDB: 4}[t]))[0]
        return take(n).decode(errors="replace"), i
    ints = {0xCC: ">B", 0xCD: ">H", 0xCE: ">I", 0xCF: ">Q", 0xD0: ">b", 0xD1: ">h", 0xD2: ">i", 0xD3: ">q",
            0xCA: ">f", 0xCB: ">d"}
    if t in ints:
        f = ints[t]
        return struct.unpack(f, take(struct.calcsize(f)))[0], i
    if t in (0xD4, 0xD5, 0xD6, 0xD7, 0xD8):                 # fixext — 쓰지 않는다, 건너뛴다
        take(1 + {0xD4: 1, 0xD5: 2, 0xD6: 4, 0xD7: 8, 0xD8: 16}[t])
        return None, i
    raise ValueError(f"msgpack 형 0x{t:02x}")


# ---------------------------------------------------------------- 라우터
class Router:
    """arduino-router 유닉스 소켓의 MessagePack-RPC 손님. 'mobi_tx'를 맡아 마이크로컨트롤러가 보낸 바이트를 on_bytes로 넘긴다."""

    def __init__(self, on_bytes, path: str = ROUTER_SOCK, log=print):
        self.path, self.on_bytes, self.log = path, on_bytes, log
        self.sock = None
        self.rx = b""
        self.msgid = 0
        self.n_in = self.n_out = 0
        self.errors = []                                     # 라우터가 돌려준 오류(예: 'mobi_tx'를 다른 손님이 이미 맡았다)

    def connect(self, register: bool = True) -> bool:
        """소켓에 붙고 'mobi_tx'를 맡는다(register=False면 맡지 않는다 — RPC 하나만 부를 때)."""
        try:
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            s.connect(self.path)
        except OSError as e:
            self.log(f"라우터에 못 붙었다({self.path}): {e}")
            return False
        self.sock, self.rx = s, b""
        if register:
            self.call("$/register", [RPC_TX])                # 답은 handle_input에서 받는다(오류면 찍는다)
        self.log(f"라우터에 붙었다: {self.path}")
        return True

    def close(self):
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None

    def _send(self, msg) -> bool:
        if not self.sock:
            return False
        try:
            self.sock.sendall(mp_pack(msg))
            return True
        except OSError as e:
            self.log(f"라우터에 쓰기 실패: {e}")
            self.close()
            return False

    def call(self, method: str, params: list) -> bool:
        self.msgid = (self.msgid + 1) & 0x7FFFFFFF
        return self._send([0, self.msgid, method, params])

    def notify(self, method: str, params: list) -> bool:
        return self._send([2, method, params])

    def send_bytes(self, data: bytes) -> bool:
        """마이크로컨트롤러에 바이트(틀을 씌운 프레임)를 보낸다."""
        self.n_out += 1
        return self.notify(RPC_RX, [bytes(data)])

    def handle_input(self) -> bool:
        """소켓에 온 것을 읽어 처리한다. 끊겼으면 False."""
        try:
            chunk = self.sock.recv(4096)
        except OSError:
            chunk = b""
        if not chunk:
            self.log("라우터 연결이 끊겼다")
            self.close()
            return False
        self.rx += chunk
        i = 0
        while i < len(self.rx):
            try:
                msg, j = mp_unpack(self.rx, i)
            except NeedMore:
                break
            except ValueError as e:                          # 틀이 어긋났다 — 버리고 다시 붙는다
                self.log(f"라우터 자료를 못 읽었다: {e}")
                self.close()
                return False
            i = j
            self._dispatch(msg)
        self.rx = self.rx[i:]
        return True

    def _dispatch(self, msg):
        if not isinstance(msg, list) or not msg:
            return
        if msg[0] == 2 and len(msg) == 3 and msg[1] == RPC_TX:            # 알림
            self._take(msg[2])
        elif msg[0] == 0 and len(msg) == 4:                                 # 요청(마이크로컨트롤러가 call로 보낸 경우)
            if msg[2] == RPC_TX:
                self._take(msg[3])
                self._send([1, msg[1], None, True])
            else:
                self._send([1, msg[1], [1, f"method {msg[2]} not provided"], None])
        elif msg[0] == 1 and len(msg) == 4 and msg[2] is not None:          # 우리 요청의 오류 답
            self.errors.append(msg[2])
            self.log(f"라우터 오류: {msg[2]}")

    def _take(self, params):
        for p in params if isinstance(params, list) else [params]:
            if isinstance(p, (bytes, bytearray)):
                self.n_in += 1
                self.on_bytes(bytes(p))


# ---------------------------------------------------------------- 본딩 기억
def load_state(path: str = STATE_FILE) -> dict:
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return {"bonded": []}


def save_state(st: dict, path: str = STATE_FILE):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(st, f)
    os.replace(tmp, path)


def ble_name(address: str) -> str:
    """광고 이름 = <접두>-<MAC 끝 4자리>(예: 'AA:BB:CC:DD:EE:FF' → 'Mobi-EEFF')."""
    return f"{NAME_PREFIX}-{address.replace(':', '')[-4:].upper()}"


# ---------------------------------------------------------------- BLE(BlueZ D-Bus)
def run_ble(args):
    lock = None if args.unbond else link_lock()
    if not args.unbond and lock is None:
        print("명령 콘솔(mobi_console.py)이 돌고 있다 — 그것을 끝낸 뒤에 다리를 켠다", flush=True)
        return 2
    import dbus
    import dbus.mainloop.glib
    import dbus.service
    from gi.repository import GLib

    BLUEZ = "org.bluez"
    OM = "org.freedesktop.DBus.ObjectManager"
    PROPS = "org.freedesktop.DBus.Properties"
    GATT_SVC, GATT_CHR = "org.bluez.GattService1", "org.bluez.GattCharacteristic1"
    ADV = "org.bluez.LEAdvertisement1"
    BASE = "/org/mobi/bridge"

    def log(*a):
        print(time.strftime("%H:%M:%S"), *a, flush=True)

    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()
    om = dbus.Interface(bus.get_object(BLUEZ, "/"), OM)
    adapter_path = next((p for p, ifs in om.GetManagedObjects().items() if "org.bluez.Adapter1" in ifs), None)
    if not adapter_path:
        log("블루투스 어댑터가 없다(bluetoothd가 도는가?)")
        return 1
    adapter = bus.get_object(BLUEZ, adapter_path)
    aprops = dbus.Interface(adapter, PROPS)
    address = str(aprops.Get("org.bluez.Adapter1", "Address"))
    name = ble_name(address)
    st = load_state(args.state)

    if args.unbond:
        amgr = dbus.Interface(adapter, "org.bluez.Adapter1")
        for p, ifs in om.GetManagedObjects().items():
            d = ifs.get("org.bluez.Device1")
            if d and str(d.get("Address")) in st.get("bonded", []):
                amgr.RemoveDevice(p)
                log("본딩을 지웠다:", d.get("Address"))
        save_state({"bonded": []}, args.state)
        return 0

    aprops.Set("org.bluez.Adapter1", "Powered", dbus.Boolean(True))
    aprops.Set("org.bluez.Adapter1", "Alias", dbus.String(name))
    aprops.Set("org.bluez.Adapter1", "Pairable", dbus.Boolean(True))

    def trusted(dev_path: str) -> bool:
        """본딩한 그 폰인가(처음이면 본딩이 끝난 폰을 기억한다)."""
        try:
            dp = dbus.Interface(bus.get_object(BLUEZ, dev_path), PROPS)
            addr = str(dp.Get("org.bluez.Device1", "Address"))
            paired = bool(dp.Get("org.bluez.Device1", "Paired"))
        except dbus.DBusException:
            return False
        if not paired:
            return False
        if not st["bonded"]:
            st["bonded"] = [addr]
            save_state(st, args.state)
            log("처음 본딩한 폰을 기억했다:", addr)
        return addr in st["bonded"]

    class Characteristic(dbus.service.Object):
        def __init__(self, idx, uuid, flags, service_path):
            self.path = f"{BASE}/service0/char{idx}"
            self.uuid, self.flags, self.service_path = uuid, flags, service_path
            self.value = b""
            self.notifying = False
            super().__init__(bus, self.path)

        def props(self):
            return {GATT_CHR: {"UUID": self.uuid, "Service": dbus.ObjectPath(self.service_path),
                               "Flags": dbus.Array(self.flags, signature="s"),
                               "Value": dbus.Array(self.value, signature="y")}}

        @dbus.service.method(GATT_CHR, in_signature="a{sv}", out_signature="ay")
        def ReadValue(self, options):
            if "device" in options and not trusted(options["device"]):
                raise dbus.exceptions.DBusException("org.bluez.Error.NotAuthorized")
            return dbus.Array(self.value, signature="y")

        @dbus.service.method(GATT_CHR, in_signature="aya{sv}")
        def WriteValue(self, value, options):
            if self.uuid != CMD_UUID:
                raise dbus.exceptions.DBusException("org.bluez.Error.NotSupported")
            if "device" in options and not trusted(options["device"]):
                return
            fr = bytes(value)
            if 4 <= len(fr) <= MAX_FRAME and fr[0] == PROTO_VERSION:
                router.send_bytes(wrap(fr))

        @dbus.service.method(GATT_CHR)
        def StartNotify(self):
            self.notifying = True

        @dbus.service.method(GATT_CHR)
        def StopNotify(self):
            self.notifying = False

        @dbus.service.method(GATT_CHR)
        def Confirm(self):                                  # 폰이 Indicate를 받았다
            pass

        @dbus.service.signal(PROPS, signature="sa{sv}as")
        def PropertiesChanged(self, interface, changed, invalidated):
            pass

        def send(self, data: bytes):
            self.value = bytes(data)
            if self.notifying:
                self.PropertiesChanged(GATT_CHR, {"Value": dbus.Array(self.value, signature="y")}, [])

    class Service(dbus.service.Object):
        def __init__(self):
            self.path = f"{BASE}/service0"
            super().__init__(bus, self.path)
            self.chars = [Characteristic(0, CMD_UUID, ["write-without-response", "encrypt-write"], self.path),
                          Characteristic(1, STATE_UUID, ["notify"], self.path),
                          Characteristic(2, EVENT_UUID, ["indicate"], self.path),
                          Characteristic(3, INFO_UUID, ["encrypt-read"], self.path)]

        def props(self):
            return {GATT_SVC: {"UUID": SERVICE_UUID, "Primary": True,
                               "Characteristics": dbus.Array([dbus.ObjectPath(c.path) for c in self.chars], signature="o")}}

    class App(dbus.service.Object):
        def __init__(self):
            super().__init__(bus, BASE)
            self.service = Service()

        @dbus.service.method(OM, out_signature="a{oa{sa{sv}}}")
        def GetManagedObjects(self):
            out = {dbus.ObjectPath(self.service.path): self.service.props()}
            for c in self.service.chars:
                out[dbus.ObjectPath(c.path)] = c.props()
            return out

    class Advert(dbus.service.Object):
        def __init__(self):
            self.path = f"{BASE}/adv0"
            super().__init__(bus, self.path)

        @dbus.service.method(PROPS, in_signature="ss", out_signature="v")
        def Get(self, interface, prop):
            return self.GetAll(interface)[prop]

        @dbus.service.method(PROPS, in_signature="s", out_signature="a{sv}")
        def GetAll(self, interface):
            if interface != ADV:
                raise dbus.exceptions.DBusException("org.freedesktop.DBus.Error.InvalidArgs")
            return {"Type": "peripheral", "ServiceUUIDs": dbus.Array([SERVICE_UUID], signature="s"),
                    "LocalName": dbus.String(name), "Discoverable": dbus.Boolean(True)}

        @dbus.service.method(ADV)
        def Release(self):
            log("광고가 풀렸다")

    class Agent(dbus.service.Object):
        """짝짓기: 입력 장치가 없다(Just Works). 이미 다른 폰을 기억하고 있으면 거절한다."""

        def __init__(self):
            self.path = f"{BASE}/agent"
            super().__init__(bus, self.path)

        def _check(self, device):
            if st["bonded"]:
                addr = str(dbus.Interface(bus.get_object(BLUEZ, device), PROPS).Get("org.bluez.Device1", "Address"))
                if addr not in st["bonded"]:
                    raise dbus.exceptions.DBusException("org.bluez.Error.Rejected")

        @dbus.service.method("org.bluez.Agent1")
        def Release(self):
            pass

        @dbus.service.method("org.bluez.Agent1", in_signature="o")
        def RequestAuthorization(self, device):
            self._check(device)

        @dbus.service.method("org.bluez.Agent1", in_signature="ou")
        def RequestConfirmation(self, device, passkey):
            self._check(device)

        @dbus.service.method("org.bluez.Agent1", in_signature="os")
        def AuthorizeService(self, device, uuid):
            self._check(device)

        @dbus.service.method("org.bluez.Agent1")
        def Cancel(self):
            pass

    chars = {}

    def on_frame(fr: bytes):
        t = fr[1]
        if t == MSG_INFO:
            chars["info"].value = fr
        elif t == MSG_STATE:
            chars["state"].send(fr)
        elif t == MSG_EVENT:
            chars["event"].send(fr)

    unwrap = Unwrap()
    router = Router(lambda b: [on_frame(f) for f in unwrap.feed(b)], args.sock, log)
    app = App()
    c = app.service.chars
    chars.update(cmd=c[0], state=c[1], event=c[2], info=c[3])
    agent = Agent()

    amgr = dbus.Interface(bus.get_object(BLUEZ, "/org/bluez"), "org.bluez.AgentManager1")
    amgr.RegisterAgent(agent.path, "NoInputNoOutput")
    amgr.RequestDefaultAgent(agent.path)
    gm = dbus.Interface(adapter, "org.bluez.GattManager1")
    gm.RegisterApplication(BASE, {}, reply_handler=lambda: log("GATT 서비스를 올렸다"),
                           error_handler=lambda e: (log("GATT 등록 실패:", e), loop.quit()))
    adv = Advert()
    lam = dbus.Interface(adapter, "org.bluez.LEAdvertisingManager1")
    lam.RegisterAdvertisement(adv.path, {}, reply_handler=lambda: log("광고 시작:", name),
                              error_handler=lambda e: (log("광고 등록 실패:", e), loop.quit()))

    # 붙은 기기 감시: 기억한 폰이 아니면 끊는다(본딩한 폰이 이미 있을 때). 암호화를 10초 안에 안 하는 연결도 끊는다
    seen = {}

    def on_props(interface, changed, invalidated, path=None):
        if interface != "org.bluez.Device1" or "Connected" not in changed:
            return
        if bool(changed["Connected"]):
            seen[path] = time.monotonic()
        else:
            seen.pop(path, None)

    bus.add_signal_receiver(on_props, dbus_interface=PROPS, signal_name="PropertiesChanged", path_keyword="path")

    def watchdog():
        now = time.monotonic()
        for p, t0 in list(seen.items()):
            if trusted(p):
                seen.pop(p)
            elif now - t0 > 10.0:
                log("본딩하지 않은 연결을 끊는다:", p)
                try:
                    dbus.Interface(bus.get_object(BLUEZ, p), "org.bluez.Device1").Disconnect()
                except dbus.DBusException:
                    pass
                seen.pop(p, None)
        return True

    GLib.timeout_add(1000, watchdog)

    # 라우터: 소켓을 GLib 고리에 묶고, 끊기면 2초마다 다시 붙는다
    def attach():
        if router.connect():
            GLib.io_add_watch(router.sock.fileno(), GLib.IO_IN | GLib.IO_HUP | GLib.IO_ERR, on_sock)
            return False
        return True

    def on_sock(fd, cond):
        if cond & (GLib.IO_HUP | GLib.IO_ERR) or not router.handle_input():
            router.close()
            GLib.timeout_add_seconds(2, attach)
            return False
        return True

    if attach():
        GLib.timeout_add_seconds(2, attach)
    loop = GLib.MainLoop()
    log("다리 시작:", name, "어댑터", address)
    try:
        loop.run()
    except KeyboardInterrupt:
        pass
    return 0


def run_plain(args):
    """BLE 없이: 라우터에만 붙어 받은 프레임을 찍는다. --zero-tilt면 그 RPC만 부르고 끝낸다."""
    unwrap = Unwrap()
    names = {MSG_STATE: "STATE", MSG_EVENT: "EVENT", MSG_INFO: "INFO"}

    def show(b):
        for fr in unwrap.feed(b):
            print(names.get(fr[1], hex(fr[1])), fr.hex(), flush=True)

    lock = None
    if not args.zero_tilt:
        lock = link_lock()
        if lock is None:
            print("BLE 다리나 명령 콘솔이 이미 돌고 있다 — 하나만 돌린다", flush=True)
            return 2
    r = Router(show, args.sock)
    if not r.connect(register=not args.zero_tilt):
        return 1
    if args.zero_tilt:
        r.call(RPC_ZERO, [])
        time.sleep(0.5)
        return 0
    last = 0.0
    hb = 0
    while True:
        if args.heartbeat and time.monotonic() - last > 0.2:   # 폰 대신 살아 있음 신호(HEARTBEAT 0x01)
            last = time.monotonic()
            hb = (hb + 1) & 0xFFFF
            r.send_bytes(wrap(bytes([PROTO_VERSION, 0x01]) + struct.pack("<H", hb)))
        ready, _, _ = select.select([r.sock], [], [], 0.1)
        if ready and not r.handle_input():
            return 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--sock", default=ROUTER_SOCK, help="arduino-router 유닉스 소켓")
    ap.add_argument("--state", default=STATE_FILE, help="본딩한 폰을 기억하는 파일")
    ap.add_argument("--unbond", action="store_true", help="기억한 폰과 그 본딩을 지운다")
    ap.add_argument("--no-ble", action="store_true", help="BLE 없이 라우터만(받은 프레임을 찍는다)")
    ap.add_argument("--heartbeat", action="store_true", help="--no-ble과 같이: 5 Hz 살아 있음 신호를 보낸다")
    ap.add_argument("--zero-tilt", action="store_true", help="개발 빌드: 기울기 영점 잡기를 건다")
    args = ap.parse_args(argv)
    if args.no_ble or args.zero_tilt:
        return run_plain(args)
    return run_ble(args)


if __name__ == "__main__":
    sys.exit(main())
