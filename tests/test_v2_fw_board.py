"""v2 보드 프로그램(software/firmware/v2/board — 단계 F 일감 9): 실물 없이 볼 수 있는 것.

- 리눅스 쪽 다리(board/linux/bridge.py)의 UUID · 이름 접두 · 규약 값이 software/protocol/ble.yaml과 같다. RPC 이름이 스케치와 같다.
- 다리의 틀 씌우기 · 벗기기가 가짜 폰(sim.v2.fw.phone — C++ 코어와 대조된 것)과 같고, MessagePack · 라우터 손님이 맞게 주고받는다(가짜 라우터).
- 스케치의 코어(board/mcu/src/core · gen)는 복사본이 아니라 software/firmware/v2/core · gen으로 가는 링크다(늘 같다).
- 코어가 보드 표준(gnu++17, -DARDUINO)으로 문법 검사를 넘는다(PC의 g++).
- 느린 것: arduino-cli + 보드 패키지 arduino:zephyr가 있으면 실제로 컴파일한다(없으면 건너뛴다).
"""
from __future__ import annotations

import importlib.util
import os
import re
import shutil
import socket
import struct
import subprocess
import threading
from pathlib import Path

import pytest
import yaml

from sim.v2.fw import phone as P

ROOT = Path(__file__).resolve().parents[1]
BOARD = ROOT / "software/firmware/v2/board"
CLI = ROOT / "vendor/tools/arduino/cli/arduino-cli"
ZEPHYR = ROOT / "vendor/tools/arduino/data/packages/arduino/hardware/zephyr"


def _bridge():
    spec = importlib.util.spec_from_file_location("mobi_bridge", BOARD / "linux/bridge.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


B = _bridge()
BLE = yaml.safe_load((ROOT / "software/protocol/ble.yaml").read_text(encoding="utf-8"))


def test_bridge_matches_ble_yaml():
    g = BLE["gatt"]
    assert B.SERVICE_UUID == g["service"] and B.CMD_UUID == g["cmd"] and B.STATE_UUID == g["state"]
    assert B.EVENT_UUID == g["event"] and B.INFO_UUID == g["info"]
    assert B.NAME_PREFIX == g["name_prefix"]
    assert B.PROTO_VERSION == BLE["version"] and list(B.SYNC) == BLE["uart"]["sync"] and B.MAX_FRAME == BLE["uart"]["max_frame"]
    m = BLE["messages"]
    assert (B.MSG_STATE, B.MSG_EVENT, B.MSG_INFO) == (m["STATE"][0], m["EVENT"][0], m["INFO"][0])
    assert B.ble_name("AA:BB:CC:DD:ee:0f") == "Mobi-EE0F"


def test_rpc_names_match_sketch():
    h = (BOARD / "mcu/board_config.h").read_text(encoding="utf-8")
    names = dict(re.findall(r'#define (MOBI_RPC_\w+) "([^"]+)"', h))
    assert names == {"MOBI_RPC_RX": B.RPC_RX, "MOBI_RPC_TX": B.RPC_TX, "MOBI_RPC_ZERO": B.RPC_ZERO}


def test_wrap_and_unwrap_match_phone():
    ph = P.Phone()
    frames = [ph.heartbeat(), ph.walk(0.2, 0.0, 0.3), ph.gaze(10.0, -5.0), ph.set_mode("STAND")]
    for w in frames:                                       # 가짜 폰의 선 위 모양 = 다리가 씌운 모양
        fr = w[3:-2]
        assert B.wrap(fr) == w and B.crc16(fr) == P.crc16(fr)
    u = B.Unwrap()
    noise = b"\x00\xAA\x13\xAA\x55\xFF"                     # 깨진 머리 · 말이 안 되는 길이
    stream = noise + b"".join(frames) + b"\xAA\x55\x05" + frames[0][3:] + frames[1]   # 덜 온 틀 뒤에 온전한 틀
    got = []
    for k in range(0, len(stream), 7):                     # 7바이트씩 나눠 넣어도
        got += u.feed(stream[k:k + 7])
    assert [B.wrap(f) for f in got[:4]] == frames and B.wrap(got[-1]) == frames[1]


def test_msgpack_codec():
    msg = [2, "mobi_rx", [b"\x01\x02"]]
    raw = bytes([0x93, 0x02, 0xA7]) + b"mobi_rx" + bytes([0x91, 0xC4, 0x02, 0x01, 0x02])   # 명세대로 손으로 쓴 것
    assert B.mp_pack(msg) == raw
    assert B.mp_unpack(raw) == (msg, len(raw))
    vals = [None, True, False, 0, 127, 128, 65535, 2**31, -1, -32, -33, -40000, 1.5, "", "x" * 40, b"\x00" * 300,
            [1, [2, "a"], {"k": b"v"}], list(range(20)), {"a": 1, "b": [None]}]
    for v in vals:
        b = B.mp_pack(v)
        assert B.mp_unpack(b) == (v, len(b)), v
        with pytest.raises(B.NeedMore):
            B.mp_unpack(b[:-1]) if len(b) > 1 else B.mp_unpack(b"")
    # 다른 구현이 쓰는 모양도 읽는다(uint8 · int16 · str8 · float32)
    assert B.mp_unpack(b"\xcc\xff")[0] == 255 and B.mp_unpack(b"\xd1\xff\x00")[0] == -256
    assert B.mp_unpack(b"\xd9\x01z")[0] == "z" and B.mp_unpack(b"\xca" + struct.pack(">f", 0.5))[0] == 0.5


def test_router_client_with_fake_router(tmp_path):
    """가짜 라우터(유닉스 소켓): 다리가 'mobi_tx'를 맡고, 조각나 온 알림에서 프레임을 꺼내고, 폰 바이트를 'mobi_rx' 알림으로 보낸다."""
    path = str(tmp_path / "router.sock")
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(path)
    srv.listen(1)
    ph = P.Phone()
    tx = ph.heartbeat() + ph.walk(0.1)
    seen = {}

    def router():
        c, _ = srv.accept()
        buf = b""
        while True:
            try:
                msg, n = B.mp_unpack(buf)
                break
            except B.NeedMore:
                buf += c.recv(4096)
        seen["register"] = msg
        c.sendall(B.mp_pack([1, msg[1], None, True]))
        wire = B.mp_pack([2, "mobi_tx", [tx[:5]]]) + B.mp_pack([2, "mobi_tx", [tx[5:]]])
        c.sendall(wire[:9])                                 # 메시지도 조각나 온다
        c.sendall(wire[9:])
        buf = buf[n:]
        while True:
            try:
                seen["rx"], n = B.mp_unpack(buf)
                break
            except B.NeedMore:
                buf += c.recv(4096)
        c.close()

    t = threading.Thread(target=router, daemon=True)
    t.start()
    u = B.Unwrap()
    got = []
    r = B.Router(lambda b: got.extend(u.feed(b)), path, log=lambda *a: None)
    assert r.connect()
    r.sock.settimeout(2.0)
    while len(got) < 2:
        assert r.handle_input()
    fr = ph.gaze(3.0, 4.0)[3:-2]
    assert r.send_bytes(B.wrap(fr))
    t.join(2.0)
    srv.close()
    assert seen["register"][0] == 0 and seen["register"][2:] == ["$/register", ["mobi_tx"]]
    assert b"".join(B.wrap(f) for f in got) == tx
    assert seen["rx"] == [2, "mobi_rx", [B.wrap(fr)]]


def test_sketch_core_is_linked_not_copied():
    for d in ("core", "gen"):
        p = BOARD / "mcu/src" / d
        assert p.is_symlink() and os.readlink(p) == f"../../../{d}", p
        assert p.resolve() == (ROOT / "software/firmware/v2" / d).resolve()
    ino = (BOARD / "mcu/mcu.ino").read_text(encoding="utf-8")
    assert '#include "src/core/robot.h"' in ino


def test_core_is_valid_for_board_flags():
    """보드 패키지의 표준(gnu++17)과 -DARDUINO(PC 시험용 capi*.cpp가 빠진다), 개발 빌드(-DFW_DEV)로 코어 전체가 문법 검사를 넘는다."""
    gxx = shutil.which("g++")
    if not gxx:
        pytest.skip("g++ 없음")
    src = sorted(str(p) for p in (ROOT / "software/firmware/v2/core").glob("*.cpp"))
    for extra in ([], ["-DFW_DEV"]):
        r = subprocess.run([gxx, "-std=gnu++17", "-fsyntax-only", "-Wall", "-Wextra", "-Werror", "-Wdouble-promotion", "-fno-exceptions",
                            "-fno-rtti", "-DARDUINO=10800", *extra, *src], capture_output=True, text=True)
        assert r.returncode == 0, r.stderr[-3000:]


def test_f16_probe_patch(tmp_path):
    """시험 사본(f16_probe.py): 가중치 넷만 __fp16으로, dense()만 형 인자로 — 코어가 바뀌어 바꿀 자리가 없어지면 여기서 걸린다."""
    spec = importlib.util.spec_from_file_location("f16_probe", BOARD / "f16_probe.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    out = m.make(tmp_path / "mcu")
    pd = (out / "src/gen/policy_data.h").read_text(encoding="utf-8")
    assert pd.count("static const __fp16 POL_W") == 4 and "static const float POL_B0" in pd
    pc = (out / "src/core/policy.cpp").read_text(encoding="utf-8")
    assert "template <typename T>" in pc and "const T* w" in pc
    assert (out / "mcu.ino").exists() and not (out / "src/core").is_symlink()


def _zephyr_ready() -> bool:
    return CLI.exists() and ZEPHYR.exists() and any(ZEPHYR.iterdir())


@pytest.mark.slow
def test_sketch_compiles_with_arduino_cli():
    """arduino:zephyr(UNO Q)로 컴파일한다. 지금 코어는 단정밀도 가중치(791 KB)가 스케치 칸(768 KB)을 넘어 크기에서만 멈춘다 —
    컴파일 · 기호 검사까지는 넘어야 한다. 반정밀도 시험 사본은 칸의 80% 안에 들어가야 한다."""
    if not _zephyr_ready():
        pytest.skip("arduino-cli 또는 보드 패키지 arduino:zephyr 없음(board/README.md '컴파일 도구 받기')")
    r = subprocess.run(["bash", str(BOARD / "build.sh")], capture_output=True, text=True, timeout=3000)
    log = (ROOT / "out/arduino/v2_mcu.log").read_text(encoding="utf-8", errors="replace")
    errs = [l for l in log.splitlines() if " error: " in l or l.startswith("collect2")]
    assert not errs, "\n".join(errs[:20])
    use = re.search(r"Sketch uses (\d+) bytes .*Maximum is (\d+) bytes", log)
    assert use, log[-2000:]
    if r.returncode != 0:
        assert "text section exceeds available space" in log and int(use.group(1)) > int(use.group(2)), r.stdout
    r = subprocess.run(["bash", str(BOARD / "build.sh"), "--f16-probe"], capture_output=True, text=True, timeout=3000)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-2000:]
    use = re.search(r"Sketch uses (\d+) bytes .*Maximum is (\d+) bytes", r.stdout)
    assert use and int(use.group(1)) < 0.8 * int(use.group(2)), r.stdout


@pytest.mark.slow
def test_probe_has_no_short_branch_to_firmware():
    """적재기(llext)는 스케치에서 펌웨어 기호로 가는 짧은 분기(THM_JUMP24)를 풀지 못한다(XGO-Duck 문서의 함정) — 그런 재배치가 없어야 한다."""
    elf = ROOT / "out/arduino/v2_probe_f16/mcu.ino.elf"
    tools = sorted((ROOT / "vendor/tools/arduino/data/packages/zephyr/tools/arm-zephyr-eabi").glob("*/bin/arm-zephyr-eabi-readelf"))
    if not elf.exists() or not tools:
        pytest.skip("시험 사본을 컴파일한 적 없음(build.sh --f16-probe)")
    rel = subprocess.run([str(tools[-1]), "-rW", str(elf)], capture_output=True, text=True).stdout
    syms = subprocess.run([str(tools[-1]), "-sW", str(elf)], capture_output=True, text=True).stdout
    undef = {l.split()[-1] for l in syms.splitlines() if " UND " in l and len(l.split()) >= 8}
    bad = [l for l in rel.splitlines() if "JUMP24" in l and l.split()[-1] in undef]
    assert not bad, "\n".join(bad)
