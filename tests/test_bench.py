"""벤치 대본: 프로토콜 패킷(공식 예와 같은지), 부호·단위 변환, 가짜 서보로 대본 흐름."""
import math
import subprocess
import sys

import pytest

from bench import servo_bus as sb


def test_feetech_packets():
    assert sb.fee_packet(1, 0x01) == bytes([0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB])            # PING ID 1
    assert sb.fee_packet(1, 0x02, (0x38, 0x02)) == bytes([0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, 0xBE])   # 위치 읽기
    sid, err, p = sb.fee_parse(bytes([0xFF, 0xFF, 0x01, 0x04, 0x00, 0x00, 0x08, 0xF2]))
    assert (sid, err, sb.le_int(p)) == (1, 0, 0x0800)


def test_dynamixel_packets():
    # ROBOTIS e-manual Protocol 2.0 예: ID 1 PING, ID 1 현재 위치(132, 4바이트) 읽기
    assert sb.dxl_packet(1, 0x01) == bytes([0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x03, 0x00, 0x01, 0x19, 0x4E])
    assert sb.dxl_packet(1, 0x02, (0x84, 0x00, 0x04, 0x00)) == bytes(
        [0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x07, 0x00, 0x02, 0x84, 0x00, 0x04, 0x00, 0x1D, 0x15])
    pkt = sb.dxl_packet(1, 0x03, (0xFF, 0xFF, 0xFD, 0x01))                                  # 바이트 채우기
    assert b"\xff\xff\xfd\xfd" in pkt
    # 상태 패킷(INST 0x55, 오류 0)에 채운 매개변수 → 풀어서 원래 값
    params = [0xFF, 0xFF, 0xFD, 0x07]
    stuffed = sb._stuff(params)
    ln = len(stuffed) + 4
    body = [0xFF, 0xFF, 0xFD, 0x00, 0x01, ln & 0xFF, ln >> 8, 0x55, 0x00, *stuffed]
    c = sb.crc16(body)
    sid, err, p = sb.dxl_parse(bytes(body + [c & 0xFF, c >> 8]))
    assert (sid, err, list(p)) == (1, 0, params)


def test_sign_conversions():
    assert sb.from_raw(sb.to_raw(-100, 2, ("bit", 15)), 2, ("bit", 15)) == -100
    assert sb.to_raw(-1, 2, ("bit", 15)) == 0x8001
    assert sb.from_raw(sb.to_raw(-300, 2, ("bit", 10)), 2, ("bit", 10)) == -300
    assert sb.from_raw(sb.to_raw(-5, 4, "twos"), 4, "twos") == -5


def test_model_ref_and_gravity():
    stall, rpm = sb.model_ref("xl430", 10.2)
    assert stall == pytest.approx(1.4 * 10.2 / 11.1)            # 1.29 N·m(사용자 답 1)
    assert rpm == pytest.approx(57 * 10.2 / 11.1)
    t = sb.gravity_torque(600, 100, 25, 50, 0.0)
    assert t == pytest.approx((0.6 * 0.1 + 0.025 * 0.05) * 9.81)
    ang = sb.angle_for_torque(t / 2, 600, 100, 25, 50)
    assert ang == pytest.approx(60.0)
    with pytest.raises(ValueError):
        sb.angle_for_torque(t * 1.1, 600, 100, 25, 50)


def test_fake_bus_roundtrip():
    bus = sb.Bus("sts3215", "fake", fake=True)
    assert bus.ping(1)
    bus.torque(1, True)
    bus.goto_deg(1, 90.0)
    import time
    time.sleep(0.3)
    assert abs(bus.pos_deg(1) - 90.0) < 20
    st = bus.read_state(1)
    assert st["temp_c"] >= 25 and "current_a" in st


@pytest.mark.parametrize("args", [
    ["bench.heat", "--model", "sts3215", "--dry-run", "--arm-mm", "100", "--mass-g", "600", "--torque", "0.5", "--max-temp", "26",
     "--ambient-c", "24"],
    ["bench.backlash", "--model", "sts3215hs", "--dry-run", "--what", "accuracy"],
])
def test_scripts_dry_run(args, tmp_path):
    import os
    env = dict(os.environ, BENCH_RESULTS=str(tmp_path))
    r = subprocess.run([sys.executable, "-m", *args], capture_output=True, text=True, timeout=120, env=env)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "결과:" in r.stdout and list(tmp_path.glob("*.json"))
