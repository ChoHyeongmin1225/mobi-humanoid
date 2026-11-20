"""단계 4-1 펌웨어 SIL: PC용으로 빌드한 펌웨어 한 벌(firmware/core)을 MuJoCo 보행 시뮬에 붙여 돌린다(sim/sil/harness.py).
서보와는 Protocol 2.0 패킷으로, 폰과는 UART 프레임으로만 주고받는다."""
import math

import numpy as np
import pytest

from sim.sil.harness import Sil


def _flag(name):
    from sim.sil.harness import PROTO
    return 1 << PROTO["flags"][name]


@pytest.mark.slow
def test_boot_stand_walk_stop():
    """부팅(서보 20개 확인·대조) → 서기 명령에 토크를 켜고 서기 자세 → 걷기 0.20 m/s → STOP에 멈춰 다시 서기. 넘어지지 않고, 버스 오류 0,
    하트비트가 있는 동안 STATE가 20 Hz로 온다."""
    s = Sil()
    s.run(0.5)
    st = s.state()
    assert st["act"] == "IDLE" and st["present"] == 0xFFFFF and st["config_bad"] == 0 and st["torque_on"] == 0
    assert s.phone.info == {"proto": 1, "fw": (0, 1), "joints": 20, "gesture_hash": s.phone.info["gesture_hash"]}
    assert abs(math.degrees(st["pitch"])) < 5 and abs(math.degrees(st["roll"])) < 2          # 기울기 필터가 가속도계로 처음 값을 잡았다
    s.phone.set_mode("STAND")
    s.run(4.0)
    st = s.state()
    assert st["act"] == "HOLD" and st["mode"] == 2 and st["torque_on"] == 0xFFFFF and not s.sim.fallen()
    s.run(4.0)
    assert abs(s.state()["cx_b"]) < 0.004                      # 앞뒤 추정이 한계(8 mm) 안에서 잔잔하다
    x0 = s.base_xy()
    s.phone.set_mode("WALK")
    s.phone.walk(0.20)
    s.run(8.0)
    st = s.state()
    x1 = s.base_xy()
    assert st["act"] == "WALK" and not s.sim.fallen()
    assert 1.2 < x1[0] - x0[0] < 1.9 and abs(x1[1] - x0[1]) < 0.25
    assert st["flags"] & _flag("WALKING") and st["flags"] & _flag("PHONE") and not st["flags"] & _flag("FALLEN")
    s.phone.stop(0)
    s.run(3.0)
    st = s.state()
    assert st["act"] == "HOLD" and st["mode"] == 2 and not s.sim.fallen()
    x2 = s.base_xy()
    s.run(2.0)
    assert np.linalg.norm(s.base_xy() - x2) < 0.01            # 멈춰 서 있다
    assert st["bus"]["timeout"] == 0 and st["bus"]["crc"] == 0 and st["link"]["bad"] == 0
    t = [x["t"] for x in s.phone.states]
    assert 19.0 < len(t) / (t[-1] - t[0]) < 21.0
    assert s.phone.states[-1]["batt_mv"] == pytest.approx(1000 * s.sim.volts, abs=100)
    assert s.phone.event_names() == []
