"""단계 4-1 서보 설정 스크립트(bench/servo_config.py): 공장 값(ID 1 · 57,600 bps) 가짜 서보를 관절마다 하나씩 설정하고, 그 20개를 한 버스에 모아
펌웨어의 부팅 대조를 통과하는지까지 본다 — 스크립트와 펌웨어가 같은 표를 쓴다는 확인이기도 하다."""
import pytest

from bench import servo_config as sc
from sim.sil import gen
from sim.sil.bus import SimBus, factory_bus
from sim.sil.lib import Board, Core


def test_configure_factory_servo_and_firmware_accepts_it():
    rows, common = gen.servo_table(), gen.SERVO_COMMON
    done = {}
    for row in rows:
        bus = factory_bus(row)                                 # 서보 하나만 꽂은 버스
        rec = sc.configure(sc.SimPort(bus), row, common, log=lambda *_: None)
        assert rec["ok"] and rec["id"] == row["id"], rec
        assert "id" in rec["changed"] or row["id"] == 1
        assert "baud" in rec["changed"]
        s = bus.servos[row["id"]]
        assert s.get(8) == common["baud_code"] and s.get(9) == common["return_delay"] and s.get(10) & 1 == row["reverse"] and s.get(11) == row["op_mode"]
        assert (s.get(52), s.get(48)) == (row["min_pos"], row["max_pos"]) and s.get(31) == common["temp_limit"]
        if row["current_limit"]:
            assert s.get(38) == row["current_limit"]
        # 한 번 더 돌려도 바꿀 것이 없다(이미 설정된 서보를 2 Mbps · 제 ID에서 찾는다)
        again = sc.configure(sc.SimPort(bus), row, common, log=lambda *_: None)
        assert again["ok"] and again["changed"] == []
        done[row["id"]] = s
    # 설정한 20개를 한 버스에: 펌웨어의 부팅 대조가 모두 받아들인다
    bus = SimBus(rows, common, configured=False)
    bus.servos = done
    core = Core()
    core.attach(Board(bus))
    assert core.L.fw_servos_boot() == 20 and core.L.fw_servos_mask(1) == 0
    assert sc.check_all(sc.SimPort(bus), rows, common, log=lambda *_: None) == {r["id"]: [] for r in rows}


def test_wrong_model_is_refused_and_check_reports_mismatch():
    rows, common = gen.servo_table(), gen.SERVO_COMMON
    knee = next(r for r in rows if r["joint"] == "l_knee")       # XC430 자리
    ankle = next(r for r in rows if r["joint"] == "l_ankle_pitch")   # XL430
    bus = factory_bus(ankle)                                    # XL430을 꽂고 무릎으로 설정하려 한다
    with pytest.raises(ValueError):
        sc.configure(sc.SimPort(bus), knee, common, log=lambda *_: None)
    assert bus.servos[1].get(7) == 1 and bus.servos[1].get(8) == 1          # 아무것도 쓰지 않았다
    # 다 조립한 버스에서 한 서보의 위치 한계가 예전 표의 값(뒤집힌 값)이면 대조가 잡는다
    bus = SimBus(rows, common)
    bus.servos[18].put(48, 2048)
    bus.servos[18].put(52, 878)
    bad = sc.check_all(sc.SimPort(bus), rows, common, log=lambda *_: None)
    assert [k for k, v in bad.items() if v] == [18] and {b[0] for b in bad[18]} == {"max_pos", "min_pos"}
    # 서보가 없으면
    with pytest.raises(IOError):
        b2 = factory_bus(knee)
        b2.servos[1].alive = False
        sc.configure(sc.SimPort(b2), knee, common, log=lambda *_: None)
