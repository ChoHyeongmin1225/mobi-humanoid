"""v2 서보 벤치(software/bench/hd1910) — 서보가 오기 전이라 모두 가짜 서보(드라이런)로만 본다. 실물로 확인한 것은 없다."""
import subprocess
import sys
import types

import numpy as np
import pytest

from bench.hd1910 import analysis as an
from bench.hd1910 import centre, config, direction, dump, fit, measure, scan, setid
from bench.hd1910.fake import RAD, SimServo, Truth
from bench.hd1910.port import DryPort, Hd1910, SerialPort, parse_reply, strip_echo
from sim.v2.fw.bus import FakeBus, packet

# 가짜 서보의 참값을 학습 모델에서 비켜 둔 것 — fit이 되찾아야 한다
SHIFTED = ("kt=0.56,ke=0.70,armature=0.0022,base=0.020,stribeck=0.012,load=0.18,load_stribeck=0.16,load_scale=1.0,"
           "kp_per_p=0.17,lag_ms=9,therm_r=12,therm_tau=400")
# 되찾는 허용 오차(상대) — 실물에서는 모델이 맞지 않는 만큼 더 벌어진다
TOL = {"kt_R": 0.03, "ke": 0.03, "armature": 0.05, "kp_per_p": 0.03, "c_load": 0.05, "b_still": 0.05, "base": 0.25, "R_th": 0.05, "tau_th": 0.05}
TOL_LAG_MS = 1.5


@pytest.fixture(autouse=True)
def results(tmp_path, monkeypatch):
    monkeypatch.setenv("BENCH_RESULTS", str(tmp_path))
    return tmp_path


# ------------------------------------------------------------ 버스 · 포트
def test_no_pyserial_needed_for_dry_run():
    code = ("import sys; import bench.hd1910.measure, bench.hd1910.fit, bench.hd1910.scan, bench.hd1910.dump, bench.hd1910.setid, "
            "bench.hd1910.centre, bench.hd1910.direction, bench.hd1910.config; assert 'serial' not in sys.modules")
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr


def test_reply_parse_and_echo():
    sent = packet(1, 0x02, bytes([56, 2]))
    reply = packet(1, 0x00, bytes([0x00, 0x08]))
    assert parse_reply(reply) == (1, 0, bytes([0x00, 0x08]))
    assert parse_reply(b"\xff" + reply) == (1, 0, bytes([0x00, 0x08]))           # 머리 앞 0xFF가 더 있어도
    assert strip_echo(sent + reply, sent) == reply
    assert strip_echo(sent[:3], sent) is None                                      # 에코가 덜 왔다 — 기다린다
    assert strip_echo(reply, sent) == reply                                        # 에코 없는 어댑터


def test_serial_port_strips_echo(monkeypatch):
    """실물 포트(SerialPort)를 가짜 pyserial로: 보낸 바이트를 되돌려 주는 어댑터에서도 답을 읽는다."""
    bus = FakeBus(ids=[1])
    bus.echo = True

    class Ser:
        def __init__(self, *a, **k):
            self.buf = bytearray()
            self.in_waiting = 0

        def reset_input_buffer(self):
            self.buf.clear()

        def write(self, data):
            bus.write(bytes(data))
            self.buf += bus.read(1024, 6000)
            self.in_waiting = len(self.buf)

        def flush(self):
            pass

        def read(self, n):
            out = bytes(self.buf[:n])
            del self.buf[:n]
            self.in_waiting = len(self.buf)
            return out

        def close(self):
            pass

    monkeypatch.setitem(sys.modules, "serial", types.SimpleNamespace(Serial=Ser))
    port = SerialPort("/dev/null")
    cli = Hd1910(port, timeout_s=0.02)
    assert cli.ping(1)
    assert cli.get(1, "present_position") == 2048
    assert port.echo_seen


def test_fake_and_fit_simulation_agree():
    """fit이 쓰는 시뮬(analysis.sim_batch)이 가짜 서보(fake.SimServo)와 같은 식이다 — 같은 계단에서 같은 길."""
    T = Truth()
    m = SimServo(T, enc=2000.0)
    m.p_gain = 16
    m.set_torque(True, 2000.0)
    m.command(0.0, 2100.0)
    ts = np.arange(1, 600) * 0.0005
    got = []
    for t in ts:
        m.advance(t)
        got.append(m.enc * RAD)
    A = an.assumed()
    fr = {"base": T.base, "stribeck": T.stribeck, "c0": T.load_scale * T.load, "cs": T.load_scale * T.load_stribeck, "ws": T.w_stribeck, "alpha": T.alpha}
    t2, q = an.sim_batch(np.array([T.kp_per_p * 16]), np.array([T.armature]), kd=T.kd(), fr=fr, V=T.supply_v, kt=T.kt, R=T.R, ke=T.ke,
                         limit=T.limit, lag=T.lag_ms * 1e-3, q0=2000 * RAD, goal_old=2000 * RAD, goal_new=2100 * RAD, t_end=0.3)
    sim = np.interp(ts, t2, q[0])
    assert np.max(np.abs(sim - np.array(got))) < 0.5 * RAD
    assert A["kp"][16] == pytest.approx(3.304, rel=1e-3)


# ------------------------------------------------------------ 준비 스크립트
def test_scan_finds_servo_at_other_baud():
    found = scan.main(["--dry-run", "--dry-ids", "3", "--dry-baud-index", "6", "--max-id", "10"])
    assert [(r["baud"], r["id"]) for r in found] == [(57_600, 3)]


def test_dump_flags_wrong_and_missing_register():
    clean = dump.main(["--dry-run"])
    assert clean["mismatch"] == []
    assert not any(m["nonzero"] for m in clean["missing"])
    res = dump.main(["--dry-run", "--dry-poke", "22=25,24=7"])                  # KD(22)를 틀린 값으로, yaml에 없는 24에 값
    bad = {m["name"] for m in res["mismatch"]}
    assert bad == {"kd"}
    assert [m["addr"] for m in res["missing"] if m["nonzero"]] == [24]
    assert 24 in [m["addr"] for m in res["missing"]] and 0 in [m["addr"] for m in res["missing"]]   # 모든 빈 주소를 적는다


def test_setid_unlocks_and_relocks():
    r = setid.main(["--dry-run", "--from", "1", "--joint", "l_knee", "--verify"])
    assert r["ok"] and r["new"] == 18 and r["after_power"] == 18


@pytest.mark.parametrize("mid,verdict", [(2048, "2048 —"), (2047, "2047")])
def test_centre_reports_which_centre(mid, verdict):
    r = centre.main(["--dry-run", "--ids", "15,18", "--dry-cal-mid", str(mid)])
    assert r["centre_read"] == [mid]
    assert verdict in r["verdict"]
    assert r["all_within_2deg"]
    assert all(row["before"]["position"] != row["after"]["position"] for row in r["rows"])


@pytest.mark.parametrize("ccw,sign", [(True, 1), (False, 1), (True, -1), (False, -1)])
def test_direction_answers_both_ways(ccw, sign):
    r = direction.main(["--dry-run", "--dry-truth", f"ccw_positive={int(ccw)},speed_sign={sign}"])
    assert r["ccw_positive"] is ccw
    assert r["matches_yaml"] is ccw                                               # servos.yaml은 true
    assert r["speed_sign"] == sign
    assert r["speed_steps_per_count"] == pytest.approx(50, rel=0.02)


def test_config_writes_and_checks():
    w = config.main(["--dry-run", "--joint", "r_knee"])
    assert not w["bad"]
    c = config.main(["--dry-run", "--ids", "all", "--check"])                    # 쓰지 않은 가짜 20개 — 공장 값(KP 32)이라 다름
    assert {r["name"] for r in c["bad"]} >= {"kp", "kp_ram"}
    assert not c["absent"]


# ------------------------------------------------------------ 측정 · 맞춤
def test_measure_each_dry_run(results):
    """시험마다 따로 돌아 JSON을 남긴다(가짜라고 적힌 채)."""
    import json
    for t in measure.TESTS:
        measure.main([t, "--dry-run", "--reps", "1", "--minutes", "3"])
        files = list(results.glob(f"{t}_*.json"))
        assert len(files) == 1, t
        d = json.loads(files[0].read_text(encoding="utf-8"))
        assert d["dry_run"] is True and d["verified"] is False


def test_fit_on_default_fake_is_all_inside():
    out = fit.main(["--dry-run"])
    verdicts = {row[0]: row[4] for row in out["verdicts"]}
    assert all(v == "안" for v in verdicts.values()), verdicts
    assert "kt" in out["proposal"]["servos"]["HD1910_bam"]


def test_fit_recovers_shifted_fake():
    out = fit.main(["--dry-run", "--dry-truth", SHIFTED])
    X, T = out["X"], Truth.parse(SHIFTED)
    st = X["step"]

    def rel(got, want):
        return abs(got - want) / abs(want)

    assert rel(X["kt_R"], T.kt / T.R) < TOL["kt_R"]
    assert rel(X["ke"], T.ke) < TOL["ke"]
    assert rel(st["J"], T.armature) < TOL["armature"]
    for P in (5, 16):
        assert rel(st["kp"][P] * T.v_ref / st["volts"] / P, T.kp_per_p) < TOL["kp_per_p"]
    fr = X["fr"]
    assert rel(fr["c0"] + fr["cs"], T.load_scale * (T.load + T.load_stribeck)) < TOL["c_load"]
    assert rel(fr["base"] + fr["stribeck"], T.base + T.stribeck) < TOL["b_still"]
    assert rel(fr["base"], T.base) < TOL["base"]
    assert abs(X["latency"]["lag_ms"] - T.lag_ms) < TOL_LAG_MS
    assert rel(X["heat"]["R_th"], T.therm_r) < TOL["R_th"]
    assert rel(X["heat"]["tau_s"], T.therm_tau) < TOL["tau_th"]
    v = {row[0]: row[4] for row in out["verdicts"]}
    assert v["관성 armature(kg·m²)"].startswith("밖")                            # 0.0022는 학습 범위(×1.2 = 0.00214) 밖
    assert "펌웨어 P" in v["위치 제어 세기 P 5 @7.4 V(N·m/rad)"]                 # 세기만 다르면 P로 맞추라고
    assert out["proposal"]["firmware"]["leg_p_for_trained_stiffness"] == pytest.approx(an.assumed()["kp"][5] / T.kp_per_p, rel=0.05)


def test_dry_port_answers_only_at_its_baud():
    port = DryPort(ids=[1])
    cli = Hd1910(port)
    assert cli.ping(1)
    port.set_baud(115_200)
    assert not cli.ping(1, tries=0)
