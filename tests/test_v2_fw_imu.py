"""v2 펌웨어의 IMU 처리(software/firmware/v2/core/imu.* — C++): 기울기 → 중력 방향, 자이로 영점 · 기울기 영점과 남기는 묶음,
CPU 물리(sim.v2.cpu_walk.Plant.imu_raw — 실제 IMU가 읽을 값)에서 추정한 각속도 · 중력 방향만으로 걷기 정책이 걷는가."""
import ctypes
import json
import math

import numpy as np
import pytest

from sim.v2.fw import gen
from sim.v2.fw.build import lib_path
from sim.v2.fw.harness import note

F = ctypes.POINTER(ctypes.c_float)
B = ctypes.POINTER(ctypes.c_uint8)
G = 9.81
OK, FEW, MOVING, RANGE = 0, 1, 2, 3


class Imu:
    """C++ Imu(ctypes)."""

    def __init__(self):
        L = ctypes.CDLL(str(lib_path("imu", ["imu.cpp", "capi_imu.cpp"])))
        for f in ("fw2_imu_blob_size", "fw2_imu_set_mount", "fw2_imu_zero_gyro", "fw2_imu_zero_tilt", "fw2_imu_save", "fw2_imu_load"):
            getattr(L, f).restype = ctypes.c_int
        L.fw2_imu_set_mount.argtypes = [F]
        L.fw2_imu_set_filter.argtypes = [ctypes.c_float, ctypes.c_float]
        L.fw2_imu_update.argtypes = [F, F, ctypes.c_float]
        L.fw2_imu_out.argtypes = [F, F, F]
        L.fw2_imu_zero_values.argtypes = [F]
        L.fw2_imu_save.argtypes = [B, ctypes.c_int]
        L.fw2_imu_load.argtypes = [B, ctypes.c_int]
        self.L = L
        self.n_blob = L.fw2_imu_blob_size()
        self._gy, self._ac = np.zeros(3, np.float32), np.zeros(3, np.float32)
        self._w, self._g, self._x = np.zeros(3, np.float32), np.zeros(3, np.float32), np.zeros(5, np.float32)
        L.fw2_imu_init()

    def init(self):
        self.L.fw2_imu_init()

    def set_mount(self, M) -> bool:
        m = np.ascontiguousarray(np.asarray(M, np.float32).reshape(9))
        return bool(self.L.fw2_imu_set_mount(m.ctypes.data_as(F)))

    def set_filter(self, tau, gate):
        self.L.fw2_imu_set_filter(tau, gate)

    def update(self, gyro, accel, dt=0.01):
        self._gy[:], self._ac[:] = gyro, accel
        self.L.fw2_imu_update(self._gy.ctypes.data_as(F), self._ac.ctypes.data_as(F), dt)

    def out(self):
        """(w, g, [롤, 피치, 기운 각, |a|, 준비됨])"""
        self.L.fw2_imu_out(self._w.ctypes.data_as(F), self._g.ctypes.data_as(F), self._x.ctypes.data_as(F))
        return self._w.copy(), self._g.copy(), self._x.copy()

    def zero_begin(self):
        self.L.fw2_imu_zero_begin()

    def zero_gyro(self) -> int:
        return self.L.fw2_imu_zero_gyro()

    def zero_tilt(self) -> int:
        return self.L.fw2_imu_zero_tilt()

    def zero_values(self) -> np.ndarray:
        v = np.zeros(6, np.float32)
        self.L.fw2_imu_zero_values(v.ctypes.data_as(F))
        return v

    def save(self) -> bytes:
        buf = (ctypes.c_uint8 * 64)()
        n = self.L.fw2_imu_save(buf, 64)
        return bytes(buf[:n])

    def load(self, blob: bytes) -> bool:
        buf = (ctypes.c_uint8 * max(len(blob), 1)).from_buffer_copy(blob or b"\0")
        return bool(self.L.fw2_imu_load(buf, len(blob)))


@pytest.fixture()
def imu():
    i = Imu()
    i.init()
    return i


def rot(axis, deg) -> np.ndarray:
    """단위 축 둘레로 deg° 도는 회전 행렬."""
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    q = math.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


def down(roll_deg, pitch_deg) -> np.ndarray:
    """몸통이 (롤, 피치)만큼 기울었을 때 몸통 좌표의 아래 방향 — 몸통 → 세계 = Ry(피치) · Rx(롤)."""
    R = rot([0, 1, 0], pitch_deg) @ rot([1, 0, 0], roll_deg)
    return R.T @ np.array([0.0, 0.0, -1.0])


def angle_deg(a, b) -> float:
    a, b = np.asarray(a, float), np.asarray(b, float)
    return math.degrees(math.acos(np.clip(a @ b / (np.linalg.norm(a) * np.linalg.norm(b)), -1.0, 1.0)))


def hold(imu, accel_board, gyro_board=(0, 0, 0), n=100, rng=None, gn=0.003, an=0.02):
    """같은 값(+ 잡음)을 n주기(100 Hz) 넣는다."""
    for _ in range(n):
        e1 = rng.normal(0, gn, 3) if rng is not None else 0.0
        e2 = rng.normal(0, an, 3) if rng is not None else 0.0
        imu.update(np.asarray(gyro_board) + e1, np.asarray(accel_board) + e2)


# ---- (a) 가만히 기운 자세 → 중력 방향

TILTS = [(0, 0), (10, 0), (0, -15), (20, 30), (-35, 12), (60, -40), (-5, 75)]


def test_static_tilts_give_gravity(imu):
    """알려진 롤 · 피치로 가만히 기운 몸통: g가 그 아래 방향과 0.01° 안, 롤 · 피치 · 기운 각도 맞다(달린 방향 단위 행렬)."""
    for r, p in TILTS:
        imu.init()
        d = down(r, p)
        hold(imu, -G * d, n=5)
        w, g, x = imu.out()
        assert x[4] == 1.0 and angle_deg(g, d) < 0.01, (r, p, g)
        assert math.degrees(x[0]) == pytest.approx(r, abs=0.01) and math.degrees(x[1]) == pytest.approx(p, abs=0.01)
        assert math.degrees(x[2]) == pytest.approx(angle_deg(d, [0, 0, -1]), abs=0.01)
        assert not w.any()


def test_mount_turns_board_into_trunk(imu):
    """보드가 뒤집혀 90° 돌아 달린 경우(달린 방향 = Rz(90°) · Rx(180°)): 보드 좌표 값을 넣어도 몸통 좌표의 각속도 · 중력 방향이 나온다. 회전이 아닌 행렬은 거절."""
    M = rot([0, 0, 1], 90) @ rot([1, 0, 0], 180)
    assert imu.set_mount(M)
    wt = np.array([0.3, -0.2, 0.5])
    for r, p in TILTS:
        d = down(r, p)
        imu.L.fw2_imu_reset()
        hold(imu, M.T @ (-G * d), M.T @ wt, n=1)
        w, g, _x = imu.out()
        assert angle_deg(g, d) < 0.01 and np.allclose(w, wt, atol=1e-5), (r, p)
    assert not imu.set_mount(np.diag([1.0, 1.0, -1.0]))                    # 거울상
    assert not imu.set_mount(np.diag([1.0, 1.0, 1.1]))                     # 길이 1이 아님
    assert not imu.set_mount(rot([1, 1, 0], 30) * 0.98)


def test_filter_pulls_toward_accelerometer_with_tau(imu):
    """자이로가 0인데 가속도계가 다른 방향(20° 기움)을 가리키면, g는 시간 상수 1초로 그쪽으로 간다(1초 뒤 남은 각 ≈ e⁻¹). 크기가 1 g에서 25% 넘게 벗어난 값으로는 당기지 않는다."""
    hold(imu, [0, 0, G], n=1)
    d = down(20, 0)
    hold(imu, -G * d, n=100)                                                  # 1초(100 Hz)
    _w, g, _x = imu.out()
    left = angle_deg(g, d) / 20.0
    assert 0.33 < left < 0.40, left
    imu.init()
    hold(imu, [0, 0, G], n=1)
    hold(imu, -1.3 * G * d, n=100)                                            # 1.3 g — 당기지 않는다
    _w, g, _x = imu.out()
    assert angle_deg(g, [0, 0, -1]) < 1e-3


# ---- (b) 자이로 영점

BIAS = np.radians([3.0, -3.0, 3.0])                                          # 축마다 3°/s


def test_gyro_zero_removes_bias(imu):
    """가만히 1.5초: 축마다 3°/s 치우침이 0.1°/s 아래로 준다. 영점은 보드 좌표로 빼므로 달린 방향과 상관없다."""
    rng = np.random.default_rng(1)
    for M in (np.eye(3), rot([0, 0, 1], 90) @ rot([1, 0, 0], 180)):
        imu.init()
        assert imu.set_mount(M)
        imu.zero_begin()
        hold(imu, M.T @ [0, 0, G], BIAS, n=150, rng=rng)
        assert imu.zero_gyro() == OK
        z = imu.zero_values()
        assert np.abs(np.degrees(z[:3] - BIAS)).max() < 0.1 and z[5] == 1
        hold(imu, M.T @ [0, 0, G], BIAS, n=50, rng=rng)
        ws = []
        for _ in range(100):
            hold(imu, M.T @ [0, 0, G], BIAS, n=1, rng=rng)
            ws.append(imu.out()[0])
        print(f"\n  영점 뒤 남은 치우침: {np.degrees(np.mean(ws, axis=0)).round(3)} °/s")
        assert np.abs(np.degrees(np.mean(ws, axis=0))).max() < 0.1


def test_gyro_zero_refuses_when_moving(imu):
    """움직이는 동안의 표본으로는 영점을 잡지 않는다(영점은 그대로): 흔들림 · 천천히 기울기 · 일정하게 돌기(10°/s 넘음) · 표본 모자람."""
    rng = np.random.default_rng(2)
    imu.zero_begin()
    for k in range(150):                                                     # 0.5 Hz로 ±20°/s 흔들림(손에 든 채)
        wz = math.radians(20.0) * math.sin(2 * math.pi * 0.5 * k / 100)
        hold(imu, [0, 0, G], BIAS + [0, 0, wz], n=1, rng=rng)
    assert imu.zero_gyro() == MOVING and imu.zero_tilt() == MOVING
    imu.zero_begin()
    for k in range(200):                                                     # 1°/s로 천천히 앞으로 기울기(2초 동안 2°) — 자이로는 거의 일정
        d = down(0, k / 100.0)
        hold(imu, -G * d, BIAS + [0, math.radians(1.0), 0], n=1, rng=rng)
    assert imu.zero_gyro() == MOVING
    imu.zero_begin()
    hold(imu, [0, 0, G], BIAS + np.radians([0, 0, 15.0]), n=150, rng=rng)    # 일정하게 15°/s로 돌기
    assert imu.zero_gyro() == RANGE
    imu.zero_begin()
    hold(imu, [0, 0, G], BIAS, n=20, rng=rng)
    assert imu.zero_gyro() == FEW
    imu.zero_begin()
    hold(imu, [0, 0, 0.5 * G], BIAS, n=150, rng=rng)                         # 고른 값이라도 크기가 1 g가 아니면(떨어지는 중 등) 거절
    assert imu.zero_gyro() == MOVING
    assert not imu.zero_values().any()


NEED_POLICY = pytest.mark.skipif(not (gen.POLICY / "policy.npz").exists(), reason="내보낸 정책이 없다(python -m sim.v2.export)")


@NEED_POLICY
def test_gyro_zero_refuses_walking_samples():
    """CPU 물리에서 걷는 동안 읽은 값(실제 IMU 값 흉내)으로는 영점을 잡지 않는다."""
    i = Imu()
    plant, S, pol = _plant()
    ges = S["gesture_joints"]
    gc = pol.default[pol.ges_ids]
    i.zero_begin()
    for k in range(100):                                                     # 2초
        s = plant.read()
        plant.write(S["action_joints"], pol.step(s["gyro"], s["gravity"], s["q"], s["qd"], [0.2, 0, 0], gc))
        plant.write(ges, gc)
        for j in range(S["plant"]["decimation"]):
            plant.step()
            if j % 2:
                i.update(*plant.imu_raw())
    assert i.zero_gyro() == MOVING


# ---- (c) 기울기 영점 · 남기는 묶음

def test_tilt_zero_removes_mount_error(imu):
    """IMU가 3° 기울어 달림(수평 축 둘레): 똑바로 세워 영점을 잡으면 똑바로 · 기운 자세 모두 중력 방향이 0.1° 안, 각속도도 몸통 좌표로 맞다.
    달린 방향에 돌림(요) 1.5°가 섞이면 기울기 영점으로는 그 몫이 남는다 — 기운 자세의 중력 방향은 1.5° × sin(기운 각) 안, 각속도 방향은 1.5°쯤."""
    rng = np.random.default_rng(3)
    for Mtrue, yaw, wlim in ((rot([math.cos(0.5), math.sin(0.5), 0], 3.0), 0.0, 0.1), (rot([0, 0, 1], 1.5) @ rot([math.cos(0.5), math.sin(0.5), 0], 3.0), 1.5, 1.6)):
        imu.init()
        hold(imu, Mtrue.T @ [0, 0, G], n=10)
        before = angle_deg(imu.out()[1], [0, 0, -1])
        imu.zero_begin()
        hold(imu, Mtrue.T @ [0, 0, G], n=150, rng=rng)
        assert imu.zero_tilt() == OK
        hold(imu, Mtrue.T @ [0, 0, G], n=10)
        after = angle_deg(imu.out()[1], [0, 0, -1])
        assert before == pytest.approx(3.0, abs=0.01) and after < 0.1, (before, after)
        worst = wworst = 0.0
        wt = np.array([0.4, -0.3, 0.2])
        for r, p in TILTS[:5]:
            d = down(r, p)
            imu.L.fw2_imu_reset()
            hold(imu, Mtrue.T @ (-G * d), Mtrue.T @ wt, n=1)
            w, g, _x = imu.out()
            e = angle_deg(g, d)
            assert e < 0.05 + yaw * math.sin(math.radians(angle_deg(d, [0, 0, -1]))), (r, p, e)
            worst, wworst = max(worst, e), max(wworst, angle_deg(w, wt))
        print(f"\n  달린 방향 오차 {angle_deg(Mtrue @ [0, 0, 1], [0, 0, 1]):.2f}° + 요 {yaw}°: 영점 전 {before:.2f}° → 뒤 {after:.3f}°, "
              f"기운 자세(36°까지)에서 가장 큰 오차 — 중력 방향 {worst:.3f}° · 각속도 방향 {wworst:.3f}°")
        assert wworst < wlim


def test_tilt_zero_refuses_large_tilt(imu):
    """12° 기운 채로는 기울기 영점을 잡지 않는다(똑바로 세우지 않은 것으로 본다)."""
    imu.zero_begin()
    hold(imu, -G * down(12, 0), n=100)
    assert imu.zero_tilt() == RANGE and not imu.zero_values().any()


def test_blob_survives_save_load_and_rejects_corruption(imu):
    """영점 둘을 묶음으로 꺼내 처음 상태의 IMU에 되살리면 값과 출력이 같다. 한 바이트라도 바뀐 묶음 · 다른 판 · 짧은 묶음은 받지 않는다(값은 그대로)."""
    rng = np.random.default_rng(4)
    Mtrue = rot([1, 2, 0], 3.0)
    imu.zero_begin()
    hold(imu, Mtrue.T @ [0, 0, G], BIAS, n=150, rng=rng)
    assert imu.zero_gyro() == OK and imu.zero_tilt() == OK
    z = imu.zero_values()
    blob = imu.save()
    assert len(blob) == imu.n_blob == 26 and blob[:3] == b"IM\x01" and blob[3] == 3
    hold(imu, Mtrue.T @ (-G * down(10, -5)), Mtrue.T @ [0.2, 0.1, 0] + BIAS, n=1)
    ref = imu.out()
    imu.init()
    assert not imu.zero_values().any()
    for k in range(len(blob)):                                               # 바이트 하나씩 바꾼 묶음
        bad = bytearray(blob)
        bad[k] ^= 0x40
        assert not imu.load(bytes(bad)), k
    assert not imu.load(blob[:-1]) and not imu.load(b"")
    bad = bytearray(blob)                                                    # 다른 판(검사합은 맞게 다시)
    bad[2] = 2
    c = _crc16(bytes(bad[:24]))
    bad[24], bad[25] = c & 0xFF, c >> 8
    assert not imu.load(bytes(bad))
    assert not imu.zero_values().any()
    assert imu.load(blob)
    assert np.array_equal(imu.zero_values(), z)
    hold(imu, Mtrue.T @ (-G * down(10, -5)), Mtrue.T @ [0.2, 0.1, 0] + BIAS, n=1)
    out = imu.out()
    assert all(np.array_equal(a, b) for a, b in zip(out, ref))
    assert angle_deg(out[1], down(10, -5)) < 0.1


def _crc16(p: bytes) -> int:
    c = 0xFFFF
    for b in p:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


# ---- (d) CPU 물리에서 닫힌 고리

def _plant():
    from sim.v2.cpu_walk import Plant
    from sim.v2.policy_net import Policy
    S = json.loads((gen.POLICY / "policy.json").read_text(encoding="utf-8"))
    return Plant(S), S, Policy(gen.POLICY)


@NEED_POLICY
def test_closed_loop_walks_on_estimated_imu():
    """numpy 정책이 이 IMU 처리의 w · g만 보고 CPU 물리에서 걷는다. 실제 IMU 흉내: 보드 좌표 값(Plant.imu_raw — 5 ms마다, 두 번 평균해 100 Hz로),
    자이로 치우침 축마다 2°/s(켤 때 펌웨어 Robot::begin처럼 힘을 넣기 전, 사람이 붙든 채 1초 모아 영점 — 정책이 서 있는 동안에는 영점을 잡지 않는다), 고치지 않은 달린 방향 오차 2°, 잡음. 앞 0.2 m/s 8초 — 넘어지지 않고 앞 속도 0.14~0.24 m/s(걷기 2초 뒤부터 평균).
    걷는 동안 추정한 중력 방향의 오차(참값과의 각 — 달린 방향 오차 포함 · 필터만)를 적는다."""
    plant, S, pol = _plant()
    imu = Imu()
    rng = np.random.default_rng(5)
    hz, dec, dt = S["policy_hz"], S["plant"]["decimation"], S["plant"]["physics_dt"]
    per = int(round(0.01 / dt))                                              # IMU 주기 10 ms = 물리 걸음 2
    Mtrue = rot([1, 1, 0], 2.0)                                              # 보드가 몸통에 2° 기울어 달림(펌웨어는 모른다 — 달린 방향 단위 행렬)
    gb = np.radians([2.0, -2.0, 2.0])
    ges = S["gesture_joints"]
    gc = pol.default[pol.ges_ids]
    up_min = math.cos(math.radians(70.0))
    acc = {"g": np.zeros(3), "a": np.zeros(3), "n": 0}
    err_tot, err_flt, vel = [], [], []

    def physics(walking: bool, held=None):
        for _ in range(dec):
            if held is not None:
                plant.d.qpos[:7], plant.d.qvel[:6] = held, 0.0
            plant.step()
            if held is not None:                                             # 사람이 붙든 동안(harness.Sil.hold와 같다): 몸통은 가만히 — 자이로 0 · 가속도계는 중력만
                plant.d.qpos[:7], plant.d.qvel[:6] = held, 0.0
                R = plant.d.xmat[plant.trunk].reshape(3, 3)
                gy, ac = gb.copy(), Mtrue.T @ (R.T @ np.array([0.0, 0.0, 9.81]))
            else:
                gy, ac = plant.imu_raw(Mtrue, gb)
            acc["g"] += gy + rng.normal(0, 0.003, 3)
            acc["a"] += ac + rng.normal(0, 0.03, 3)
            acc["n"] += 1
            if acc["n"] == per:
                imu.update(acc["g"] / per, acc["a"] / per, per * dt)
                acc["g"][:], acc["a"][:], acc["n"] = 0.0, 0.0, 0
                if walking:
                    gt = plant.read()["gravity"]
                    g_est = imu.out()[1]
                    err_tot.append(angle_deg(g_est, gt))
                    err_flt.append(angle_deg(g_est, Mtrue.T @ gt))

    def policy_step(cmd, walking):
        w, g, _x = imu.out()
        s = plant.read()
        plant.write(S["action_joints"], pol.step(w, g, s["q"], s["qd"], cmd, gc))
        plant.write(ges, gc)
        physics(walking)

    held = plant.d.qpos[:7].copy()                                           # 켤 때: 힘을 넣기 전 붙든 채 1초 모아 자이로 영점(CFG_GYRO_ZERO_S)
    imu.zero_begin()
    for _k in range(int(1.0 * hz)):
        physics(False, held)
    assert imu.zero_gyro() == OK
    pol.reset()                                                              # 영점이 끝나야 서기를 받는다 — 놓고 1.6초 서 있다가 걷는다
    for _k in range(int(1.6 * hz)):
        policy_step([0.0, 0.0, 0.0], False)
    bias_left = np.degrees(imu.zero_values()[:3] - gb)
    fell = False
    for k in range(int(8.0 * hz)):
        policy_step([0.2, 0.0, 0.0], True)
        _pos, vb, up = plant.base()
        if k >= 2.0 * hz:
            vel.append(vb[0])
        if up < up_min:
            fell = True
            break
    vx = float(np.mean(vel)) if vel else 0.0
    et, ef = np.array(err_tot), np.array(err_flt)
    rms = lambda e: float(np.sqrt(np.mean(e ** 2)))
    print(f"\n  영점 뒤 남은 자이로 치우침 {bias_left.round(2)} °/s · 필터 tau 1.0 s · 문턱 25%")
    print(f"  추정 IMU + numpy 정책 + CPU 물리: 넘어짐 {fell}, 앞 속도 {vx:.3f} m/s")
    print(f"  걷는 동안 중력 방향 오차: 참값과 RMS {rms(et):.2f}° · 최대 {et.max():.2f}°(달린 방향 2° 포함), 필터만 RMS {rms(ef):.2f}° · 최대 {ef.max():.2f}°")
    note(imu_est_vx=vx, imu_est_fell=fell, imu_err_rms_deg=rms(et), imu_err_max_deg=et.max())
    assert not fell and 0.14 < vx < 0.24, (fell, vx)
    assert np.abs(bias_left).max() < 1.0
