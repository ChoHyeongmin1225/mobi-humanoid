"""v2 펌웨어의 걷기 정책 실행(software/firmware/v2/core/policy.* — C++)을 numpy 기준 구현(sim.v2.policy_net.Policy)과 대조하고,
CPU 물리(sim.v2.cpu_walk.Plant)에서 C++ 정책으로 걷게 한다. 생성 헤더(gen/policy_data.h)가 정책 파일과 맞는지도 본다."""
import ctypes
import json
import math
import time

import numpy as np
import pytest

from sim.v2.fw import gen
from sim.v2.fw.build import lib_path
from sim.v2.policy_net import Policy

pytestmark = pytest.mark.skipif(not (gen.POLICY / "policy.npz").exists(), reason="내보낸 정책이 없다(python -m sim.v2.export)")

F = ctypes.POINTER(ctypes.c_float)


class Pol:
    """C++ WalkPolicy(ctypes)."""

    def __init__(self):
        L = ctypes.CDLL(str(lib_path("policy", ["policy.cpp", "capi_policy.cpp"])))
        for f in ("fw2_pol_nobs", "fw2_pol_nj", "fw2_pol_na", "fw2_pol_ng", "fw2_pol_macs", "fw2_pol_act_joint", "fw2_pol_ges_joint"):
            getattr(L, f).restype = ctypes.c_int
        for f in ("fw2_pol_run", "fw2_pol_sha256", "fw2_pol_joint_name"):
            getattr(L, f).restype = ctypes.c_char_p
        L.fw2_pol_step.argtypes = [F] * 7
        L.fw2_pol_step.restype = None
        L.fw2_pol_prev.argtypes = [F]
        L.fw2_pol_reset.restype = None
        self.L = L
        self.nj, self.na, self.ng, self.nobs = L.fw2_pol_nj(), L.fw2_pol_na(), L.fw2_pol_ng(), L.fw2_pol_nobs()
        self.joints = [L.fw2_pol_joint_name(i).decode() for i in range(self.nj)]
        self.out = np.zeros(self.na, np.float32)

    def reset(self):
        self.L.fw2_pol_reset()

    def step(self, gyro, gravity, q, qd, cmd, gesture=None) -> np.ndarray:
        a = [np.ascontiguousarray(x, np.float32) for x in (gyro, gravity, q, qd, cmd)]
        g = None if gesture is None else np.ascontiguousarray(gesture, np.float32)
        self.L.fw2_pol_step(*(x.ctypes.data_as(F) for x in a), None if g is None else g.ctypes.data_as(F), self.out.ctypes.data_as(F))
        return self.out.copy()

    def prev(self) -> np.ndarray:
        p = np.zeros(self.na, np.float32)
        self.L.fw2_pol_prev(p.ctypes.data_as(F))
        return p


@pytest.fixture(scope="module")
def pol():
    return Pol()


@pytest.fixture(scope="module")
def ref():
    return Policy(gen.POLICY)


def test_generated_header_is_current(tmp_path):
    """gen/policy_data.h는 저장소의 정책 파일(policy.npz · json)에서 다시 만든 것과 글자 하나까지 같다 — 정책을 바꾸면 `python -m sim.v2.fw.gen`."""
    p = gen.render(tmp_path / "policy_data.h")
    assert p.read_bytes() == gen.OUT.read_bytes(), "software/firmware/v2/gen/policy_data.h가 낡았다 — python -m sim.v2.fw.gen"
    assert gen.render(tmp_path / "again.h").read_bytes() == p.read_bytes()                       # 같은 입력 → 같은 파일


def test_tables_match_the_description(pol, ref):
    S = ref.spec
    assert (pol.nobs, pol.nj, pol.na, pol.ng) == (ref.n_obs, len(S["joints"]), ref.n_act, len(S["gesture_joints"]))
    assert pol.joints == S["joints"]
    assert [pol.L.fw2_pol_act_joint(i) for i in range(pol.na)] == ref.act_ids
    assert [pol.L.fw2_pol_ges_joint(i) for i in range(pol.ng)] == ref.ges_ids
    assert pol.L.fw2_pol_run().decode() == S["run"]
    assert pol.L.fw2_pol_macs() == sum(w.size for w in ref.W)


def _inputs(ref, rng):
    """관측 한 줄 = 평균 + 표준편차 × 정규분포(학습 때 본 크기) → 정책에 넣는 물리 값으로 나눈다."""
    x = ref.mean + ref.std * rng.standard_normal(ref.n_obs).astype(np.float32)
    d = ref.default
    g = d[ref.ges_ids]
    return x[0:3], x[3:6], x[6:26] + d, x[26:46], x[58:61], x[61:69] + g


def test_step_matches_numpy(pol, ref):
    """무작위 입력 200개를 차례로: 다리 목표 각과 직전 행동이 numpy 기준과 1e-4 안. 중간에 reset, 몸짓 없음(nullptr = 서기 자세)도 섞는다."""
    rng = np.random.default_rng(7)
    pol.reset()
    ref.reset()
    worst = 0.0
    for k in range(200):
        if k == 120:                                              # 다시 시작: 직전 행동이 0으로
            pol.reset()
            ref.reset()
            assert not pol.prev().any()
        gy, gr, q, qd, cmd, ges = _inputs(ref, rng)
        if k % 10 == 3:
            ges = None
        t_ref = ref.step(gy, gr, q, qd, cmd, ges)
        t_c = pol.step(gy, gr, q, qd, cmd, ges)
        worst = max(worst, float(np.abs(t_c - t_ref).max()), float(np.abs(pol.prev() - ref.prev).max()))
    print(f"\n  numpy 기준과의 가장 큰 차: {worst:.2e} rad")
    assert worst < 1e-4


def _plant_spec():
    return json.loads((gen.POLICY / "policy.json").read_text(encoding="utf-8"))


def test_closed_loop_walks_on_cpu_plant(pol):
    """C++ 정책이 CPU 물리(cpu_walk.Plant)를 걷게 한다: 앞 0.2 m/s 명령 8초 — 넘어지지 않고 앞 속도 0.14~0.24 m/s(2초 뒤부터 평균)."""
    from sim.v2.cpu_walk import Plant
    S = _plant_spec()
    plant = Plant(S)
    hz, dec = S["policy_hz"], S["plant"]["decimation"]
    ges = S["gesture_joints"]
    g_cur = np.array([S["default_pose"][S["joints"].index(j)] for j in ges], np.float32)   # 팔 · 목은 서기 자세
    cmd = np.array([0.2, 0.0, 0.0], np.float32)
    up_min = math.cos(math.radians(70.0))
    pol.reset()
    vel, fell = [], False
    for k in range(int(8.0 * hz)):
        s = plant.read()
        t = pol.step(s["gyro"], s["gravity"], s["q"], s["qd"], cmd, g_cur)
        plant.write(S["action_joints"], t)
        plant.write(ges, g_cur)
        for _ in range(dec):
            plant.step()
        _pos, vb, up = plant.base()
        if k >= 2.0 * hz:
            vel.append(vb[0])
        if up < up_min:
            fell = True
            break
    vx = float(np.mean(vel)) if vel else 0.0
    print(f"\n  C++ 정책 + CPU 물리: 넘어짐 {fell}, 앞 속도 {vx:.3f} m/s")
    assert not fell and 0.14 < vx < 0.24, (fell, vx)


def test_cost_per_step(pol, ref):
    """곱셈-덧셈 수와 이 PC에서 한 번 도는 시간(재기만 한다 — 보드의 값은 실물에서)."""
    rng = np.random.default_rng(3)
    ins = [_inputs(ref, rng) for _ in range(50)]
    pol.reset()
    n = 2000
    t0 = time.perf_counter()
    for i in range(n):
        pol.step(*ins[i % len(ins)])
    dt = (time.perf_counter() - t0) / n
    print(f"\n  곱셈-덧셈 {pol.L.fw2_pol_macs():,}번/주기, 이 PC에서 {dt * 1e6:.0f} µs/주기(ctypes 호출 포함)")
