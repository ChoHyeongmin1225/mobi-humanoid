"""v2 펌웨어의 걷기 정책 실행(software/firmware/v2/core/policy.* — C++)을 numpy 기준 구현(sim.v2.policy_net.Policy)과 대조하고,
CPU 물리(sim.v2.cpu_walk.Plant)에서 C++ 정책으로 걷게 한다. 생성 헤더(gen/policy_data.h)가 정책 파일과 맞는지도 본다.

펌웨어의 가중치는 반정밀도다(2026-12-10 — 단정밀도로는 UNO Q 스케치 칸에 들어가지 않는다). 그래서 대조는 둘:
- 좁은 대조: 가중치 넷을 float16으로 반올림한 기준(Policy(weights="float16") — 펌웨어가 쓰는 바로 그 수)과 2e-5 안.
- 넓은 대조: 내보낸 그대로의 float32 정책(정책 파일이 원본)과의 차 — 무작위 관측과 걷는 동안, 서보 목표 각 0.1° 안."""
import ctypes
import json
import math
import time

import numpy as np
import pytest

from sim.v2.fw import gen
from sim.v2.fw.build import lib_path
from sim.v2.fw.harness import note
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
        L.fw2_pol_half.argtypes, L.fw2_pol_half.restype = [ctypes.c_int], ctypes.c_float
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
    """좁은 기준: 가중치만 float16으로 반올림(펌웨어와 같은 수)."""
    return Policy(gen.POLICY, weights="float16")


@pytest.fixture(scope="module")
def ref32():
    """원본: 내보낸 float32 정책."""
    return Policy(gen.POLICY)


TOL_TIGHT = 2e-5                       # rad · 행동 — 반정밀도 기준과의 차(합의 순서 · expm1f 차이만)
TOL_DEG = 0.1                          # ° — float32 정책과의 서보 목표 각 차


def test_half_conversion_is_exact(pol):
    """가중치를 푸는 함수(core half_to_float — PC에서는 비트 연산)가 65,536개 모든 비트에서 numpy float16 → float32와 같다."""
    bits = np.arange(65536, dtype=np.uint16)
    want = bits.view(np.float16).astype(np.float32)
    got = np.array([pol.L.fw2_pol_half(int(b)) for b in bits], np.float32)
    nan = np.isnan(want)
    assert (np.isnan(got) == nan).all()
    assert (got[~nan].view(np.uint32) == want[~nan].view(np.uint32)).all()      # ±0 · 비정규 수까지 비트로 같다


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
    """무작위 입력 200개를 차례로: 다리 목표 각과 직전 행동이 반정밀도 가중치의 numpy 기준과 2e-5 안. 중간에 reset, 몸짓 없음(nullptr = 서기 자세)도 섞는다."""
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
    print(f"\n  numpy 기준(가중치 float16)과의 가장 큰 차: {worst:.2e}")
    assert worst < TOL_TIGHT


def test_half_weights_vs_float32_policy(ref, ref32):
    """반정밀도 가중치가 정책을 얼마나 바꾸나: 학습 분포의 무작위 관측 5,000개에서 float32 정책과의 행동 차 · 목표 각 차(0.1° 안)."""
    rng = np.random.default_rng(11)
    obs = ref32.mean + ref32.std * rng.standard_normal((5000, ref32.n_obs)).astype(np.float32)
    da = np.abs(ref.act(obs) - ref32.act(obs))
    dq = np.degrees(float(ref32.spec["action_scale"]) * da)
    print(f"\n  무작위 관측: 행동 차 최대 {da.max():.2e} · 99% {np.quantile(da, 0.99):.2e}, 목표 각 차 최대 {dq.max():.4f}°")
    note(half_vs_f32_random_deg=dq.max())
    assert dq.max() < TOL_DEG


def _plant_spec():
    return json.loads((gen.POLICY / "policy.json").read_text(encoding="utf-8"))


def test_closed_loop_walks_on_cpu_plant(pol, ref32):
    """C++ 정책이 CPU 물리(cpu_walk.Plant)를 걷게 한다: 앞 0.2 m/s 명령 8초 — 넘어지지 않고 앞 속도 0.14~0.24 m/s(2초 뒤부터 평균).
    걷는 동안 주기마다 같은 관측(직전 행동은 C++의 것)을 float32 정책에도 넣어 행동 차 · 목표 각 차를 잰다(0.1° 안)."""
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
    scale = float(S["action_scale"])
    worst = 0.0
    for k in range(int(8.0 * hz)):
        s = plant.read()
        prev = pol.prev()
        a32 = ref32.act(ref32.observe(s["gyro"], s["gravity"], s["q"], s["qd"], cmd, g_cur, prev=prev))
        t = pol.step(s["gyro"], s["gravity"], s["q"], s["qd"], cmd, g_cur)
        worst = max(worst, float(np.abs(pol.prev() - a32).max()))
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
    print(f"\n  C++ 정책 + CPU 물리: 넘어짐 {fell}, 앞 속도 {vx:.3f} m/s; float32 정책과 행동 차 최대 {worst:.2e}, "
          f"목표 각 차 최대 {math.degrees(scale * worst):.4f}°")
    note(cpp_policy_vx=vx, cpp_policy_fell=fell, cpp_vs_f32_deg=math.degrees(scale * worst))
    assert not fell and 0.14 < vx < 0.24, (fell, vx)
    assert math.degrees(scale * worst) < TOL_DEG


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
