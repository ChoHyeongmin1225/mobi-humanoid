"""v2 CPU 물리(sim.v2.cpu_walk)의 관절 유격(play_deg) — 서보 뒤에 단 헐거운 관절.

끄면(기본) 모델과 걷기가 지금까지와 비트까지 같고, 켜면 다리 12관절에 헐거운 관절이 붙어 그 범위 안에서만 헛돌며, 엔코더 자리(유격 앞 · 뒤)에 따라 읽는 값이 다르다.
"""
import json
import math
from pathlib import Path

import mujoco
import numpy as np
import pytest

from sim.v2 import skeleton as sk

POLICY = Path(sk.HERE) / "policy"
pytestmark = pytest.mark.skipif(not (POLICY / "policy.json").exists() or not sk.CAD_JSON.exists(), reason="내보낸 정책이 없다(python -m sim.v2.export)")


def spec() -> dict:
    return json.loads((POLICY / "policy.json").read_text(encoding="utf-8"))


def test_off_is_the_old_model():
    """유격을 끄면 모델은 예전 그대로(skeleton + 발바닥 접촉점 + 바닥)이고, 0 · None · play_seen만 켠 것이 모두 같은 걷기를 낸다."""
    from sim.v2 import cpu_walk as cw
    S = spec()
    p = cw.Plant(S)
    Y = cw._profile_config(S)
    xml, _ = sk.model_xml(S["body"], Y)
    xml = cw._sole_points(xml, Y, S["body"], cw.SOLE_POINTS)
    xml = xml.replace("<worldbody>", "<worldbody>\n    " + cw.FLOOR.format(f=" ".join(str(x) for x in S["plant"]["floor_friction"])), 1)
    ref = mujoco.MjModel.from_xml_string(xml)
    m = p.m
    assert (m.nq, m.nv, m.nbody, m.njnt, m.ngeom) == (ref.nq, ref.nv, ref.nbody, ref.njnt, ref.ngeom)
    for f in ("body_mass", "body_inertia", "body_pos", "jnt_range", "jnt_solref", "dof_invweight0", "body_invweight0", "geom_size", "key_qpos"):
        assert np.array_equal(getattr(m, f), getattr(ref, f)), f
    assert p.substeps == 1 and m.opt.timestep == S["plant"]["physics_dt"] and len(p.play_ids) == 0
    kw = dict(command=(0.2, 0.0, 0.0), seconds=2.0, push=(0.0, 0.3), push_t=1.0, lag=4, load=0.9)
    a = cw.walk(POLICY, **kw)
    for extra in ({"play_deg": 0.0}, {"play_deg": None, "play_seen": True}, {"play_deg": 0.0, "play_all": True}):
        assert cw.walk(POLICY, **kw, **extra) == a, extra


def test_play_joints_are_added_with_the_right_range():
    """1° 유격: 다리 12관절마다 `<관절>_play`(같은 축, ±0.5°), 서 있는 자세 · 몸의 질량과 자리는 그대로, 헐거운 관절은 가운데(0)에서 시작한다."""
    from sim.v2.cpu_walk import PLAY_MASS, PLAY_SUBSTEPS, Plant
    S = spec()
    p0, p = Plant(S), Plant(S, play_deg=1.0)
    m, m0 = p.m, p0.m
    assert m.nq == m0.nq + 12 and m.nv == m0.nv + 12 and m.nbody == m0.nbody + 12
    for j in S["joints"]:
        jp = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{j}_play")
        if j not in S["action_joints"]:
            assert jp < 0, j                                                   # 팔 · 목은 기본으로 유격 없음
            continue
        j1, j0 = (mujoco.mj_name2id(x, mujoco.mjtObj.mjOBJ_JOINT, j) for x in (m, m0))
        assert np.allclose(m.jnt_range[jp], [-math.radians(0.5), math.radians(0.5)])
        assert np.array_equal(m.jnt_axis[jp], m0.jnt_axis[j0]) and m.jnt_limited[jp]
        assert p.d.qpos[m.jnt_qposadr[j1]] == p0.d.qpos[m0.jnt_qposadr[j0]] and p.d.qpos[m.jnt_qposadr[jp]] == 0.0
        assert m.dof_invweight0[m.jnt_dofadr[jp]] == m0.dof_invweight0[m0.jnt_dofadr[j0]]    # 구속의 무름 배율은 유격 없는 모델 그대로
    for b in range(m0.nbody):
        name = mujoco.mj_id2name(m0, mujoco.mjtObj.mjOBJ_BODY, b)
        b1 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)
        assert m.body_mass[b1] == m0.body_mass[b] and np.allclose(p.d.xipos[b1], p0.d.xipos[b], atol=1e-12), name
    assert m.body_mass.sum() == pytest.approx(m0.body_mass.sum() + 12 * PLAY_MASS)
    assert p.substeps == PLAY_SUBSTEPS and m.opt.timestep == pytest.approx(S["plant"]["physics_dt"] / PLAY_SUBSTEPS)
    assert Plant(S, play_deg=1.0, play_all=True).m.nq == m0.nq + 20


def test_stands_with_play_and_play_stays_in_range():
    """1° 유격(엔코더 앞 · 뒤)으로 5초 서 있는다 — 넘어지지 않고, 헐거운 관절은 ±0.5°를 거의 넘지 않는다(멈춤이 무르지 않다)."""
    from sim.v2.cpu_walk import walk
    for seen in (False, True):
        r = walk(POLICY, (0.0, 0.0, 0.0), seconds=5.0, settle=1.0, lag=4, load=0.9, play_deg=1.0, play_seen=seen, detail=True)
        assert not r["fell"] and r["tilt_max_deg"] < 3.0, (seen, r)
        assert r["detail"]["play_max_deg"] < 0.5 + 0.1, (seen, r["detail"])


def test_reading_depends_on_where_the_encoder_is():
    """엔코더가 유격 앞이면 읽는 각 = 서보 관절, 유격 뒤면 = 서보 관절 + 헐거운 관절 — 두 경우의 읽기가 다르다."""
    from sim.v2.cpu_walk import Plant
    S = spec()
    out = {}
    for seen in (False, True):
        p = Plant(S, play_deg=2.0, play_seen=seen)
        p.write(S["action_joints"], p.target[[S["joints"].index(j) for j in S["action_joints"]]] + 0.05)     # 다리를 살짝 움직여 헐거운 관절이 끝으로 가게
        for _ in range(60):
            p.step()
        s, (pq, pv) = p.read(), p.play()
        servo = p.d.qpos[p.qadr]
        assert np.abs(pq).max() > math.radians(0.5)                           # 헐거운 관절이 실제로 움직였다
        want = servo.copy()
        if seen:
            want[p.play_ids] += pq
        assert np.array_equal(s["q"], want), seen
        out[seen] = s["q"]
    assert np.abs(out[True] - out[False]).max() > 1e-3


def test_play_does_not_gain_energy():
    """중력 없이 공중에 띄우고 서보 토크 없이 헐거운 관절에만 속도를 주면 운동 에너지가 늘지 않는다(멈춤은 튕기지 않고, 감쇠만 있다)."""
    from sim.v2.cpu_walk import Plant
    p = Plant(spec(), play_deg=2.0)
    m, d = p.m, p.d
    m.opt.gravity[:] = 0.0
    m.opt.enableflags |= mujoco.mjtEnableBit.mjENBL_ENERGY
    d.qpos[2] = 1.0
    d.qvel[:] = 0.0
    d.qvel[p.play_dof] = np.random.default_rng(0).uniform(-3.0, 3.0, len(p.play_dof))
    mujoco.mj_forward(m, d)
    e0 = d.energy[1]
    E = []
    for _ in range(2000):
        mujoco.mj_step(m, d)
        E.append(d.energy[1])
    assert max(E) <= e0 * 1.001 and E[-1] < 0.5 * e0
    assert np.abs(d.qpos[p.play_qadr]).max() < math.radians(1.0 + 0.1)
