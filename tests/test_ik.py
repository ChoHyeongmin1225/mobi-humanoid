"""단계 2.1 E: 축 거리와 다리 역운동학(닫힌 식)."""
import math

import mujoco
import numpy as np
import pytest

from cad.params import load
from sim import ik
from sim.collision import build as bd


@pytest.fixture(scope="module")
def P():
    return load()


def test_axis_offsets_match_cad(P):
    cad = ik.offsets_from_cad(P)
    for k, v in cad.items():
        assert tuple(P.leg.axis_offsets[k]) == pytest.approx(tuple(v)), k


@pytest.mark.parametrize("side", ["l", "r"])
def test_ik_round_trip_and_mujoco(P, side):
    m = mujoco.MjModel.from_xml_path(str(bd.XML))
    d = mujoco.MjData(m)
    G = ik.geometry(P, side)
    names = [f"{side}_{j}" for j in ik.JOINTS]
    rng = np.random.default_rng(0)
    lims = [np.degrees(m.jnt_range[m.joint(n).id]) for n in names]
    for _ in range(300):
        q = np.array([rng.uniform(lo, hi) for lo, hi in lims])
        q[3] = rng.uniform(5, 115)
        f = ik.fk(G, q)
        assert np.allclose(ik.ik(G, f["A"], f["R_f"]), q, atol=1e-6)
        d.qpos[:] = m.qpos0
        for n, v in zip(names, q):
            d.qpos[m.jnt_qposadr[m.joint(n).id]] = math.radians(v)
        mujoco.mj_kinematics(m, d)
        b, fo = m.body("base_link").id, m.body(f"{side}_foot").id
        Rb = d.xmat[b].reshape(3, 3)
        assert np.allclose(Rb.T @ (d.xpos[fo] - d.xpos[b]) * 1000, f["A"], atol=1e-6)
        assert np.allclose(Rb.T @ d.xmat[fo].reshape(3, 3), f["R_f"], atol=1e-9)
