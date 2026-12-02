"""단계 3.7 테스트(SPEC v1.12~v1.16): 관절 범위(무릎 0~103, 고관절 피치 뒤 25, 발목 발끝 내림 40), 다시 푼 정지턱(정지 각·서보 틈·서보 토크 응력 비),
어깨 롤 안쪽 선반(선반이 먼저·날개는 뒤, 끝면 기울임, 정면 두께 5 이하), 발 ↔ 고관절 롤 서보 거리, 판정 모델(선반 = 접촉, 날개 = 힘줄),
응력 계산 규칙(붙은 면 합성), 두 다리 사이 막이(롤 서보끼리보다 출력물이 먼저), docs/DECISIONS.md '스스로 정한 것' 표가 비어 있지 않음."""
import math
import re

import numpy as np
import pytest

from cad import ROOT
from cad.params import load


@pytest.fixture(scope="module")
def P():
    return load()


@pytest.fixture(scope="module")
def R(P):
    from sim.scripts import stops34 as S
    return S.check(P, knee_scan=False)


def _row(R, joint, d, label=None):
    return next(r for r in R["rows"] if r["joint"] == joint and r["dir"] == d and r.get("label") == label)


def test_ranges_v015(P):
    """v0.12 무릎 0~103(SPEC v1.12), v0.15 스스로 정한 범위: 고관절 피치 뒤 25(정지턱 30), 발목 발끝 내림 40(정지턱 45). 좌우 같다."""
    jr = P.joint_ranges
    assert tuple(jr.l_knee) == tuple(jr.r_knee) == tuple(P.leg.knee_range) == (0, 103)
    assert tuple(jr.l_hip_pitch) == tuple(jr.r_hip_pitch) == (-90, 25)
    assert tuple(jr.l_ankle_pitch) == tuple(jr.r_ankle_pitch) == (-43, 40)
    g = P.stage21_poses.gait_grid
    assert g.hip_pitch[1] <= jr.l_hip_pitch[1]                      # 보행 격자가 범위 안
    assert P.stage21_poses.hip_swing_b.l_hip_pitch <= jr.l_hip_pitch[1]


def test_stops_pass_at_servo_torque(P, R):
    """정지턱마다 범위 + 4.5~5.5°(날개는 선반 뒤), 출력물끼리, 서보 틈 1.0 이상, 서보 토크에서 응력 비 1 이하·처짐 < 서보 틈."""
    from sim.scripts import stops34 as S
    bad = [(r["joint"], r["dir"], r.get("label"), r["stop"]) for r in R["rows"] if not S.passes(P, r)[0]]
    assert not bad, bad


def test_new_stop_angles(P, R):
    """다시 푼 정지 각: 고관절 피치 +30, 발목 발끝 내림 +45, 발끝 듦 −47.5(SPEC v1.14), 무릎 +108. 원래 닿던 발–정강이(−47.7°)는 뒤로 밀렸다."""
    assert _row(R, "l_hip_pitch", "+")["stop"] == pytest.approx(30.0, abs=0.1)
    assert _row(R, "l_ankle_pitch", "+")["stop"] == pytest.approx(45.0, abs=0.1)
    assert _row(R, "l_knee", "+")["stop"] == pytest.approx(108.0, abs=0.1)
    dorsi = _row(R, "l_ankle_pitch", "-")
    assert dorsi["stop"] == pytest.approx(float(P.leg.ankle_dorsi_stop), abs=0.05)
    assert all("l_foot" not in a and "l_foot" not in b for a, b in dorsi["pairs"])      # 새 정지턱(발목 묶음 ↔ 정강이 옆판)이 먼저


def test_shelf_first_then_wing(P, R):
    """어깨 롤 안쪽(SPEC v1.15): 팔을 내린 자세는 몸통 옆 선반이 먼저(범위 + 4.5~5.5°), 팔을 든 자세는 어깨판 날개(서보 틈 1.0 이상).
    선반 처짐 각 + 여유 ≤ 날개 − 선반, 서보 토크에서 선반 끝 위아래 처짐 < 어깨 피치 서보 밑 틈."""
    sh, wg = _row(R, "l_shoulder_roll", "-", "shelf"), _row(R, "l_shoulder_roll", "-", "wing")
    assert any("shoulder_shelf" in a or "shoulder_shelf" in b for a, b in sh["pairs"])
    assert all("shoulder_shelf" not in a and "shoulder_shelf" not in b for a, b in wg["pairs"])
    assert 4.5 <= sh["beyond"] <= 5.5 and wg["servo_gap"][0] >= P.stop_check.servo_gap_min
    f = sh["forces"][0]
    dy = max(q["deflect_mm"] for q in f["rows"])
    ang = math.degrees(dy / f["lever_mm"])
    assert abs(wg["stop"]) - abs(sh["stop"]) >= ang + float(P.shoulder_shelf.wing_margin_deg)
    vd = [q for q in f["rows"] if "vert_gap_mm" in q]
    assert vd and all(q["vert_deflect_mm"] < q["vert_gap_mm"] for q in vd)


def test_shelf_vertical_force_bound(P, R):
    """끝면을 기울이면 위아래 힘 한계가 μ 최대 × N에서 max(sin β, μ cos β − sin β) × N으로 준다(β = atan(μ 최대 ÷ 2) 근처에서 가장 작다)."""
    sh = _row(R, "l_shoulder_roll", "-", "shelf")
    q = next(q for q in sh["forces"][0]["rows"] if "v_over_n" in q)
    mu = max(float(x) for x in P.shoulder_shelf.mu)
    b = math.radians(float(P.shoulder_shelf.end_bevel.deg))
    assert q["v_over_n"] == pytest.approx(max(math.sin(b), mu * math.cos(b) - math.sin(b)), abs=1e-3)
    assert q["v_over_n"] < mu / 2 + 0.01


def test_shelf_parts(P):
    """선반은 따로 출력하는 평판 두 장(몸통 링크, 윗면을 베드에). 몸통 밖으로 나온 곳은 두께 5 이하(SPEC v1.15), 끝면은 기울어 아래 모서리가 더 나온다.
    혀는 고관절 요 서보 아이들러 마개(도는 부품) 위를 덮지 않는다."""
    from cad.assemblies import robot as rb
    from cad.parts.torso import layout
    A = rb.assembly(P)
    parts = {p.name: p for p in A["parts"]}
    hw = layout(P, A["frames"])["hw"]
    tmax = float(P.arm.shoulder_roll_inner_stop.front_thickness_max)
    for side, s in (("l", 1.0), ("r", -1.0)):
        p = parts[f"{side}_shoulder_shelf"]
        assert p.link == "base_link" and p.printed and p.print_up == "-z"
        for q in p.add:
            lo, hi = q.bounds()
            if min(abs(lo[1]), abs(hi[1])) >= hw - 1e-6:               # 몸통 밖
                assert hi[2] - lo[2] <= tmax + 1e-9
    left = parts["l_shoulder_shelf"]
    y_box = max(q.bounds()[1][1] for q in left.add)
    assert left.solid.bounding_box().max.Y > y_box + 0.3              # 기울인 끝면의 아래 모서리
    cap = parts["l_hip_yaw_idler"].add[1].bounds()                    # 마개
    for q in left.add:
        lo, hi = q.bounds()
        over = all(lo[k] < cap[1][k] and hi[k] > cap[0][k] for k in (0, 1))
        assert not (over and lo[2] < cap[1][2] + 0.3)


def test_foot_stays_off_roll_servo_at_ankle_stop(P):
    """발목 발끝 내림 정지턱(45°)까지: 출력물끼리 겹치지 않는 다리 자세에서 발판·패드가 고관절 롤 서보에서 1 mm 넘게 떨어진다
    (v0.14 범위 60°에서는 내림 48° 넘는 자세에서 뒤꿈치가 롤 서보 바닥에 닿았다 — 가드 바닥판 대신 범위를 줄임)."""
    import mujoco
    from sim.scripts import stops34 as S
    M = S.Model(P)
    m, d = M.m, M.d
    rs = m.geom("l_hip_roll_servo__0").id
    foot = [g for g in M.geoms if M.body(g) == "l_foot"]
    leg_p = [g for g in M.geoms if M.body(g) in ("l_thigh", "l_shin", "l_ankle_link", "l_foot") and M.kind(g) not in ("servo", "horn")]
    rl_p = [g for g in M.geoms if M.body(g) == "l_hip_roll_link" and M.kind(g) not in ("servo", "horn")]
    ft = np.zeros(6)
    stop = float(P.joint_ranges.l_ankle_pitch[1]) + float(P.stage2_checks.stop_margin)
    worst = 99.0
    for hp in np.arange(-95.0, 30.01, 5.0):
        for kn in np.arange(60.0, 108.01, 4.0):
            for ar in (-35.0, 0.0, 35.0):
                M.pose({"l_hip_pitch": float(hp), "l_knee": float(kn), "l_ankle_pitch": stop, "l_ankle_roll": ar})
                near = [g for g in foot if np.linalg.norm(d.geom_xpos[g] - d.geom_xpos[rs]) - m.geom_rbound[g] - m.geom_rbound[rs] < 0.004]
                if not near:
                    continue
                if any(mujoco.mj_geomDistance(m, d, a, b, 0.0005, ft) < -0.00015 for a in leg_p for b in rl_p
                       if np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[b]) - m.geom_rbound[a] - m.geom_rbound[b] < 0.0):
                    continue                                          # 출력물끼리 겹침 — 들어갈 수 없는 자세
                worst = min([worst] + [mujoco.mj_geomDistance(m, d, g, rs, 0.004, ft) * 1000.0 for g in near])
    assert worst > 1.0, worst


def test_legs_meet_on_prints_before_roll_servos(P):
    """두 다리가 벌어진 채(고관절 롤 바깥) 발끝이 바깥으로 돌 때(요): 두 다리 고관절 묶음이 처음 닿는 자세에서 닿는 것은 출력물끼리이고,
    좌·우 롤 서보끼리 3 mm·서보 ↔ 반대쪽 출력물 1 mm 넘게 떨어져 있다(v0.15 4차 '두 다리 사이 막이' — 3차 모양은 롤 37° 넘으면 서보가 먼저 닿았다)."""
    import mujoco
    from sim.scripts import stops34 as S
    assert len(P.hip_roll_guard.l_hip_roll_link_top) == 2
    M = S.Model(P)
    m, d = M.m, M.d
    names = [m.geom(g).name or "" for g in range(m.ngeom)]
    pre = ("hip_yaw_link", "hip_roll_link", "hip_roll_servo", "hip_roll_horn", "hip_roll_idler", "hip_pitch_servo")
    lg = [g for g in range(m.ngeom) if names[g].startswith(tuple("l_" + x for x in pre))]
    rg = [g for g in range(m.ngeom) if names[g].startswith(tuple("r_" + x for x in pre))]
    servo = lambda g: names[g].rsplit("__", 1)[0].endswith(("_servo", "_horn", "_idler"))
    ft = np.zeros(6)

    def dists(yl, yr, rl, rr):
        M.pose({"l_hip_yaw": yl, "r_hip_yaw": -yr, "l_hip_roll": rl, "r_hip_roll": -rr})
        best, ss, sp = (9e9, None), 9e9, 9e9
        for a in lg:
            for b in rg:
                if np.linalg.norm(d.geom_xpos[a] - d.geom_xpos[b]) - m.geom_rbound[a] - m.geom_rbound[b] > 0.02:
                    continue
                x = mujoco.mj_geomDistance(m, d, a, b, 0.02, ft) * 1000.0
                if x < best[0]:
                    best = (x, (a, b))
                if servo(a) and servo(b):
                    ss = min(ss, x)
                if servo(a) or servo(b):
                    sp = min(sp, x)
        return best, ss, sp

    for yl, rl, rr in ((18.6, 27.0, 21.0), (25.0, 38.0, 25.0), (12.0, 49.85, 49.85)):
        lo, hi = 0.0, 35.0
        assert dists(yl, lo, rl, rr)[0][0] > 0 and dists(yl, hi, rl, rr)[0][0] < 0
        for _ in range(12):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if dists(yl, mid, rl, rr)[0][0] > 0 else (lo, mid)
        (x, (a, b)), ss, sp = dists(yl, hi, rl, rr)
        assert not servo(a) and not servo(b), (yl, rl, rr, names[a], names[b])
        assert ss > 3.0 and sp > 1.0, (yl, rl, rr, ss, sp)


def test_judge_model_shelf_is_contact(P):
    """판정 모델: 어깨 선반은 정지턱 역할 접촉(우선순위 1, 가장 단단한 시간 상수), 어깨 롤 안쪽 힘줄은 날개 각. 선반 이름의 힘줄은 없다."""
    import mujoco
    from sim.stage3 import judge as J
    table = J.stop_table(P)
    sh, wg = table[J.SHELF_KEY], table["l_shoulder_roll:lo"]
    assert sh["contact"] and sh["label"] == "shelf" and wg["label"] == "wing" and abs(wg["stop_deg"]) > abs(sh["stop_deg"])
    info = {}
    txt = J.build_xml(P, ROOT / "software" / "sim" / "mjcf" / "robot_stage3_xmc.xml", "judge", table, info=info)
    m = mujoco.MjModel.from_xml_string(txt)
    names = [m.tendon(i).name for i in range(m.ntendon)]
    assert not any("shoulder_shelf" in n for n in names)
    assert any(n.endswith("__l_shoulder_roll__lo") for n in names) and any(n.endswith("__r_shoulder_roll__hi") for n in names)
    assert len(info["shelf_tc"]) == 2 * len(P.shoulder_shelf.plate)
    assert all(v["tc_s"] == pytest.approx(J.tc_min(P)) for v in info["shelf_tc"].values())
    for nm in info["shelf_tc"]:
        assert int(m.geom_priority[m.geom(nm).id]) == 1


def test_attach_composite_merges_coplanar_faces():
    """같은 평면에 붙은 면 둘 이상은 한 단면으로(넓이 합, 도심, 극 2차 모멘트). 하나뿐이거나 평면이 다르면 합치지 않는다(3.4 계산 그대로)."""
    from sim.scripts import stops34 as S

    def face(lo, hi, kax):
        lo, hi = np.array(lo, float), np.array(hi, float)
        dims = [float(hi[t] - lo[t]) for t in range(3) if t != kax]
        return (dims[0] * dims[1], kax, (lo + hi) / 2, dims, lo, hi)
    a = face((0, 0, 0), (10, 0.2, 3), 1)
    b = face((10, 0, 0), (13, 0.2, 20), 1)
    c = S._composite([a, b], 1, 0.1, 0.6)
    assert c["n"] == 2 and c["A"] == pytest.approx(10 * 3 + 3 * 20)
    assert c["Jp"] == pytest.approx(c["I0"] + c["I1"]) and c["Jp"] > 3 * 20 ** 3 / 12
    assert S._composite([a], 1, 0.1, 0.6) is None
    assert S._composite([a, face((10, 5, 0), (13, 5.2, 20), 1)], 1, 0.1, 0.6) is None


def test_self_decisions_are_written():
    """SPEC v1.16 11장: 스스로 정한 것은 정할 때마다 docs/DECISIONS.md 표에 적는다 — 표가 비어 있으면 안 된다(2026-11-13 빈 표를 내보낸 일).
    줄마다 번호·문제·고른 안·버린 안·까닭·되돌리는 방법 여섯 칸이 채워져 있다."""
    t = (ROOT / "docs" / "DECISIONS.md").read_text(encoding="utf-8")
    m = re.search(r"^### 스스로 정한 것\(2026-11-13.*?$(.*?)(?=^## )", t, re.S | re.M)
    assert m, "표를 찾지 못함"
    rows = [ln for ln in m.group(1).splitlines() if re.match(r"^\| \d+ \|", ln)]
    assert len(rows) >= 16
    for ln in rows:
        cells = [c.strip() for c in ln.strip().strip("|").split("|")]
        assert len(cells) == 6 and all(cells), ln[:60]
    nums = [int(re.match(r"^\| (\d+) \|", ln).group(1)) for ln in rows]
    assert nums == list(range(1, len(nums) + 1))
