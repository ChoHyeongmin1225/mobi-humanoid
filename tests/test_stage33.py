"""단계 3.3 테스트: SPEC v1.4 params, 기구 정지턱(범위 + 5°, 출력물끼리), R3(무릎 XC430-W240), 앞뒤 무게중심 추정,
벤치(연속 한도 C·판단 한 줄·무릎 받침)."""
import math

import mujoco
import numpy as np
import pytest

from cad.params import load
from sim.stage3 import model as md


@pytest.fixture(scope="module")
def P():
    return load()


def test_spec_v14_values(P):
    """SPEC v1.4: 서기 무릎 20°, 발끝 올림 43°(−48° 접촉 = 정지턱), 요 차 24, 1호기 서보 배치. 질량 상한(v1.4 2,550)은
    단계 3.4 A 사용자 답으로 바뀌어 tests/test_stage34.py가 본다."""
    assert P.stance.stand_knee_deg == 20
    assert P.joint_ranges.l_ankle_pitch[0] == -43 and P.joint_ranges.r_ankle_pitch[0] == -43
    assert P.self_collision.yaw_diff_max == 24
    assert P.actuation.hip_roll == "XM430-W350-T" and P.actuation.knee == "XC430-W240-T"          # v1.9 1호기 R3
    assert tuple(P.actuation.knee_candidates) == ("XL430-W250-T", "XM430-W210-T", "XM430-W350-T")
    from sim.stage3.scenarios import stand_pose
    st = stand_pose(P)
    lean = P.stance.get("stand_lean_deg", 0.0)                # v0.18 굴림 발판: 발목만 더 숙인다(고관절 −10°·무릎 20°는 그대로 — 스스로 정한 것 115)
    assert st["l_knee"] == 20 and st["l_hip_pitch"] == -10 and st["l_ankle_pitch"] == -10 - lean
    g = stand_pose(P, 50)                                     # 걸음새의 기본 자세(무릎 50°)도 같다 — 걷기 전에 놓고 가라앉는 자세
    assert g["l_hip_pitch"] == -25 and g["l_ankle_pitch"] == -25 - lean


def test_xc430_r3(P):
    """R3 = R0 + 무릎 XC430-W240: 연속 한도 0.35(11.1 V 환산 스톨 1.76의 20%), 서보 값 $1,336.56, 질량 +15.6 g."""
    from sim.stage3.gate31 import servo_cost
    from sim.stage3.servo import cont_limit, option_kinds
    assert cont_limit(P, "XC430") == pytest.approx(0.2 * 1.9 * 11.1 / 12.0)
    assert cont_limit(P, "XL430") == pytest.approx(0.28)
    k = option_kinds(P, "R3", list(P.joints))
    assert {j for j, v in k.items() if v == "XC430"} == {"l_knee", "r_knee"}
    assert {j for j, v in k.items() if v == "XM430"} == {"l_hip_roll", "r_hip_roll"}
    assert servo_cost(P, k) == pytest.approx(1336.56)
    kg = {v: mujoco.MjModel.from_xml_path(str(md.OUT / f"robot_stage3_{v}.xml")).body_subtreemass[1] for v in ("xmr", "xmc")}
    assert kg["xmc"] - kg["xmr"] == pytest.approx(2 * (65.0 - 57.2) / 1000, abs=1e-6)


@pytest.mark.slow
def test_stops_at_range_plus_5(P):
    """2.1 답 3: 관절마다 범위 끝 + 5°에서 처음 닿고 출력물끼리(서보·혼 아님). 어깨 피치는 보고서(자리 결정 대기).
    무릎 + 쪽은 고관절을 편 채로는 범위 안 105°에서 발목 묶음이 롤 서보에 닿아(감시가 막음) 고관절 피치 −45°에서 본다."""
    from sim.scripts import gen_mjcf2, sweep2
    from cad.assemblies import robot as rb
    A = rb.assembly(P)
    printed = {p.name for p in A["parts"] if p.printed}
    m = mujoco.MjModel.from_xml_string(gen_mjcf2.build_xml(P))
    names = [m.joint(i).name for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE]
    joints = [j for j in names if "shoulder_pitch" not in j and not j.endswith("_knee")]
    rows = sweep2.sweep(m, joints=joints, step=0.5, margin=8.0, only=("same", "torso"))
    rows += sweep2.sweep(m, joints=["l_knee", "r_knee"], base={"l_hip_pitch": -45.0, "r_hip_pitch": -45.0}, step=0.5,
                         margin=8.0, only=("same", "torso"))
    bad = []
    for r in rows:
        if r["dir"] == "-" and r["joint"].endswith("_knee") and r["end"] == 0:
            continue                                               # 무릎 펴는 쪽은 아래에서 따로
        beyond = None if r["hit"] is None else abs(r["hit"] - r["end"])
        pla = all(a in printed and b in printed for _, _, a, b in r["pairs"])
        if beyond is None or not (4.5 - 1e-6 <= beyond <= 5.5 + 1e-6) or not pla:     # 0.5° 간격이라 첫 닿음은 (5.0, 5.5]
            bad.append((r["joint"], r["dir"], beyond, r["pairs"][:2]))
    assert not bad, bad
    d = mujoco.MjData(m)
    for side in ("l", "r"):                                        # 무릎 펴는 쪽 −5°(정강이 받침 → 허벅지 가로대)
        sweep2.set_pose(m, d, {f"{side}_knee": -4.5})
        assert not {p for p in sweep2.contacts(m, d) if sweep2.classify(p) == "same"}
        sweep2.set_pose(m, d, {f"{side}_knee": -5.0})
        hit = {p for p in sweep2.contacts(m, d) if sweep2.classify(p) == "same"}
        assert hit and all(a in printed and b in printed for _, _, a, b in hit)


def test_stop_boxes_thick_enough(P):
    """정지턱 상자 면 두께 2.4 이상(2.1 답 3). 판 위에 얹은 얇은 채움·받침(1 mm 미만 — 고관절 롤 홈 채움, 무릎 받침)은 닿는 면
    (두 번째로 작은 변)만 본다. 2.4보다 얇은 상자는 그 얇은 쪽 면이 같은 부품의 다른 상자(판·정지턱)에 80% 넘게 붙어 있고
    붙은 상자와 합친 두께가 2.4 이상이어야 한다(판에 덧댄 것·판 옆면 이음 — 홀로 선 얇은 벽은 안 된다). 둥근 모서리 원기둥은 뺀다."""
    from cad.assemblies import robot as rb
    from cad.parts.stops import stop_prims
    A = rb.assembly(P)
    parts = {p.name: p for p in A["parts"]}
    n = 12                                                          # 면 위 표본 격자
    for name in P.stops:
        part = parts[name]
        extra = stop_prims(P, name)
        first = len(part.add) - len(extra)
        for i, q in enumerate(extra):
            if q.kind != "box":
                continue
            lo, hi = (np.array(v) for v in q.bounds())
            size = hi - lo
            order = np.argsort(size)
            if size[order[0]] < 1.0:
                assert size[order[1]] >= 2.4 - 1e-6 or size[order[0]] <= 0.35, (name, i, lo, hi)
                continue
            if size[order[0]] >= 2.4 - 1e-6:
                continue
            k = int(order[0])
            uv = [t for t in range(3) if t != k]
            others = [o for j, o in enumerate(part.add) if j != first + i and o.kind == "box"]
            covered, thick = 0, []
            for a in range(n):
                for b in range(n):
                    pt = lo.copy()
                    pt[uv[0]] = lo[uv[0]] + (a + 0.5) / n * size[uv[0]]
                    pt[uv[1]] = lo[uv[1]] + (b + 0.5) / n * size[uv[1]]
                    hit = None
                    for side, face in ((-1, lo[k]), (1, hi[k])):
                        probe = pt.copy()
                        probe[k] = face + side * 0.1
                        for o in others:
                            olo, ohi = (np.array(v) for v in o.bounds())
                            if np.all(probe >= olo - 1e-6) and np.all(probe <= ohi + 1e-6):
                                hit = max(ohi[k], hi[k]) - min(olo[k], lo[k])
                                break
                        if hit is not None:
                            break
                    if hit is not None:
                        covered += 1
                        thick.append(hit)
            assert covered >= 0.8 * n * n and min(thick) >= 2.4 - 1e-6, (name, i, lo, hi, covered / (n * n))


def test_comx_estimator_moves_plan_against_error(P):
    """앞뒤 무게중심 추정: 실제 무게중심이 모델보다 4 mm 뒤면 오차 없을 때보다 계획을 3 mm 넘게 앞(+)으로 옮기고, 추정을 끈 때보다 서기 무릎 RMS가
    줄어든다. v0.10(덮개 없음·머리 1 mm 뒤·몸통 뒤 +2 mm)부터 이름값 서기 무게중심이 목표(0 mm)보다 약 2.8 mm 앞이라 오차가 없어도 추정이 계획을
    뒤로 옮긴다(b ≈ −2.8). 그래서 줄어드는 양(0.029 N·m)이 아니라 오차에 대한 반응(b 차)을 본다(전에는 0.03 N·m 넘게 줄어야 했다)."""
    from sim.stage3 import gate31 as g31
    from sim.stage3 import scenarios as sc
    from sim.stage3.gate import _Override, judge
    opt = g31.resolve(P, "R0")
    kw = {"volts": 10.2, "kinds": opt["kinds"], "gear": None}
    out, b = {}, {}
    for err, on in ((-4.0, False), (-4.0, True), (0.0, True)):
        with _Override(P.stage3.com_x_est, {"enabled": on, "stand_imu": True}):   # 끔도 IMU 발목 보정(추정만 다르게)
            sim, ok = sc.stand(P, opt["variant"], rand={"com_mm": np.array([err, 0.0, 0.0])}, sim_kw=kw)
        st, _ = judge(P, sim)
        out[(err, on)] = max(v["rms"] for j, v in st.items() if j.endswith("knee"))
        b[(err, on)] = float(sim._cx.b) * 1000 if on else 0.0
        assert ok
    assert out[(-4.0, True)] < out[(-4.0, False)]
    assert b[(-4.0, True)] - b[(0.0, True)] > 3.0


def test_heat_cont_c_and_rate():
    """연속 한도 C = 실온 25 °C에서 정상 온도 60 °C인 토크(상승 ∝ 토크²), 기울기는 °C/분."""
    from bench.heat import cont_c, rate_per_min
    assert cont_c(tinf=65.0, ambient=25.0, rms=0.30) == pytest.approx(0.30 * math.sqrt(35.0 / 40.0))
    assert cont_c(tinf=50.0, ambient=20.0, rms=0.30) == pytest.approx(0.30 * math.sqrt(35.0 / 30.0))
    ts = [float(t) for t in range(0, 400)]
    assert rate_per_min(ts, [25 + 0.005 * t for t in ts], 180.0) == pytest.approx(0.3)


def test_knee_decision_line(tmp_path, monkeypatch):
    """사용자 답 1의 판단 한 줄: C에 따라 게이트 걸음새 / 무릎 낮춘 걸음새 / 온도 감시 / 무릎 교체."""
    from bench import analyze, heat
    ref = {"judge": {"gate_gait_nm": 0.33, "low_gait_nm": 0.32, "stand_nm": 0.20, "walk_share": 0.2, "ambient_ref_c": 25.0,
                     "ambient_hot_c": 30.0, "max_temp_c": 60.0, "walk_minutes_min": 10.0}}
    monkeypatch.setattr(heat, "sim_ref", lambda: ref)

    def item(C, tau=600.0):
        rms, amb = 0.30, 25.0
        tinf = amb + 35.0 * (rms / C) ** 2                          # C에서 정상 60 °C가 되는 상승
        return ("f.json", {"duty": 1.0, "cont_c_nm": C, "fit_tau_s": tau, "fit_tinf_c": tinf, "ambient_c": amb, "rms_nm": rms})
    assert "게이트 걸음새" in analyze.knee_decision([item(0.34)], "xl430")
    assert "무릎 낮춘 걸음새" in analyze.knee_decision([item(0.325)], "xl430")
    assert "온도 감시" in analyze.knee_decision([item(0.30, tau=2400.0)], "xl430")
    assert "바꾼다" in analyze.knee_decision([item(0.20, tau=200.0)], "xl430")


def test_bench_holder(P):
    """벤치 무릎 받침: 정강이 무릎 상자와 같은 판 두께, 손잡이, 혼 쪽(+z) 비움, 서포트 없는 방향."""
    from cad.bench_holder import holder
    h = holder(P)
    assert h.print_up == "+z" and len(h.add) == 4
    sw, _, sd = P.servo.body
    side = h.add[0]
    assert side.size[0] == pytest.approx(P.frame.plate)
    assert max(pr.bounds()[1][2] for pr in h.add) <= sd / 2 + 1e-9         # 혼 면(+z) 위로 나오지 않는다
