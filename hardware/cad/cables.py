"""단계 2.1 C: 가지별 서보 케이블 경로·길이(SPEC 3장 버스 가지, 8장 케이블).

경로(영점 자세, base 좌표)를 점으로 잇는다: 허브 포트 또는 서보 커넥터(옆면 케이블 홈) → 몸통 출구 → 관절마다 축 위
클립 점(아이들러 쪽 바깥 면) → 다음 서보 커넥터. 길이 =
    꺾은선 길이 × routing_factor  +  Σ(관절) clip_r × max(|범위 끝|)  +  Σ(관절) margin_per_joint
- clip_r × 각도: 케이블이 축에서 clip_r 떨어져 잡히면 관절이 돌 때 그만큼 감기거나 풀린다(감기는 쪽 = 큰 쪽).
  고관절 요·목 팬은 몸통 바닥·뚜껑 케이블 구멍(서보 몸체 바로 옆) ~ 축 거리.
- margin_per_joint(10): 사용자 규칙 '관절마다 범위 양 끝에서 필요한 길이에 10 mm를 더한다'.
동봉 케이블(180 mm, Robot Cable-X3P)로 되는 구간과 새로 만들 구간을 나눈다. 오른쪽은 왼쪽 거울.

    python -m cad.cables      # out/reports/stage21_cables.json, 표 출력
"""
from __future__ import annotations

import json
import math

import numpy as np

from cad import ROOT
from cad.params import load

OUT = ROOT / "out" / "reports" / "stage21_cables.json"


def _p(v):
    return np.asarray(v, float)


def connector(P, sv, toward):
    """서보 옆면 케이블 홈 두 곳 중 toward에 가까운 점(base 좌표)."""
    g = P.servo.geometry
    w = g.cable_window
    sw = P.servo.body[0]
    y = sum(w.y) / 2
    z = sum(w.z) / 2
    pts = [_p(sv.point((sx * sw / 2, y, z))) for sx in (-1, 1)]
    return min(pts, key=lambda q: np.linalg.norm(q - _p(toward)))


def clip_point(P, sv):
    """관절을 지나는 클립 점: 축 위, 아이들러 쪽 판 바깥(판 + clip_gap). 아이들러가 비어 있으면 혼 쪽 판 바깥."""
    g, fr, cb = P.servo.geometry, P.frame, P.cables
    if sv.idler_free:
        return _p(sv.point((0.0, 0.0, g.horn.face_z + fr.plate_xm + cb.clip_gap)))
    return _p(sv.point((0.0, 0.0, g.idler.face_z - fr.plate_xm - cb.clip_gap)))


def hub_port(P, branch: str = "neck"):
    """전원 허브(만능기판)에서 그 가지가 꽂히는 포트 자리(base, 짝 플러그 끝쯤 — 기판 부품 면에서 port_keepout의 절반 뒤).
    v0.16(SPEC v1.17): 포트 묶음이 왼쪽(+y)으로 치우쳐 있어(오른쪽 7열은 XIAO 소켓) 좌우 케이블 길이가 다르다 → 왼쪽 가지는
    '왼쪽 포트'와 '오른쪽 가지 포트를 거울로 옮긴 자리' 가운데 서보에서 먼 쪽(y가 작은 쪽)으로 계산해 좌우를 같은 길이로 자른다."""
    from cad.assemblies import robot as rb
    from cad.parts import torso
    hb = P.torso_parts.hub_board
    T = torso.layout(P, rb.frames(P))
    B = torso.board_frame(P, T)
    _, z = torso.hub_hole(P, T, 1, hb.port_rows.VDD)
    y, _ = torso.hub_hole(P, T, hb.ports[branch], 1)
    if branch.startswith("l_"):
        yr, _ = torso.hub_hole(P, T, hb.ports["r_" + branch[2:]], 1)
        y = min(y, -yr)
    return np.array([B["x0"] - hb.port_keepout / 2, y, z])


def routes(P=None):
    """왼쪽·가운데 가지의 구간 [{branch, name, pts, joints}] (base 좌표, 영점)."""
    from cad.assemblies import robot as rb
    P = P or load()
    M = rb.all_mounts(P)
    F = rb.frames(P)
    from cad.parts import torso
    cb = P.cables
    hub = hub_port(P, "neck")
    hub_arm, hub_hip, hub_shin = hub_port(P, "l_arm"), hub_port(P, "l_hip"), hub_port(P, "l_shin")
    T = torso.layout(P, F)
    floor = T["floor0"]
    xc = torso.cable_hole_x(P)
    yaw = M["l_hip_yaw"]
    exit_leg = _p((xc, F["hy"], floor))
    yaw_clip = _p((xc, F["hy"], F["S"] - P.frame.plate - cb.clip_gap))
    lid_hole = _p((xc, 0.0, T["lid1"]))
    out = []

    def seg(branch, name, pts, joints):
        out.append({"branch": branch, "name": name, "pts": [list(map(float, q)) for q in pts], "joints": joints})

    # 목: 허브 → 팬 → 틸트
    pan, tilt = M["neck_pan"], M["neck_tilt"]
    c_pan = connector(P, pan, hub)
    seg("neck", "허브 → 목 팬", [hub, c_pan], [])
    seg("neck", "목 팬 → 목 틸트", [connector(P, pan, lid_hole), lid_hole, clip_point(P, pan),
                                    connector(P, tilt, clip_point(P, pan))], ["neck_pan"])
    # 팔: 허브 → 어깨 피치 → 어깨 롤 → 팔꿈치
    sp, sr, el = M["l_shoulder_pitch"], M["l_shoulder_roll"], M["l_elbow"]
    seg("l_arm", "허브 → 어깨 피치", [hub_arm, connector(P, sp, hub_arm)], [])
    seg("l_arm", "어깨 피치 → 어깨 롤", [connector(P, sp, clip_point(P, sp)), clip_point(P, sp),
                                       connector(P, sr, clip_point(P, sp))], ["l_shoulder_pitch"])
    seg("l_arm", "어깨 롤 → 팔꿈치", [connector(P, sr, clip_point(P, sr)), clip_point(P, sr), clip_point(P, el),
                                     connector(P, el, clip_point(P, el))], ["l_shoulder_roll", "l_elbow"])
    # 고관절: 허브 → 요 → 롤 → 피치
    hr, hp = M["l_hip_roll"], M["l_hip_pitch"]
    seg("l_hip", "허브 → 고관절 요", [hub_hip, connector(P, yaw, hub_hip)], [])
    seg("l_hip", "고관절 요 → 롤", [connector(P, yaw, exit_leg), exit_leg, yaw_clip, clip_point(P, hr),
                                   connector(P, hr, clip_point(P, hr))], ["l_hip_yaw", "l_hip_roll"])
    seg("l_hip", "고관절 롤 → 피치", [connector(P, hr, connector(P, hp, hub)), connector(P, hp, connector(P, hr, hub))], [])
    # 정강이: 허브 → (요·롤·피치·무릎을 지나) 무릎 → 발목 피치 → 발목 롤
    kn, ap, ar = M["l_knee"], M["l_ankle_pitch"], M["l_ankle_roll"]
    seg("l_shin", "허브 → 무릎(정강이 가지 시작)",
        [hub_shin, exit_leg, yaw_clip, clip_point(P, hr), clip_point(P, hp), clip_point(P, kn),
         connector(P, kn, clip_point(P, kn))], ["l_hip_yaw", "l_hip_roll", "l_hip_pitch", "l_knee"])
    seg("l_shin", "무릎 → 발목 피치", [connector(P, kn, clip_point(P, ap)), clip_point(P, ap),
                                     connector(P, ap, clip_point(P, ap))], ["l_ankle_pitch"])
    seg("l_shin", "발목 피치 → 발목 롤", [connector(P, ap, connector(P, ar, hub)), connector(P, ar, connector(P, ap, hub))], [])
    return out


def lengths(P=None):
    from cad.parts import torso
    P = P or load()
    cb = P.cables
    rng = P.joint_ranges
    rows = []
    for r in routes(P):
        pts = [_p(q) for q in r["pts"]]
        poly = sum(float(np.linalg.norm(b - a)) for a, b in zip(pts, pts[1:]))
        wrap = 0.0
        for j in r["joints"]:
            lo, hi = rng[j]
            rj = -torso.cable_hole_x(P) if ("yaw" in j or j == "neck_pan") else cb.clip_r   # 바닥·뚜껑 구멍 ~ 축
            wrap += rj * math.radians(max(abs(lo), abs(hi)))
        need = poly * cb.routing_factor + wrap + cb.margin_per_joint * len(r["joints"])
        bundled = float(P.cables.bundled_mm)
        rows.append({**r, "poly": round(poly, 1), "wrap": round(wrap, 1), "need": round(need, 1),
                     "cable": "동봉 180" if need <= bundled else f"새로 만들기 {int(math.ceil(need / 10.0) * 10)}",
                     "make_mm": None if need <= bundled else int(math.ceil(need / 10.0) * 10)})
    return rows


def cut_length(P, r) -> float:
    """케이블 하나의 길이(mm): cables.cut_to_length면 필요한 길이를 cut_round 단위로 올린 값, 아니면 동봉 180(모자라면 새로 만든 길이)."""
    cb = P.cables
    if bool(cb.get("cut_to_length", False)):
        return float(math.ceil(r["need"] / cb.cut_round) * cb.cut_round)
    return float(r["make_mm"] or cb.bundled_mm)


def branch_mass(P=None) -> dict:
    """가지(neck, l_arm, l_hip, l_shin)별 서보 케이블 질량(g) = Σ 길이 × mass_per_m + 케이블마다 양 끝 커넥터(v0.16, 단계 5-1)."""
    P = P or load()
    cb = P.cables
    out = {}
    for r in lengths(P):
        g = cut_length(P, r) / 1000.0 * float(cb.mass_per_m) + 2 * float(cb.end_g)
        out[r["branch"]] = out.get(r["branch"], 0.0) + g
    return out


def run(P=None):
    P = P or load()
    rows = lengths(P)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")
    return rows


def draw(P=None, path=None):
    """가지별 케이블 경로(영점, 왼쪽 + 가운데)를 정면·옆에서 본 그림. 서보 몸체 윤곽과 관절 축 점을 같이 그린다."""
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    from cad import figures  # noqa: F401 — 한글 글꼴
    from cad.assemblies import robot as rb
    P = P or load()
    rows = lengths(P)
    path = path or ROOT / "docs" / "reports" / "stage21" / "cables.png"
    A = rb.assembly(P)
    servos = [p for p in A["parts"] if p.kind == "servo"]
    shells = [p for p in A["parts"] if p.printed and p.link == "base_link"]
    colors = {"neck": "#6250d6", "l_arm": "#eb6834", "l_hip": "#2a78d6", "l_shin": "#1baf7a"}
    names = {"neck": "목", "l_arm": "팔", "l_hip": "고관절", "l_shin": "정강이"}
    fig, axes = plt.subplots(1, 2, figsize=(13, 9))
    for ax, (u, v, title) in zip(axes, ((1, 2, "정면(로봇 앞에서, 왼쪽 가지)"), (0, 2, "옆(왼쪽에서, 오른쪽 = 앞)"))):
        for p in shells:
            for pr in p.add:
                lo, hi = pr.bounds()
                ax.add_patch(Rectangle((lo[u], lo[v]), hi[u] - lo[u], hi[v] - lo[v], fc="none", ec="#d4d3cd", lw=0.4))
        for p in servos:
            lo = np.min([pr.bounds()[0] for pr in p.add], axis=0)
            hi = np.max([pr.bounds()[1] for pr in p.add], axis=0)
            if u == 1 and lo[1] < -1 and hi[1] < 0:        # 정면은 왼쪽(+y)과 가운데만
                continue
            ax.add_patch(Rectangle((lo[u], lo[v]), hi[u] - lo[u], hi[v] - lo[v], fc="#e8e7e2", ec="#a3a29c", lw=0.6))
        for r in rows:
            q = np.array(r["pts"])
            c = colors[r["branch"]]
            ax.plot(q[:, u], q[:, v], "-", color=c, lw=1.8)
            ax.plot(q[:, u], q[:, v], "o", color=c, ms=3)
        ax.set_aspect("equal")
        ax.set_title(title, fontsize=11)
        ax.tick_params(labelsize=8)
        ax.set_xlabel("mm", fontsize=8)
        for s in ax.spines.values():
            s.set_visible(False)
    handles = [plt.Line2D([], [], color=c, lw=2, label=names[k]) for k, c in colors.items()]
    fig.legend(handles=handles, loc="lower center", ncol=4, frameon=False, fontsize=10)
    fig.suptitle("서보 케이블 경로(영점): 허브 → 몸통 구멍 → 관절 축 클립 점 → 서보 커넥터. 오른쪽은 거울", fontsize=12)
    fig.tight_layout(rect=(0, 0.04, 1, 0.96))
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


if __name__ == "__main__":
    print(draw())
    for r in run():
        print(f"{r['branch']:7s} {r['name']:28s} 관절 {','.join(r['joints']) or '-':45s} 선 {r['poly']:6.1f} 감김 {r['wrap']:5.1f} → {r['need']:6.1f} mm  {r['cable']}")
