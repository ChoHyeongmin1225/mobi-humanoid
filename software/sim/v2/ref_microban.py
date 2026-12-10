"""잣대(yardstick): 공개된 microban 모델에서 링크 질량·무게중심·관성과 관절 자리를 잰다.

    python -m sim.v2.ref_microban          # vendor/reference/microban → out/v2/ref_microban.json

microban(https://github.com/Rhoban/microban, 하드웨어 CC BY-NC-SA 4.0 · 코드 GPL v3)의 파일은 저장소에 넣지 않는다.
받아 둔 사본(vendor/reference/microban, 커밋 d0a128d)을 읽어 숫자만 out/에 적고(커밋하지 않음), skeleton이 그 숫자로 같은 질량 분포의
상자 모델을 만든다. 관절 이름과 축은 Mobi 규칙(x 앞 · y 왼쪽 · z 위, 좌우 같은 축의 오른손 법칙)으로 바꾼다.
"""
from __future__ import annotations

import json
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
SRC = ROOT / "vendor" / "reference" / "microban" / "src" / "model" / "mjcf" / "robot.xml"
OUT = ROOT / "out" / "v2" / "ref_microban.json"

# 그쪽 관절 이름 → Mobi 관절 이름, 그 관절에 매달린 링크의 Mobi 이름
LEG = (("hip_yaw", "hip_yaw_link"), ("hip_roll", "hip_roll_link"), ("hip_pitch", "thigh"), ("knee", "shin"), ("ankle_pitch", "ankle_link"), ("ankle_roll", "foot"))
ARM = (("shoulder_pitch", "shoulder"), ("shoulder_roll", "upper_arm"), ("elbow", "forearm"))


def measure(src: Path = SRC) -> dict:
    m = mujoco.MjModel.from_xml_path(str(src))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
    names = {}
    for side, s in (("left", "l"), ("right", "r")):
        for j, link in LEG + ARM:
            names[f"{side}_{j}"] = (f"{s}_{j}", f"{s}_{link}")
    names["head"] = ("neck_pan", "head")
    base = int(m.body_rootid[1])
    links = [{"name": "trunk", "parent": None, "body": base}]
    for theirs, (joint, link) in names.items():
        j = jid(theirs)
        b = int(m.jnt_bodyid[j])
        ax = d.xaxis[j]
        k = int(np.argmax(np.abs(ax)))
        assert abs(abs(ax[k]) - 1.0) < 1e-6, (theirs, ax)       # 영점 자세에서 축이 세계 축과 나란하다
        sgn = float(np.sign(ax[k]))
        lo, hi = (float(v) for v in m.jnt_range[j])
        rng = (lo, hi) if sgn > 0 else (-hi, -lo)
        links.append({"name": link, "body": b, "joint": joint, "axis": k, "anchor": d.xanchor[j].tolist(), "range": list(rng), "theirs": theirs, "sign": sgn})
    by_body = {l["body"]: l["name"] for l in links}
    for l in links:
        b = l["body"]
        if l["name"] != "trunk":
            l["parent"] = by_body[int(m.body_parentid[b])]
        R = d.ximat[b].reshape(3, 3)
        l["mass"] = float(m.body_mass[b])
        l["com"] = d.xipos[b].tolist()
        l["inertia"] = (R @ np.diag(m.body_inertia[b]) @ R.T).tolist()
        # 충돌 형상(그룹 3)의 세계 축 상자 — 발판 크기와 몸 겉 크기를 아는 데 쓴다
        lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
        for g in range(m.ngeom):
            if m.geom_bodyid[g] != b or m.geom_group[g] != 3:
                continue
            c, h = m.geom_aabb[g, :3], m.geom_aabb[g, 3:]
            Rg = d.geom_xmat[g].reshape(3, 3)
            for sx in (-1, 1):
                for sy in (-1, 1):
                    for sz in (-1, 1):
                        p = d.geom_xpos[g] + Rg @ (c + h * np.array([sx, sy, sz]))
                        lo, hi = np.minimum(lo, p), np.maximum(hi, p)
        l["col_lo"], l["col_hi"] = (lo.tolist(), hi.tolist()) if np.isfinite(lo).all() else (None, None)
        # 충돌 형상들의 꼭짓점을 감싼 볼록 껍질(세계 좌표) — 우리 설계 모델과 같은 기준(겉 상자가 아니라 실제 충돌 모양)으로 견주려고(2026-12-10)
        pts = []
        for g in range(m.ngeom):
            if m.geom_bodyid[g] != b or m.geom_group[g] != 3:
                continue
            c, h = m.geom_aabb[g, :3], m.geom_aabb[g, 3:]
            Rg = d.geom_xmat[g].reshape(3, 3)
            pts += [d.geom_xpos[g] + Rg @ (c + h * np.array([sx, sy, sz])) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        if len(pts) >= 4:
            from scipy.spatial import ConvexHull
            P = np.array(pts)
            l["hull"] = P[ConvexHull(P).vertices].round(6).tolist()
        del l["body"]
    imu = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "imu")
    total = float(sum(l["mass"] for l in links))
    return {"source": "Rhoban/microban src/model/mjcf/robot.xml (measured at the zero pose, world axes, metres)", "total_mass": total,
            "imu": d.site_xpos[imu].tolist() if imu >= 0 else [0.0, 0.0, 0.05], "links": links}


def main():
    data = measure()
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(data, indent=1), encoding="utf-8")
    print(f"{OUT.relative_to(ROOT)}: 링크 {len(data['links'])}개, {data['total_mass'] * 1000:.1f} g")
    for l in data["links"]:
        a = l.get("anchor")
        print(f"  {l['name']:16s} {l['mass'] * 1000:6.1f} g  부모 {str(l['parent']):16s} 관절 {str(l.get('joint')):16s} "
              + (f"축 {'xyz'[l['axis']]} 자리 ({a[0] * 1000:6.1f},{a[1] * 1000:6.1f},{a[2] * 1000:6.1f}) 범위 {np.degrees(l['range'][0]):6.1f}~{np.degrees(l['range'][1]):6.1f}°" if a else ""))


if __name__ == "__main__":
    main()
