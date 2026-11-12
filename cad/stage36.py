"""단계 3.6 머리 CAD 확인(SPEC v1.11 11장 3.6 완료 기준 중 CAD 몫).

    python -m cad.stage36          # 약 1분 → out/reports/stage36_cad.json, docs/reports/stage36/head_phones.png·neck_clear.png

- 숨음: 정면에서 받침판·아래 받침·틸트 브래킷(폰 아래 끝보다 위에 있는 부분)이 가장 작은 대상 폰(145 × 65, 링 가운데 맞춤) 뒤에
  숨는지(여유 mm, 양수 = 숨음). 받침 패드 끝은 폰 아래로 보이게 둔 것(5장). 링 중심이 폰 가운데와 10 mm 어긋나도 패드가 폰 끝 안에 드는지.
- 키: 가장 작은·1호기 어림·가장 큰 폰으로 발바닥 ~ 폰 위 끝(410~435, 1호기 어림이 기준).
- 목 틈: 가장 큰 폰(175 × 85 × 16)으로 팬 −90~+90 × 틸트 −50~+20(범위 안) 격자에서 머리(폰·받침판·아래 받침·틸트 브래킷)와
  몸통(윗덮개·어깨 막이·어깨 피치 서보 등 base_link 부품)·목 판 사이 가장 가까운 거리(mj_geomDistance). 기준 몸통 1.0 mm 이상(4장 목 행).
  팔은 보행 기본 자세(어깨 롤 바깥 10°)로 두고 따로 적는다(팔–머리는 감시 몫).
- 머리 부품 질량: 슬라이서(params print_mass_g) + 링 모듈 어림 + 패드 — 머리 부품 예산 45 g(머리 325 g) 대비.
"""
from __future__ import annotations

import json
import math
import time

import mujoco
import numpy as np

from cad import ROOT, render, scene
from cad.assemblies import robot as rb
from cad.params import load
from cad.parts import head as hd

OUT = ROOT / "out" / "reports" / "stage36_cad.json"
FIG = ROOT / "docs" / "reports" / "stage36"
HEAD_PPM = 4.0                 # 그림 px/mm
PAD = 0.04
REAL_COLOR = {"print": (0.26, 0.265, 0.28, 1.0), "servo": (0.07, 0.07, 0.08, 1.0), "horn": (0.62, 0.63, 0.66, 1.0),
              "phone": (0.05, 0.05, 0.06, 1.0), "screen": (0.12, 0.13, 0.16, 1.0), "pad": (0.12, 0.12, 0.12, 1.0),
              "magnet": (0.55, 0.56, 0.60, 1.0)}
HIDDEN = ("keepout", "battery", "pcb")
GRID_STEP = {"pan": 5.0, "tilt": 2.5}
NEAR_MM = 20.0


def _color(p):
    if p.printed:
        return REAL_COLOR["print"]
    return REAL_COLOR.get(p.kind, REAL_COLOR["pad"])


def hidden_check(P, A) -> dict:
    """가장 작은 폰(정면): 머리 출력 부품 중 폰 아래 끝보다 위 부분의 위 끝·옆 끝, 받침판 위·아래·옆 여유(mm)."""
    F, M = A["frames"], A["mounts"]
    L = hd.layout(P, F, M)
    l_, w_, _ = hd.phone_mod.size(P, "min")
    z0 = L["z_pad"] + hd.rest_shift(P, "min")
    zr = L["z_ring"]
    parts = scene.scene_parts(P, A, [p for p in A["parts"] if p.link == "head"], "min")
    top, side = -math.inf, 0.0
    for p in parts:
        if not p.printed:
            continue
        for pr in p.add:
            lo, hi = pr.bounds()
            if hi[2] <= z0 + 1e-6:
                continue                                   # 폰 아래 끝 밑(받침 팔 끝 — 정면에서 보이게 둔 것)
            top = max(top, hi[2])
            side = max(side, abs(lo[1]), abs(hi[1]))
    pad_out = max(abs(v) for v in P.head.rest_pads.x) + P.head.rest_pads.width / 2
    off = 10.0                                             # 5장: 링 중심이 폰 가운데와 10 mm 어긋나도
    return {"phone_min": [l_, w_], "plate_top": round((z0 + w_) - (zr + P.head_parts.plate_d / 2), 2),
            "plate_bottom": round((zr - P.head_parts.plate_d / 2) - z0, 2), "plate_side": round(l_ / 2 - P.head_parts.plate_d / 2, 2),
            "parts_top": round((z0 + w_) - top, 2), "parts_side": round(l_ / 2 - side, 2),
            "pads_in_end_offset10": round(l_ / 2 - off - pad_out, 2)}


def heights(P, A) -> dict:
    F, M = A["frames"], A["mounts"]
    out = {}
    for w in ("min", "case", "max"):
        e = hd.extent(P, F, M, w)
        out[w] = {"height": round(e["top"] - F["sole"], 2), "phone": [e["L"], e["W"], e["T"]], "rest_height": round(hd.rest_height(P, w), 2)}
    return out


def head_mass(P, A) -> dict:
    pm = P.print_mass_g
    prints = {n: float(pm[n]) for n in ("head_tilt_bracket", "head_mount", "head_rest")}
    ring = float(P.head_parts.ring.mass)
    from cad.slicer_mass import pad_mass
    pads = {k: round(v, 2) for k, v in pad_mass(P, A).items() if k.startswith("head")}
    parts = sum(prints.values()) + ring + sum(pads.values())
    budget = float(P.mass_budget_g.head) - float(P.phone.mass_max)
    over = parts - budget
    # 3.6 답 3(2026-11-12): 예산 45 g은 그대로 두고 넘으면 '넘음(링 모듈 어림)'으로 표시만 — 단계 5 실측 뒤 다시 본다
    status = "예산 안" if over <= 0 else f"{over:.1f} g 넘음(링 모듈 {ring:g} g 어림)"
    return {"prints_g": prints, "ring_g": ring, "pads_g": pads, "head_parts_g": round(parts, 2), "budget_g": budget,
            "head_total_g": round(parts + float(P.phone.mass_max), 2), "head_max_g": float(P.head.mass_max), "status": status}


def _model(P, A):
    parts = [p for p in A["parts"] if p.kind not in HIDDEN]
    return scene.mjcf_model(P, A, parts, "stage36_neck")


def neck_clearance(P, A) -> dict:
    """가장 큰 폰: 팬·틸트 격자(범위 안 + 정지턱 자세)에서 머리 몸체 부품 → 몸통(base_link)·목 판(neck)·팔(보행 기본 자세) 가장 가까운 거리."""
    m = _model(P, A)
    d = mujoco.MjData(m)
    body = {m.body(b).name: b for b in range(m.nbody)}
    own = ("neck_tilt_horn", "neck_tilt_idler")              # 틸트 서보 자기 혼·아이들러(서보 출력축 위 — 서보 몸체와 늘 붙어 있다)
    head = [g for g in range(m.ngeom) if m.geom_bodyid[g] == body["head"] and not m.geom(g).name.startswith(own)]
    groups = {"torso": [g for g in range(m.ngeom) if m.geom_bodyid[g] == body["base_link"]],
              "neck": [g for g in range(m.ngeom) if m.geom_bodyid[g] == body["neck"]],
              "arms": [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.split("_", 1)[-1] in ("shoulder", "upper_arm", "forearm")]}
    qa = {j: m.jnt_qposadr[m.joint(j).id] for j in ("neck_pan", "neck_tilt", "l_shoulder_roll", "r_shoulder_roll")}
    walk = P.arm.walk_shoulder_roll_out
    lo_p, hi_p = P.joint_ranges.neck_pan
    lo_t, hi_t = P.joint_ranges.neck_tilt
    pans = np.arange(lo_p, hi_p + 1e-9, GRID_STEP["pan"])
    tilts = np.arange(lo_t, hi_t + 1e-9, GRID_STEP["tilt"])
    ft = np.zeros(6)
    best = {k: (math.inf, None) for k in groups}
    for pan in pans:
        for tilt in tilts:
            d.qpos[:] = m.qpos0
            d.qpos[qa["neck_pan"]], d.qpos[qa["neck_tilt"]] = math.radians(pan), math.radians(tilt)
            d.qpos[qa["l_shoulder_roll"]], d.qpos[qa["r_shoulder_roll"]] = math.radians(walk), math.radians(-walk)
            mujoco.mj_kinematics(m, d)
            for k, gs in groups.items():
                for a in head:
                    for b in gs:
                        dist = mujoco.mj_geomDistance(m, d, a, b, NEAR_MM / 1000, ft) * 1000
                        if dist < best[k][0]:
                            best[k] = (dist, {"pan": float(pan), "tilt": float(tilt), "head": m.geom(a).name, "other": m.geom(b).name})
    gap = float(P.stop_check.servo_gap_min)
    out = {k: {"min_mm": round(v[0], 2) if math.isfinite(v[0]) else None, "at": v[1]} for k, v in best.items()}
    out["torso_pass"] = bool(best["torso"][0] >= gap)
    out["neck_in_range_pass"] = bool(best["neck"][0] > 0)
    out["grid"] = {"pan": [float(pans[0]), float(pans[-1]), GRID_STEP["pan"]], "tilt": [float(tilts[0]), float(tilts[-1]), GRID_STEP["tilt"]]}
    return out


def figures(P, A):
    """머리 정면(가장 작은·1호기 어림·가장 큰 폰)을 한 장으로, 실제 색."""
    from PIL import Image, ImageDraw
    F, M = A["frames"], A["mounts"]
    X = hd.extent(P, F, M, "max")
    half = P.phone.envelope_max[0] / 2 + P.head.rest_pads.width
    lo, hi = (-half, -half, F["z_top"] - 5.0), (half, half, X["top"] + P.head.rest_pads.width)
    ims = []
    for which in ("min", "case", "max"):
        ps = [p for p in scene.scene_parts(P, A, [q for q in A["parts"] if q.kind not in HIDDEN], which)
              if p.link in ("head", "neck") or p.name in ("torso_top", "neck_pan_servo", "neck_tilt_servo")]
        items = [render.Item(p.name, p.solid, _color(p)) for p in ps if p.solid is not None]
        img, _ = render.render_view(items, (1, 0, 0), (0, 0, 1), ppm=HEAD_PPM, bounds=(lo, hi), margin=PAD)
        ims.append((which, Image.fromarray(img)))
    W = sum(im.width for _, im in ims) + 40 * (len(ims) - 1)
    H = max(im.height for _, im in ims) + 70
    sheet = Image.new("RGB", (W, H), (255, 255, 255))
    dr = ImageDraw.Draw(sheet)
    font = scene.font(30)
    x = 0
    names = {"min": "가장 작은 폰 145 × 65 × 8", "case": "1호기 어림 167 × 82 × 13", "max": "가장 큰 폰 175 × 85 × 16"}
    for which, im in ims:
        sheet.paste(im, (x, 70))
        dr.text((x + 10, 15), names[which], fill=(20, 20, 20), font=font)
        x += im.width + 40
    FIG.mkdir(parents=True, exist_ok=True)
    path = FIG / "head_phones.png"
    sheet.save(path)
    return path


def main():
    t0 = time.time()
    P = load()
    A = rb.assembly(P)
    res = {"hidden": hidden_check(P, A), "heights": heights(P, A), "head_mass": head_mass(P, A)}
    print(f"[{time.time() - t0:5.1f}s] 숨음 {res['hidden']}\n키 {res['heights']}\n머리 질량 {res['head_mass']}")
    res["neck_clearance"] = neck_clearance(P, A)
    print(f"[{time.time() - t0:5.1f}s] 목 틈 {res['neck_clearance']}")
    res["figure"] = str(figures(P, A).relative_to(ROOT))
    h = res["heights"]["case"]["height"]
    res["height_pass"] = bool(410 <= h <= 435)
    res["hidden_pass"] = all(res["hidden"][k] >= 0 for k in ("plate_top", "plate_bottom", "plate_side", "parts_top", "parts_side",
                                                              "pads_in_end_offset10"))
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[{time.time() - t0:5.1f}s] 끝 → {OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
