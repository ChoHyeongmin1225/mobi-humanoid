"""단계 3.5 다시 — 덮개 밑그림: 스켈레톤 렌더와 부위별 덮개 여유(SPEC v1.9, 2026-11-11 사용자: 3.5·3.6 초안 승인 안 함).
v1.11: 1호기는 이 스켈레톤 모양 그대로 확정(덮개·마감 없음). 덮개 여유 표는 공개판 선택 부품(덮개)을 다시 볼 때 쓴다(finish.cover_clearance_report).

    python -m cad.stage35_skeleton            # 약 4분 → docs/reports/stage35_skeleton/*.png,
                                              #   out/reports/stage35_skeleton.json·stage35_skeleton_tables.md
    python -m cad.stage35_skeleton --renders  # 렌더만(1분)

- 렌더: 3.5에서 더한 외장(덮개·어깨 캡·무릎·고관절 캡·손 키움·머리 뒤 덮개)을 끈 구조 부품만. 몸통·발은 3.4 구조 모양 그대로
  (3.5에서 둥글린 것도 끔), 몸통 속 부품(OpenCR·배터리 등)은 안 보여 뺀다. 머리는 폰(1호기 어림 phone.render_outline) +
  받침판(링·마찰 패드) + 아래 받침 + 틸트 브래킷. 자세는 보행 기본 자세(어깨 롤 바깥 arm.walk_shoulder_roll_out, 다른 관절 0).
  정면·왼쪽 옆·뒤·3/4 앞, 정사영, 같은 축척(PPM px/mm — 정면·옆·뒤는 그림 크기·발바닥 줄·가운데 축도 같음), 흰 배경, 그림자·
  글자 없이 한 장씩. 정면·옆은 치수선 판(*_dims.png)을 따로.
- 덮개 여유: 부위(몸체 + 부품, 같은 몸체를 높이로 나눈 것 포함)마다 경계 상자 면 6개를 CELL 칸으로 나눠, 칸에서 면에 수직하게
  바깥으로 다른 부품까지 남는 거리를 잰다(다른 부품 겉면을 SAMPLE 간격 점으로 깔아 면 앞 기둥 안에 든 가장 가까운 점).
  상대가 같은 팔·다리 사슬이나 몸통·머리–다리(sweep2.classify same·torso)면 관절 하나씩 범위 안(STEP 간격, sweep.contexts
  포함)·꼭 써야 하는 자세(stage21_poses.needed + 보행 격자)·보행 자세(sim/collision/gait_poses.npz)에서, 다른 팔·다리(arm·other —
  감시 몫)는 꼭 써야 하는 자세·보행 자세에서만 센다. 정지턱 자세(범위 + stage2_checks.stop_margin)는 따로 적는다. 같은 몸체의
  다른 부품(예: 몸통 옆의 어깨 피치 서보)은 움직이지 않으므로 0° 자세에서 한 번. 여유 = 거리 − stop_check.servo_gap_min.
"""
from __future__ import annotations

import argparse
import json
import math
import time
from concurrent.futures import ProcessPoolExecutor

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from cad import ROOT, render
from cad import scene as cad_scene      # 이 파일에 scene() 함수가 따로 있다
from cad.assemblies import robot as rb
from cad.params import load
from cad.parts.servo_mount import dims as servo_dims

FIG = ROOT / "docs" / "reports" / "stage35_skeleton"
OUT = ROOT / "out" / "reports" / "stage35_skeleton.json"
TABLES = ROOT / "out" / "reports" / "stage35_skeleton_tables.md"
CACHE = ROOT / "out" / "reports" / "stage35_skeleton_acc.npz"     # 칸 값(다시 요약만 할 때 --cached)

# ---------------------------------------------------------------- 그림 설정(치수 아님)
PPM = 5.0                     # px/mm — 모든 방향 같은 축척
MIN_PX = 2000                 # 그림 가로·세로 최소(px)
PAD = 0.04                    # 그림 둘레 여백(그림 변 비율)
ISO_AZ, ISO_EL = 45.0, 15.0   # 3/4 앞: 로봇 오른쪽 앞 45°, 위 15°
COLOR = {"print": (0.60, 0.62, 0.65, 1.0), "servo": (0.10, 0.10, 0.11, 1.0), "horn": (0.82, 0.83, 0.86, 1.0),
         "phone": (0.22, 0.22, 0.24, 1.0), "screen": (0.04, 0.04, 0.05, 1.0), "pad": (0.32, 0.32, 0.34, 1.0),
         "magnet": (0.55, 0.56, 0.60, 1.0)}
HIDDEN = ("keepout", "battery", "pcb")      # 몸통 속(그림에서 안 보임). v1.11: 머리 뒤 덮개는 본 모델에서 뺐다
# 실제 색 판(finish.color: 출력물 짙은 회색 한 색, 서보 검정, 혼 은색). 폰·케이스는 검정 어림
REAL_COLOR = {"print": (0.26, 0.265, 0.28, 1.0), "servo": (0.07, 0.07, 0.08, 1.0), "horn": (0.62, 0.63, 0.66, 1.0),
              "phone": (0.05, 0.05, 0.06, 1.0), "screen": (0.01, 0.01, 0.015, 1.0), "pad": (0.12, 0.12, 0.12, 1.0),
              "magnet": (0.55, 0.56, 0.60, 1.0)}
# 그림자 판 주 조명이 가는 방향(그림 설정). 정면: 그림 왼쪽 위 앞에서 비스듬히(앞으로 나온 몸통·무릎 상자가 옆으로 그림자를 드리워
# 보이게 — 바로 앞에서 비추면 앞면이 모두 밝아 그림자가 안 보인다). 3/4 앞: 로봇 앞·조금 오른쪽 위에서(바닥 그림자가 발에서 뒤로)
LIGHT_DIRS = {"front": (-0.5, 0.6, -0.62), "iso": (-0.6, 0.3, -0.75)}
DIM_RGB = (0, 84, 196)
DIM_FONT = 40
DIM_MARGIN = (560, 230, 640, 300)    # 치수선 판 둘레 여백 px(왼, 위, 오른, 아래)
ARROW = (22, 8)                      # 화살촉 길이·반폭 px
DIM_W = 3                            # 치수선 굵기 px

# ---------------------------------------------------------------- 여유 계산 설정
CELL = 5.0          # 면 칸(mm)
SAMPLE = 1.0        # 다른 부품 겉면 점 간격(mm) — 거리 오차 약 ±0.7
S_MAX = 40.0        # 이보다 멀면 '40 이상'
FLUSH = 0.05        # 면 평면에 맞닿은 점(부동소수 오차로 안·밖이 갈리지 않게)
STEP = 2.0          # 관절 훑기 간격(°)
WALK_EVERY = 4      # 보행 자세 몇 개마다 하나(이웃 자세는 0.02초 차)
JOBS = 8
LIFT = None         # MJCF world z − CAD z(발바닥을 바닥에) — 모델에서 읽는다

SIDE_KO = {"l": "왼", "r": "오른"}
JOINT_KO = {"neck_pan": "목 팬", "neck_tilt": "목 틸트", "shoulder_pitch": "어깨 피치", "shoulder_roll": "어깨 롤", "elbow": "팔꿈치",
            "hip_yaw": "고관절 요", "hip_roll": "고관절 롤", "hip_pitch": "고관절 피치", "knee": "무릎",
            "ankle_pitch": "발목 피치", "ankle_roll": "발목 롤"}
PART_KO = {"torso_front": "몸통 앞", "torso_back": "몸통 뒤", "torso_top": "몸통 윗덮개", "neck_bracket": "목 브래킷",
           "neck_pan_servo": "목 팬 서보", "neck_pan_horn": "목 팬 혼", "neck_pan_idler": "목 팬 아이들러",
           "neck_tilt_servo": "목 틸트 서보", "neck_tilt_horn": "목 틸트 혼", "neck_tilt_idler": "목 틸트 아이들러",
           "head_tilt_bracket": "틸트 브래킷", "head_mount": "받침판", "head_rest": "아래 받침", "phone": "폰(가장 큰 외곽)",
           "magsafe_ring": "링 모듈", "head_friction_pad": "마찰 패드", "head_rest_pads": "받침 패드",
           "shoulder": "어깨 브래킷", "shoulder_pitch_servo": "어깨 피치 서보", "shoulder_pitch_horn": "어깨 피치 혼",
           "shoulder_pitch_idler": "어깨 피치 아이들러", "shoulder_roll_servo": "어깨 롤 서보", "shoulder_roll_horn": "어깨 롤 혼",
           "shoulder_roll_idler": "어깨 롤 아이들러", "upper_arm": "위팔", "elbow_horn": "팔꿈치 혼", "elbow_idler": "팔꿈치 아이들러",
           "elbow_servo": "팔꿈치 서보", "forearm": "아래팔·손", "hip_yaw_servo": "고관절 요 서보", "hip_yaw_link": "고관절 요 링크",
           "hip_yaw_horn": "고관절 요 혼", "hip_yaw_idler": "고관절 요 아이들러", "hip_roll_horn": "고관절 롤 혼",
           "hip_roll_idler": "고관절 롤 아이들러", "hip_roll_link": "고관절 롤 링크", "hip_roll_servo": "고관절 롤 서보",
           "hip_pitch_servo": "고관절 피치 서보", "hip_pitch_horn": "고관절 피치 혼", "hip_pitch_idler": "고관절 피치 아이들러",
           "thigh": "허벅지", "knee_horn": "무릎 혼", "knee_idler": "무릎 아이들러", "shin": "정강이", "knee_servo": "무릎 서보",
           "ankle_pitch_horn": "발목 피치 혼", "ankle_pitch_idler": "발목 피치 아이들러", "ankle_link": "발목 링크",
           "ankle_pitch_servo": "발목 피치 서보", "ankle_roll_servo": "발목 롤 서보", "foot": "발판", "foot_pad": "발 고무",
           "ankle_roll_horn": "발목 롤 혼", "ankle_roll_idler": "발목 롤 아이들러"}

# 부위: (키, 이름, 몸체, 부품, 거름 — 같은 몸체를 나눈 것: _filters)
REGIONS = [
    ("neck", "목", "neck", ["neck_bracket", "neck_tilt_servo"], None),
    ("head_back", "머리 뒤(받침판·아래 받침 — 폰 뒤)", "head",
     ["head_mount", "head_rest", "magsafe_ring", "head_friction_pad", "head_rest_pads"], None),
    ("head_bracket", "머리 — 틸트 브래킷(폰 아래 목 위)", "head", ["head_tilt_bracket"], None),
    ("torso", "몸통(상자)", "base_link", ["torso_front", "torso_back", "torso_top"], "torso_box"),
    ("shoulder_body", "어깨 — 몸통 쪽(어깨 피치 서보·받침판·어깨 막이)", "base_link",
     ["l_shoulder_pitch_servo", "torso_front", "torso_back", "torso_top"], "shoulder_side"),
    ("shoulder_arm", "어깨 — 팔 쪽(어깨 브래킷·롤 서보)", "l_shoulder", ["l_shoulder", "l_shoulder_roll_servo"], None),
    ("upper_arm", "위팔", "l_upper_arm", ["l_upper_arm"], None),
    ("forearm", "아래팔(팔꿈치 서보 틀)", "l_forearm", ["l_forearm", "l_elbow_servo"], "forearm"),
    ("hand", "손", "l_forearm", ["l_forearm"], "hand"),
    ("hip_yaw_link", "고관절 — 요 링크", "l_hip_yaw_link", ["l_hip_yaw_link"], None),
    ("hip_roll_link", "고관절 — 롤 링크(롤·피치 서보)", "l_hip_roll_link",
     ["l_hip_roll_link", "l_hip_roll_servo", "l_hip_pitch_servo"], None),
    ("thigh", "허벅지", "l_thigh", ["l_thigh"], None),
    ("knee", "무릎(무릎 서보 상자)", "l_shin", ["l_shin", "l_knee_servo"], "knee"),
    ("shin", "정강이", "l_shin", ["l_shin"], "shin"),
    ("ankle", "발목(발목 피치·롤 서보)", "l_ankle_link", ["l_ankle_link", "l_ankle_pitch_servo", "l_ankle_roll_servo"], None),
    ("foot_upright", "발 — 발목 롤 받침(발판 위 세움판)", "l_foot", ["l_foot"], "foot_upright"),
    ("foot", "발(발판)", "l_foot", ["l_foot", "l_foot_pad"], "foot_plate"),
]
DIRS = [(0, 1, "앞"), (0, -1, "뒤"), (1, 1, "+y"), (1, -1, "-y"), (2, 1, "위"), (2, -1, "아래")]


def _log(t0, msg):
    print(f"[{time.time() - t0:6.1f}s] {msg}", flush=True)


def _font(size):
    return cad_scene.font(size)


# ================================================================ 부품·자세
def skeleton_parts(P, A, which: str = "case") -> list:
    """구조 부품만(HIDDEN 종류 뺌) — 머리는 which 폰 자리(아래 받침을 그 폰 아래 끝으로), 화면은 그림만, 눈 없음."""
    base = [p for p in A["parts"] if p.kind not in HIDDEN]
    return cad_scene.scene_parts(P, A, base, which)


def walk_pose(P) -> dict:
    a = P.arm.walk_shoulder_roll_out
    return {"l_shoulder_roll": a, "r_shoulder_roll": -a}


def _chain(links, link):
    out = []
    while link is not None:
        lk = links[link]
        if lk.joint:
            out.append(lk)
        link = lk.parent
    return out


def posed_solid(p, links, angles):
    """관절 각(°)대로 돌린 형상(끝 관절부터 — 0° 자세 축 기준)."""
    from build123d import Axis
    s = p.solid
    if s is None:
        return None
    for lk in _chain(links, p.link):
        a = angles.get(lk.joint, 0.0)
        if a:
            s = s.rotate(Axis(lk.origin, lk.axis), a)
    return s


def _color(p, palette=None):
    pal = palette or COLOR
    return pal.get(p.kind, pal["print"])


def scene(P, A, angles, palette=None):
    parts = skeleton_parts(P, A, "case")
    solids = {p.name: posed_solid(p, A["links"], angles) for p in parts}
    solids = {k: v for k, v in solids.items() if v is not None}
    items = [render.Item(p.name, solids[p.name], _color(p, palette)) for p in parts if p.name in solids]
    return parts, solids, items


def _bbox(solids, names):
    bbs = [solids[n].bounding_box() for n in names if n in solids]
    lo = np.array([min(b.min.X for b in bbs), min(b.min.Y for b in bbs), min(b.min.Z for b in bbs)])
    hi = np.array([max(b.max.X for b in bbs), max(b.max.Y for b in bbs), max(b.max.Z for b in bbs)])
    return lo, hi


def view_dirs():
    az, el = math.radians(ISO_AZ), math.radians(ISO_EL)
    return {"front": ((1, 0, 0), (0, 0, 1)), "side": ((0, 1, 0), (0, 0, 1)), "back": ((-1, 0, 0), (0, 0, 1)),
            "iso": ((math.cos(el) * math.cos(az), -math.cos(el) * math.sin(az), math.sin(el)), (0, 0, 1))}


def _bounds(solids):
    lo, hi = _bbox(solids, list(solids))
    h = float(max(abs(lo[0]), abs(hi[0]), abs(lo[1]), abs(hi[1]), MIN_PX / (2 * PPM * (1 + 2 * PAD))))
    return (np.array([-h, -h, lo[2]]), np.array([h, h, hi[2]]))


def renders(P, A):
    """네 방향 렌더(같은 축척, 정면·옆·뒤는 같은 경계 — 그림 크기·발바닥 줄·가운데 축이 같다)."""
    parts, solids, items = scene(P, A, walk_pose(P))
    bounds = _bounds(solids)
    out = {}
    for v, (d, up) in view_dirs().items():
        img, info = render.render_view(items, d, up, ppm=PPM, margin=PAD, bounds=bounds)
        out[v] = (img, info)
    return parts, solids, out


def color_renders(P, A):
    """실제 색 정면·3/4 앞 — 그림자 없음/있음. 축척·경계는 renders()와 같다(같은 크기 그림). 3/4 앞 그림자 판은 바닥(발바닥 높이)에
    진 그림자도 흰 배경 위에 얹는다. 정면은 바닥이 옆으로 누워 보이지 않아 부품끼리 그림자만."""
    parts, solids, items = scene(P, A, walk_pose(P), REAL_COLOR)
    bounds = _bounds(solids)
    sole = float(bounds[0][2])
    eps = P.stop_fillet.eps
    dirs = view_dirs()
    out = {}
    for v in ("front", "iso"):
        d, up = dirs[v]
        out[f"{v}_color"] = render.render_view(items, d, up, ppm=PPM, margin=PAD, bounds=bounds)[0]
        out[f"{v}_color_shadow"] = render.render_view(items, d, up, ppm=PPM, margin=PAD, bounds=bounds, shadow=True,
                                                      floor_z=(sole - eps) if v == "iso" else None, light_dir=LIGHT_DIRS[v])[0]
    return out


# ================================================================ 치수선
def _arrow(dr, tip, back):
    tip, back = np.asarray(tip, float), np.asarray(back, float)
    v = tip - back
    v = v / (np.linalg.norm(v) + 1e-9)
    n = np.array([-v[1], v[0]])
    L, w = ARROW
    base = tip - v * L
    dr.polygon([tuple(tip), tuple(base + n * w), tuple(base - n * w)], fill=DIM_RGB)


def _label(dr, xy, text, font, anchor="mm"):
    x, y = xy
    l_, t_, r_, b_ = dr.textbbox((x, y), text, font=font, anchor=anchor)
    dr.rectangle((l_ - 6, t_ - 4, r_ + 6, b_ + 4), fill=(255, 255, 255))
    dr.text((x, y), text, fill=DIM_RGB, font=font, anchor=anchor)


def _hdim(dr, font, x0, x1, ya, yb, y_line, text):
    """가로 치수: 점 (x0, ya)·(x1, yb)에서 y_line까지 보조선, 양 끝 화살표, 가운데 글."""
    for x, y in ((x0, ya), (x1, yb)):
        dr.line((x, y, x, y_line + (8 if y_line > y else -8)), fill=DIM_RGB, width=2)
    dr.line((x0, y_line, x1, y_line), fill=DIM_RGB, width=DIM_W)
    _arrow(dr, (x0, y_line), (x1, y_line))
    _arrow(dr, (x1, y_line), (x0, y_line))
    _label(dr, ((x0 + x1) / 2, y_line - DIM_FONT * 0.75), text, font)


def _vdim(dr, font, y0, y1, xa, xb, x_line, text, side="right"):
    for x, y in ((xa, y0), (xb, y1)):
        dr.line((x, y, x_line + (8 if x_line > x else -8), y), fill=DIM_RGB, width=2)
    dr.line((x_line, y0, x_line, y1), fill=DIM_RGB, width=DIM_W)
    _arrow(dr, (x_line, y0), (x_line, y1))
    _arrow(dr, (x_line, y1), (x_line, y0))
    off = DIM_FONT * 0.4
    _label(dr, (x_line + off if side == "right" else x_line - off, (y0 + y1) / 2), text, font,
           anchor="lm" if side == "right" else "rm")


def dims_values(P, A, solids) -> dict:
    """치수(mm, CAD 좌표 — base_link 원점 = 고관절 피치 축 가운데). 몸통은 상자(torso.layout — 어깨 서보 받침·어깨 막이 뺌)."""
    from cad.parts import torso as torso_mod
    T = torso_mod.layout(P, A["frames"])
    t_lo, t_hi = np.array([T["xb"], -T["hw"], T["floor0"]]), np.array([T["xf"], T["hw"], T["zt"]])
    sh_lo, sh_hi = _bbox(solids, ["l_shoulder", "l_shoulder_roll_servo", "r_shoulder", "r_shoulder_roll_servo"])
    f_lo, f_hi = _bbox(solids, ["l_foot", "l_foot_pad"])
    ph_lo, ph_hi = _bbox(solids, ["phone"])
    all_lo, all_hi = _bbox(solids, list(solids))
    sole = float(all_lo[2])
    return {"shoulder_width": (float(sh_lo[1]), float(sh_hi[1]), float(sh_hi[2])),
            "torso": {"lo": t_lo.tolist(), "hi": t_hi.tolist()},
            "leg": (0.0, sole), "hip_y": -P.leg.hip_spacing / 2,
            "foot": {"lo": f_lo.tolist(), "hi": f_hi.tolist()},
            "phone": {"lo": ph_lo.tolist(), "hi": ph_hi.tolist()},
            "height": (sole, float(all_hi[2])), "all": {"lo": all_lo.tolist(), "hi": all_hi.tolist()}}


def dims_figure(img, info, view, D, path):
    """치수선 판: 렌더 둘레에 여백을 두고 치수선·글(mm). 세로 치수는 그림 오른쪽(키만 왼쪽), 가로 치수는 위·아래·가로질러."""
    ml, mt, mr, mb = DIM_MARGIN
    base = Image.fromarray(img)
    W, H = base.width + ml + mr, base.height + mt + mb
    fig = Image.new("RGB", (W, H), (255, 255, 255))
    fig.paste(base, (ml, mt))
    dr = ImageDraw.Draw(fig)
    font = _font(DIM_FONT)

    def px(p):
        u, v = render.world_to_px(np.asarray(p, float), info)
        return u + ml, v + mt

    def P3(h, z):           # 그림 가로 축 값 h(정면 y, 옆 x)와 높이 z → 3D 점
        return (0.0, h, z) if view == "front" else (h, 0.0, z)

    def right_of(a, b):     # 두 가로 값 가운데 그림 오른쪽에 오는 것
        return a if px(P3(a, 0))[0] >= px(P3(b, 0))[0] else b

    k = 1 if view == "front" else 0          # 그림 가로 축 = y(정면) / x(옆)
    t, ph, ft = D["torso"], D["phone"], D["foot"]
    sole, top = D["height"]
    x_right = ml + base.width + 40
    x_left = ml - 40
    # 폰: 가로(위 여백)·높이(오른쪽)
    a, b = px(P3(ph["hi"][k], ph["hi"][2])), px(P3(ph["lo"][k], ph["hi"][2]))
    name = "폰" if view == "front" else "폰 두께"
    _hdim(dr, font, a[0], b[0], a[1], b[1], mt - 60, f"{name} {ph['hi'][k] - ph['lo'][k]:.0f}")
    e = right_of(ph["hi"][k], ph["lo"][k])
    a, b = px(P3(e, ph["hi"][2])), px(P3(e, ph["lo"][2]))
    _vdim(dr, font, a[1], b[1], a[0], b[0], x_right, f"폰 {ph['hi'][2] - ph['lo'][2]:.0f}")
    # 몸통: 가로(가운데 높이에서 가로질러)·높이(오른쪽)
    zm = (t["lo"][2] + t["hi"][2]) / 2
    a, b = px(P3(t["hi"][k], zm)), px(P3(t["lo"][k], zm))
    _hdim(dr, font, a[0], b[0], a[1], b[1], a[1], f"몸통 {'폭' if view == 'front' else '깊이'} {t['hi'][k] - t['lo'][k]:.0f}")
    e = right_of(t["hi"][k], t["lo"][k])
    a, b = px(P3(e, t["hi"][2])), px(P3(e, t["lo"][2]))
    _vdim(dr, font, a[1], b[1], a[0], b[0], x_right + 170, f"몸통 높이 {t['hi'][2] - t['lo'][2]:.0f}")
    # 다리: 고관절 피치 축 ~ 발바닥(그림 오른쪽 다리)
    h_leg = right_of(D["hip_y"], -D["hip_y"]) if view == "front" else 0.0
    a, b = px(P3(h_leg, 0.0)), px(P3(h_leg, sole))
    _vdim(dr, font, a[1], b[1], a[0], b[0], x_right + 340, f"다리 {-sole:.0f}")
    r = 9
    dr.ellipse((a[0] - r, a[1] - r, a[0] + r, a[1] + r), outline=DIM_RGB, width=3)   # 고관절 피치 축
    # 발: 아래 여백
    a, b = px(P3(ft["hi"][k], sole)), px(P3(ft["lo"][k], sole))
    _hdim(dr, font, a[0], b[0], a[1], b[1], a[1] + 110, f"발 {'폭' if view == 'front' else '길이'} {ft['hi'][k] - ft['lo'][k]:.0f}")
    if view == "front":
        y0, y1, zs = D["shoulder_width"]
        z_line = (zs + ph["lo"][2]) / 2
        a, b = px(P3(y1, zs)), px(P3(y0, zs))
        _hdim(dr, font, a[0], b[0], a[1], b[1], px(P3(0, z_line))[1], f"어깨 폭 {y1 - y0:.0f}")
        lft = D["all"]["lo"][1] if px(P3(D["all"]["lo"][1], 0))[0] < px(P3(D["all"]["hi"][1], 0))[0] else D["all"]["hi"][1]
        a, b = px(P3(lft, top)), px(P3(lft, sole))
        _vdim(dr, font, a[1], b[1], a[0], b[0], x_left, f"키 {top - sole:.0f}", side="left")
    fig.save(path, optimize=True)


# ================================================================ 덮개 여유
def _box_pts(hx, hy, hz, h):
    ax = [np.linspace(-e, e, max(2, int(math.ceil(2 * e / h)) + 1)) for e in (hx, hy, hz)]
    out = []
    for k in range(3):
        i, j = [q for q in range(3) if q != k]
        U, V = np.meshgrid(ax[i], ax[j], indexing="ij")
        for sgn in (-1, 1):
            p = np.zeros((U.size, 3))
            p[:, i], p[:, j], p[:, k] = U.ravel(), V.ravel(), sgn * (hx, hy, hz)[k]
            out.append(p)
    return np.unique(np.vstack(out).round(5), axis=0)


def _cyl_pts(r, hl, h):
    n = max(12, int(math.ceil(2 * math.pi * r / h)))
    ang = np.linspace(0, 2 * math.pi, n, endpoint=False)
    zs = np.linspace(-hl, hl, max(2, int(math.ceil(2 * hl / h)) + 1))
    side = np.stack([np.tile(r * np.cos(ang), len(zs)), np.tile(r * np.sin(ang), len(zs)), np.repeat(zs, n)], 1)
    caps = []
    for rho in np.linspace(0, r, max(2, int(math.ceil(r / h)) + 1)):
        k = max(1, int(math.ceil(2 * math.pi * rho / h)))
        a = np.linspace(0, 2 * math.pi, k, endpoint=False)
        for z in (-hl, hl):
            caps.append(np.stack([rho * np.cos(a), rho * np.sin(a), np.full(k, z)], 1))
    return np.vstack([side] + caps)


def _geom_pts(m, g):
    s = m.geom_size[g] * 1000.0
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
        return _box_pts(s[0], s[1], s[2], SAMPLE)
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER:
        return _cyl_pts(s[0], s[1], SAMPLE)
    raise ValueError(f"{m.geom(g).name}: 상자·원기둥만")


def build_model(P, A):
    """여유 계산 모델: 구조 부품(몸통 속 부품 뺌), 폰은 가장 큰 외곽(설계·충돌 기준)."""
    parts = [p for p in A["parts"] if p.kind not in HIDDEN]
    return cad_scene.mjcf_model(P, A, parts, "stage35_skeleton"), {p.name: p for p in parts}


def pose_sets(P, m):
    """[(이름, {관절: °}, 묶음)] — 묶음: in(범위 안·꼭 써야 하는 자세·보행: 같은 사슬·몸통 상대), stop(정지턱까지),
    req(꼭 써야 하는 자세·보행: 다른 팔·다리도 센다)."""
    out = [("0° 자세", {}, "zero")]
    margin = P.stage2_checks.stop_margin
    jobs = [(m.joint(i).name, {}) for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE]
    jobs += [(j, dict(base)) for j, base in P.sweep.contexts.items()]
    for name, base in jobs:
        lo, hi = np.degrees(m.jnt_range[m.joint(name).id])
        b0 = base.get(name, 0.0)
        for end in (lo, hi):
            n = int(math.ceil(abs(end - b0) / STEP))
            for k in range(n + 1):
                a = b0 + (end - b0) * k / max(n, 1)
                out.append((f"{name} {a:+.0f}°" + (" (" + ", ".join(f"{j} {v:+.0f}°" for j, v in base.items()) + ")" if base else ""),
                            {**base, name: float(a)}, "in"))
            sgn = 1 if end > b0 else -1
            for k in range(1, int(margin) + 1):
                a = end + sgn * k
                out.append((f"{name} {a:+.0f}° (정지턱 쪽)", {**base, name: float(a)}, "stop"))
    for nm in P.stage21_poses.needed:
        src = P.stage21_poses if nm in P.stage21_poses else P.stage2_poses
        out.append((f"자세 {nm}", {k: float(v) for k, v in src[nm].items()}, "req"))
    g = P.stage21_poses.gait_grid
    for hp in np.arange(g.hip_pitch[0], g.hip_pitch[1] + 1e-9, g.hip_pitch[2]):
        for kn in np.arange(g.knee[0], g.knee[1] + 1e-9, g.knee[2]):
            ank = -(hp + kn)
            if ank < g.ankle_min:
                continue
            q = {}
            for s in ("l", "r"):
                q.update({f"{s}_hip_pitch": float(hp), f"{s}_knee": float(kn), f"{s}_ankle_pitch": float(ank)})
            out.append((f"보행 격자 고관절 {hp:+.0f}° 무릎 {kn:.0f}°", q, "req"))
    z = np.load(ROOT / "software" / "sim" / "collision" / "gait_poses.npz", allow_pickle=True)
    J = [str(j) for j in z["joints"]]
    for k in range(0, len(z["poses"]), WALK_EVERY):
        lab = str(z["labels"][k])
        out.append((f"보행 {lab.rsplit('_', 1)[0]}", {j: float(v) / 100.0 for j, v in zip(J, z["poses"][k])}, "req"))
    return out


def _filters(P, A, lift):
    """같은 몸체를 나누는 거름(world 점 → 참·거짓). 손/아래팔 = 아래팔 아랫판 아랫면, 무릎/정강이 = 무릎 서보 상자 아랫면,
    몸통 = 상자(torso.layout — 어깨 서보 받침·어깨 막이는 '같은 몸체'), 발판/세움판 = 발판 윗면."""
    from cad.parts import torso as torso_mod
    F = A["frames"]
    sw, _, _, _, b = servo_dims(P)
    eps = P.stop_fillet.eps
    hand_top = F["z_el"] - b - P.frame.plate + lift
    knee_split = F["knee"] - sw / 2 - P.shin.bottom_gap - P.frame.plate + lift
    T = torso_mod.layout(P, F)
    plate_top = F["sole"] + P.foot.sole_pad + P.skeleton.foot_plate + lift
    return {"hand": lambda p: p[:, 2] <= hand_top + eps, "forearm": lambda p: p[:, 2] >= hand_top - eps,
            "knee": lambda p: p[:, 2] >= knee_split - eps, "shin": lambda p: p[:, 2] < knee_split - eps,
            "torso_box": lambda p: (np.abs(p[:, 1]) <= T["hw"] + eps) & (p[:, 2] <= T["zt"] + lift + eps),
            "shoulder_side": lambda p: p[:, 1] > T["hw"] + eps,
            "foot_plate": lambda p: p[:, 2] <= plate_top + eps, "foot_upright": lambda p: p[:, 2] > plate_top + eps}


def _setup(P, A):
    """모델·부위·점(프로세스마다 한 번)."""
    from sim.scripts import sweep2
    m, parts = build_model(P, A)
    d = mujoco.MjData(m)
    mujoco.mj_kinematics(m, d)
    lift = float(d.xpos[m.body("base_link").id][2] * 1000.0)
    names = [m.geom(g).name.split("__")[0] for g in range(m.ngeom)]
    body_of = m.geom_bodyid.copy()
    gpts = [_geom_pts(m, g) for g in range(m.ngeom)]
    rb_ = np.array([float(np.linalg.norm(m.geom_size[g])) * 1000.0 for g in range(m.ngeom)])
    # 0° 자세 world(mm) 점
    def world(g):
        return gpts[g] @ (d.geom_xmat[g].reshape(3, 3).T) + d.geom_xpos[g] * 1000.0
    filt = _filters(P, A, lift)
    regions = []
    for key, ko, body, pnames, fkey in REGIONS:
        bid = m.body(body).id
        gs = [g for g in range(m.ngeom) if body_of[g] == bid and names[g] in pnames]
        pts = np.vstack([world(g) for g in gs])
        if fkey:
            pts = pts[filt[fkey](pts)]
        lo, hi = pts.min(0), pts.max(0)
        x0 = d.xpos[bid] * 1000.0
        cls = {c: sweep2.classify((body, m.body(c).name)) for c in range(1, m.nbody)}
        # 같은 몸체 다른 부품(움직이지 않음 — 0° 자세 한 번). 나눈 부위는 거름 밖 나머지도 '같은 몸체'로
        same = [g for g in range(m.ngeom) if body_of[g] == bid and g not in gs and parts[names[g]].kind not in HIDDEN]
        if fkey:
            same += list(gs)
        nb = {int(m.body_parentid[bid])} | {c for c in range(m.nbody) if int(m.body_parentid[c]) == bid}   # 관절로 바로 이어진 몸체
        regions.append({"key": key, "ko": ko, "body": body, "bid": bid, "lo": lo, "hi": hi, "x0": x0, "cls": cls,
                        "same": same, "own": gs, "fkey": fkey, "nb": nb})
    obst = [g for g in range(m.ngeom) if parts[names[g]].kind not in HIDDEN]
    return m, d, names, body_of, gpts, rb_, regions, obst, lift


class Acc:
    """부위·면·묶음마다 칸 최솟값과 그때 자세·부품."""

    def __init__(self, regions):
        self.v = {}
        for r in regions:
            for a, s, _ in DIRS:
                u, w = [q for q in range(3) if q != a]
                nu = max(1, int(math.ceil((r["hi"][u] - r["lo"][u]) / CELL)))
                nw = max(1, int(math.ceil((r["hi"][w] - r["lo"][w]) / CELL)))
                for bucket in ("in", "stop", "req", "same", "zero", "far"):
                    self.v[(r["key"], a, s, bucket)] = [np.full((nu, nw), np.inf), np.full((nu, nw), -1, int),
                                                        np.full((nu, nw), -1, int)]

    def merge(self, other):
        for k, (bv, bp, bg) in other.v.items():
            v, p, g = self.v[k]
            better = bv < v
            v[better], p[better], g[better] = bv[better], bp[better], bg[better]


def _face_update(acc, r, q, gidx, pose_id, bucket):
    """q: 부위 0° 자세 좌표 점(N×3), gidx: 점마다 geom. 면 6개 칸 최솟값 갱신."""
    lo, hi = r["lo"], r["hi"]
    for a, s, _ in DIRS:
        u, w = [k for k in range(3) if k != a]
        f = hi[a] if s > 0 else lo[a]
        dist = s * (q[:, a] - f)
        ok = ((dist >= -FLUSH) & (dist <= S_MAX) & (q[:, u] > lo[u] + FLUSH) & (q[:, u] < hi[u] - FLUSH)
              & (q[:, w] > lo[w] + FLUSH) & (q[:, w] < hi[w] - FLUSH))      # 면 가장자리 선에만 닿는 이웃(면 밖)은 빼고
        if not ok.any():
            continue
        dd, qq, gg = np.maximum(dist[ok], 0.0), q[ok], gidx[ok]   # 면과 같은 평면(맞닿음)은 0
        v, p, g = acc.v[(r["key"], a, s, bucket)]
        iu = np.minimum(((qq[:, u] - lo[u]) / CELL).astype(int), v.shape[0] - 1)
        iw = np.minimum(((qq[:, w] - lo[w]) / CELL).astype(int), v.shape[1] - 1)
        flat = iu * v.shape[1] + iw
        order = np.lexsort((dd, flat))
        first = np.ones(len(order), bool)
        first[1:] = flat[order][1:] != flat[order][:-1]
        sel = order[first]
        cells, vals = flat[sel], dd[sel]
        vf, pf, gf = v.reshape(-1), p.reshape(-1), g.reshape(-1)
        better = vals < vf[cells]
        vf[cells[better]] = vals[better]
        pf[cells[better]] = pose_id
        gf[cells[better]] = gg[sel][better]


def _work(chunk):
    P = load()
    A = rb.assembly(P)
    m, d, names, body_of, gpts, rb_, regions, obst, lift = _setup(P, A)
    acc = Acc(regions)
    for pose_id, angles, bucket in chunk:
        d.qpos[:] = m.qpos0
        for j, v in angles.items():
            d.qpos[m.jnt_qposadr[m.joint(j).id]] = math.radians(v)
        mujoco.mj_kinematics(m, d)
        gx = d.geom_xpos * 1000.0
        gR = d.geom_xmat.reshape(-1, 3, 3)
        for r in regions:
            bid = r["bid"]
            xB, RB = d.xpos[bid] * 1000.0, d.xmat[bid].reshape(3, 3)
            lo, hi = r["lo"] - S_MAX, r["hi"] + S_MAX
            qs, gi = [], []
            for g in obst:
                if body_of[g] == bid:
                    continue
                c = r["cls"][body_of[g]]
                if bucket in ("req", "zero") or c in ("same", "torso"):
                    pass
                else:
                    continue
                cg = RB.T @ (gx[g] - xB) + r["x0"]
                dout = np.linalg.norm(np.maximum(0, np.maximum(lo - cg, cg - hi)))
                if dout > rb_[g]:
                    continue
                M = RB.T @ gR[g]
                qs.append(gpts[g] @ M.T + cg)
                gi.append(np.full(len(gpts[g]), g))
            if not qs:
                continue
            q, gidx = np.vstack(qs), np.concatenate(gi)
            if bucket != "stop":     # 이웃 링크(관절로 바로 이어진 몸체) 말고 — 덮개가 부풀 수 있는 거리
                far = np.array([body_of[g] not in r["nb"] for g in gidx])
                if far.any():
                    _face_update(acc, r, q[far], gidx[far], pose_id, "far")
            if bucket in ("req", "zero"):
                # 다른 팔·다리는 req에서만, 같은 사슬·몸통 상대는 in에도(req 자세는 범위 안). zero = 0° 자세(늘 붙은 곳 찾기)
                hard = np.array([r["cls"][body_of[g]] in ("same", "torso") for g in gidx])
                _face_update(acc, r, q, gidx, pose_id, "req")
                if bucket == "zero":
                    _face_update(acc, r, q, gidx, pose_id, "zero")
                if hard.any():
                    _face_update(acc, r, q[hard], gidx[hard], pose_id, "in")
            else:
                _face_update(acc, r, q, gidx, pose_id, bucket)
    return acc.v


def same_body(P, A, regions_acc_keys=None):
    """같은 몸체 다른 부품(0° 자세 한 번)."""
    m, d, names, body_of, gpts, rb_, regions, obst, lift = _setup(P, A)
    acc = Acc(regions)
    mujoco.mj_kinematics(m, d)
    for r in regions:
        if not r["same"]:
            continue
        qs, gi = [], []
        filt = _filters(P, A, lift)
        for g in r["same"]:
            p = gpts[g] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g] * 1000.0
            if r["fkey"] and g in r["own"]:
                p = p[~filt[r["fkey"]](p)]
            qs.append(p)
            gi.append(np.full(len(p), g))
        _face_update(acc, r, np.vstack(qs), np.concatenate(gi), -1, "same")
    return acc


def clearance(P, A, t0):
    m, _ = build_model(P, A)
    poses = pose_sets(P, m)
    _log(t0, f"자세 {len(poses)}개(in {sum(b == 'in' for *_, b in poses)}, stop {sum(b == 'stop' for *_, b in poses)}, "
             f"req {sum(b == 'req' for *_, b in poses)})")
    items = [(i, a, b) for i, (_, a, b) in enumerate(poses)]
    chunks = [items[k::JOBS] for k in range(JOBS)]
    total = same_body(P, A)
    with ProcessPoolExecutor(JOBS) as ex:
        for v in ex.map(_work, chunks):
            part = Acc.__new__(Acc)
            part.v = v
            total.merge(part)
    _log(t0, "여유 계산")
    return poses, total


# ================================================================ 요약
def _side_dir(r, a, s):
    if a == 0:
        return "앞" if s > 0 else "뒤"
    if a == 2:
        return "위" if s > 0 else "아래"
    if r["body"] in ("base_link", "neck", "head") and not r["key"].startswith(("shoulder", "hip")):
        return "왼쪽 옆" if s > 0 else "오른쪽 옆"
    return "바깥" if s > 0 else "안쪽"


def _where(r, a, iu, iw, shape):
    """칸 위치를 말로(면 위 두 축 셋으로 나눔)."""
    u, w = [k for k in range(3) if k != a]
    words = []
    for ax, i, n in ((u, iu, shape[0]), (w, iw, shape[1])):
        t = (i + 0.5) / n
        k = 0 if t < 1 / 3 else (1 if t < 2 / 3 else 2)
        if ax == 2:
            words.append(("아래쪽", "가운데 높이", "위쪽")[k])
        elif ax == 0:
            words.append(("뒤쪽", "앞뒤 가운데", "앞쪽")[k])
        else:
            if r["body"] in ("base_link", "neck", "head") and not r["key"].startswith(("shoulder", "hip")):
                words.append(("오른쪽", "좌우 가운데", "왼쪽")[k])
            else:
                words.append(("안쪽", "안팎 가운데", "바깥쪽")[k])
    return " · ".join(words)


def part_ko(name):
    side = ""
    if name[:2] in ("l_", "r_"):
        side, name = SIDE_KO[name[0]] + " ", name[2:]
    return side + PART_KO.get(name, name)


def pose_ko(label):
    out = label
    for s in ("l", "r"):
        for j, ko in JOINT_KO.items():
            out = out.replace(f"{s}_{j}", f"{SIDE_KO[s]} {ko}")
    for j, ko in JOINT_KO.items():
        out = out.replace(j, ko)
    return out


def _face_view(a, sgn, grid):
    """면 칸 배열(축 u, w 순서) → 바깥에서 본 그림 배열(행 = 위→아래, 열 = 왼→오른). u, w = 면 축이 아닌 두 축(작은 번호 먼저)."""
    g = np.asarray(grid)
    if a == 0:          # 앞·뒤: u = y, w = z. 앞은 +y가 오른쪽, 뒤는 +y가 왼쪽
        img = g.T[::-1]
        return img if sgn > 0 else img[:, ::-1]
    if a == 1:          # 옆: u = x, w = z. +y 면(왼쪽 옆)은 앞이 왼쪽, −y 면은 앞이 오른쪽
        img = g.T[::-1]
        return img[:, ::-1] if sgn > 0 else img
    # 위·아래: u = x, w = y. 위는 앞이 아래·+y 오른쪽, 아래는 앞이 위·+y 오른쪽
    return g if sgn > 0 else g[::-1]


def summarize(P, A, poses, acc):
    """부위·방향마다: 덮개를 올릴 수 있는 넓이(거리 ≥ 틈 + 벽인 칸), 그 넓이에서 보통 남는 여유(중앙값), 늘 막힌 곳(0° 자세에서
    이미 틈 + 벽보다 가까운 칸)을 뺀 곳에서 움직일 때 가장 가까이 오는 것(거리·어디·자세·상대), 막힌 넓이의 주된 상대."""
    m, d, names, body_of, gpts, rb_, regions, obst, lift = _setup(P, A)
    gap, wall = P.stop_check.servo_gap_min, P.print.min_wall_shell      # 덮개 벽 = 외피 최소(9장 1.2)
    need = gap + wall
    rows = []
    for r in regions:
        dirs = []
        for a, s, _ in DIRS:
            V = {b: acc.v[(r["key"], a, s, b)] for b in ("in", "stop", "req", "same", "zero")}
            comb = np.minimum(np.minimum(V["in"][0], V["req"][0]), V["same"][0])
            zero = np.minimum(V["zero"][0], V["same"][0])
            ground = r["key"] == "foot" and a == 2 and s < 0       # 발바닥 = 땅(덮개 없음)
            if ground:
                comb, zero = np.zeros_like(comb), np.zeros_like(zero)
            free = comb >= need
            frac = float(free.mean())
            room = np.clip(comb - gap, 0, S_MAX - gap)
            med_free = float(np.median(room[free])) if free.any() else None
            # 움직일 때만 가까워지는 곳: 0° 자세에서는 덮개가 들어가는(zero ≥ need) 칸 가운데 가장 가까운 칸
            movable = zero >= need
            best = None
            if movable.any():
                cm = np.where(movable, comb, np.inf)
                i = int(np.argmin(cm))
                if math.isfinite(cm.flat[i]):
                    iu, iw = np.unravel_index(i, comb.shape)
                    src = min(("in", "req", "same"), key=lambda b: V[b][0].flat[i])
                    pid, gid = int(V[src][1].flat[i]), int(V[src][2].flat[i])
                    stop = np.where(movable, V["stop"][0], np.inf)
                    js = int(np.argmin(stop))
                    best = {"d": float(cm.flat[i]), "where": _where(r, a, iu, iw, comb.shape),
                            "pose": "0° 자세(같은 몸체)" if src == "same" else pose_ko(poses[pid][0]),
                            "part": part_ko(names[gid]),
                            "stop_d": float(stop.flat[js]) if math.isfinite(stop.flat[js]) else None,
                            "stop_pose": pose_ko(poses[int(V["stop"][1].flat[js])][0]) if math.isfinite(stop.flat[js]) else None,
                            "stop_part": part_ko(names[int(V["stop"][2].flat[js])]) if math.isfinite(stop.flat[js]) else None}
            # 막힌 칸의 주된 상대
            blk = ~free
            blockers = {}
            if blk.any():
                for i in np.flatnonzero(blk.ravel()):
                    src = min(("in", "req", "same"), key=lambda b: V[b][0].flat[i])
                    gid = int(V[src][2].flat[i])
                    if gid < 0:
                        continue
                    nm = part_ko(names[gid]) + (" (같은 몸체)" if src == "same" else "")
                    blockers[nm] = blockers.get(nm, 0) + 1
            if ground:
                blockers = {"땅(발바닥)": comb.size}
            top = sorted(blockers.items(), key=lambda kv: -kv[1])[:2]
            Vf = acc.v[(r["key"], a, s, "far")]
            ff = np.where(free, Vf[0], np.inf)
            k = int(np.argmin(ff))
            far_free = None
            if math.isfinite(ff.flat[k]):
                ku, kw = np.unravel_index(k, ff.shape)
                far_free = {"d": float(ff.flat[k]), "where": _where(r, a, ku, kw, ff.shape),
                            "pose": pose_ko(poses[int(Vf[1].flat[k])][0]), "part": part_ko(names[int(Vf[2].flat[k])])}
            dirs.append({"_comb": comb, "far_free": far_free, "dir": _side_dir(r, a, s), "axis": a, "sign": s, "cells": list(comb.shape),
                         "cover_frac": frac, "room_med": med_free, "closest": best,
                         "blockers": [(k, round(v / comb.size, 2)) for k, v in top],
                         "map": np.round(np.where(np.isfinite(room), room, S_MAX - gap), 1).tolist(),
                         "view": np.round(_face_view(a, s, np.where(np.isfinite(room), room, S_MAX - gap)), 1).tolist()})
        coverable = [x for x in dirs if x["cover_frac"] >= 0.5]
        cands = [x for x in coverable if x["closest"] is not None]
        best = min(cands, key=lambda x: x["closest"]["d"], default=None)
        # 이웃 링크 말고 가장 가까운 부품(덮개를 올릴 수 있는 방향에서)
        far_best = None
        cand = [dict(x["far_free"], dir=x["dir"]) for x in coverable if x["far_free"] is not None]
        far_free = min(cand, key=lambda c: c["d"], default=None)
        for x in dirs:
            x.pop("_comb", None)
        rows.append({"key": r["key"], "ko": r["ko"], "body": r["body"],
                     "bbox_cad": {"lo": (r["lo"] - [0, 0, lift]).round(1).tolist(), "hi": (r["hi"] - [0, 0, lift]).round(1).tolist()},
                     "dirs": dirs, "coverable": [x["dir"] for x in coverable],
                     "closest": None if best is None else {"dir": best["dir"], **best["closest"]}, "far": far_best,
                     "far_free": far_free})
    return rows


LINK_KO = {"neck": "목(팬 뒤)", "head": "머리(틸트 뒤)", "base_link": "몸통", "l_shoulder": "어깨 브래킷", "l_upper_arm": "위팔",
           "l_forearm": "아래팔", "l_hip_yaw_link": "고관절 요 링크", "l_hip_roll_link": "고관절 롤 링크", "l_thigh": "허벅지",
           "l_shin": "정강이", "l_ankle_link": "발목 링크", "l_foot": "발"}


def _r(v):
    return f"{S_MAX - 1:.0f}+" if v is None or v >= S_MAX - 1.05 else f"{v:.1f}"


def tables_md(P, rows) -> str:
    gap = P.stop_check.servo_gap_min
    L = []
    L.append("| 부위 | 덮개가 붙을 링크 | 덮개를 올릴 수 있는 방향(면 넓이 50% 이상) · 보통 여유 mm | 덮개 자리에서 이웃 링크 말고 가장 가까운 부품: 거리 mm | 방향 · 어디 | 자세 | 상대 부품 | 여유 mm (거리 − 1.0) |")
    L.append("| --- | --- | --- | --- | --- | --- | --- | --- |")
    for r in rows:
        cov = ", ".join(f"{x['dir']} {_r(x['room_med'])}" for x in r["dirs"] if x["cover_frac"] >= 0.5) or "없음"
        c = r.get("far_free")          # 덮개를 올릴 수 있는 칸에서(막힌 칸은 지도에)
        link = LINK_KO.get(r["body"], r["body"])
        if c is None:
            L.append(f"| {r['ko']} | {link} | {cov} | {S_MAX - 1:.0f}+ (가까이 오는 것 없음) | — | — | — | {S_MAX - 1:.0f}+ |")
            continue
        L.append(f"| {r['ko']} | {link} | {cov} | {c['d']:.1f} | {c['dir']} · {c['where']} | {c['pose']} | {c['part']} | "
                 f"{max(c['d'] - gap, 0):.1f} |")
    L.append("")
    L.append("| 부위 | 앞 | 뒤 | 바깥(왼쪽 옆) | 안쪽(오른쪽 옆) | 위 | 아래 |")
    L.append("| --- | --- | --- | --- | --- | --- | --- |")
    for r in rows:
        cells = []
        for x in r["dirs"]:
            pct = int(round(x["cover_frac"] * 100))
            cells.append("막힘" if pct == 0 else f"{pct}% · {_r(x['room_med'])}")
        L.append(f"| {r['ko']} | " + " | ".join(cells) + " |")
    L.append("")
    L.append("| 부위 | 방향 | 덮개 넓이 | 보통 여유 mm | 덮개 자리에서 이웃 링크 말고 가장 가까이: mm · 어디 · 자세 · 상대 | 막힌 곳의 주된 상대(면 넓이 비율) |")
    L.append("| --- | --- | --- | --- | --- | --- |")
    for r in rows:
        for x in r["dirs"]:
            c = x["far_free"]
            cs = (f"{S_MAX - 1:.0f}+" if x["cover_frac"] > 0 else "—") if c is None else \
                f"{c['d']:.1f} · {c['where']} · {c['pose']} · {c['part']}"
            bl = ", ".join(f"{k} {int(v * 100)}%" for k, v in x["blockers"]) or "—"
            med = _r(x["room_med"]) if x["cover_frac"] > 0 else "—"
            L.append(f"| {r['ko']} | {x['dir']} | {int(round(x['cover_frac'] * 100))}% | {med} | {cs} | {bl} |")
    return "\n".join(L) + "\n"


ROOM_BINS = [0.0, 1.2, 3.0, 6.0, 10.0, 20.0]    # 여유 지도 칸 색 경계(mm): 막힘 · 벽만 · … · 20 이상


def map_figure(P, rows, path):
    """부위 × 방향 여유 지도(같은 축척 — 칸 CELL mm). 각 그림은 그 면을 바깥에서 본 모양."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import BoundaryNorm, ListedColormap
    from matplotlib import font_manager
    fs = [f for f in font_manager.fontManager.ttflist if f.name == "Noto Sans CJK KR"]
    if fs:
        plt.rcParams["font.family"] = "Noto Sans CJK KR"
    # 막힘 = 회색, 여유는 한 색(파랑) 옅음 → 짙음
    colors = ["#c9c9c9", "#dbe8f6", "#b3d0ee", "#7fb0e0", "#4a87c9", "#1f5fa8"]
    cmap = ListedColormap(colors)
    norm = BoundaryNorm(ROOM_BINS + [S_MAX], cmap.N)
    mm_per_in = 55.0
    col_w = [max(max(len(x["view"][0]) for x in [r["dirs"][k] for r in rows]) * CELL / mm_per_in, 0.6) for k in range(6)]
    row_h = [max(max(len(x["view"]) for x in r["dirs"]) * CELL / mm_per_in, 0.45) for r in rows]
    lab_w, pad, top_h = 2.6, 0.25, 0.9
    W = lab_w + sum(col_w) + pad * 7
    H = top_h + sum(row_h) + pad * (len(rows) + 1) + 0.9
    fig = plt.figure(figsize=(W, H), dpi=110)
    heads = ["앞", "뒤", "바깥(왼쪽 옆)", "안쪽(오른쪽 옆)", "위(앞이 아래)", "아래(앞이 위)"]
    x = lab_w + pad
    for k in range(6):
        fig.text((x + col_w[k] / 2) / W, 1 - (top_h * 0.6) / H, heads[k], ha="center", va="center", fontsize=11)
        x += col_w[k] + pad
    y = top_h
    for r, rh in zip(rows, row_h):
        fig.text(0.1 / W, 1 - (y + rh / 2) / H, r["ko"], ha="left", va="center", fontsize=10)
        x = lab_w + pad
        for k, dd in enumerate(r["dirs"]):
            img = np.asarray(dd["view"])
            h_in, w_in = img.shape[0] * CELL / mm_per_in, img.shape[1] * CELL / mm_per_in
            ax = fig.add_axes([(x + (col_w[k] - w_in) / 2) / W, 1 - (y + (rh + h_in) / 2) / H, w_in / W, h_in / H])
            ax.imshow(img, cmap=cmap, norm=norm, interpolation="nearest", aspect="equal")
            ax.set_xticks([]), ax.set_yticks([])
            for sp in ax.spines.values():
                sp.set_linewidth(0.6)
                sp.set_color("#666666")
            x += col_w[k] + pad
        y += rh + pad
    # 범례
    labels = ["막힘(덮개 못 둠: 거리 < 틈 1.0 + 벽 1.2)", "1.2~3", "3~6", "6~10", "10~20", f"20 이상(최대 {S_MAX - 1:.0f})"]
    from matplotlib.patches import Patch
    fig.legend(handles=[Patch(facecolor=c, edgecolor="#666666", label=l) for c, l in zip(colors, labels)],
               loc="lower center", ncol=6, fontsize=9, frameon=False, title="여유(mm) = 다른 부품까지 거리 − 1.0", title_fontsize=9)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--renders", action="store_true", help="렌더만")
    ap.add_argument("--color", action="store_true", help="실제 색 정면·3/4 앞(그림자 없음/있음)만")
    ap.add_argument("--cached", action="store_true", help="여유 계산은 지난 값(CACHE)으로 요약·그림만")
    args = ap.parse_args()
    t0 = time.time()
    P = load()
    A = rb.assembly(P)
    FIG.mkdir(parents=True, exist_ok=True)
    if args.color:
        for k, img in color_renders(P, A).items():
            render.save_png(img, FIG / f"skeleton_{k}.png")
            _log(t0, f"skeleton_{k}.png {img.shape[1]} × {img.shape[0]}")
        return
    parts, solids, views = renders(P, A)
    for v, (img, info) in views.items():
        render.save_png(img, FIG / f"skeleton_{v}.png")
    D = dims_values(P, A, solids)
    for v in ("front", "side"):
        img, info = views[v]
        dims_figure(img, info, v, D, FIG / f"skeleton_{v}_dims.png")
    sizes = {v: list(info["size"]) for v, (_, info) in views.items()}
    _log(t0, f"렌더 {sizes}")
    out = {"ppm": PPM, "sizes": sizes, "dims": D, "pose": walk_pose(P)}
    if not args.renders:
        if args.cached:
            m, _ = build_model(P, A)
            poses = pose_sets(P, m)
            z = np.load(CACHE, allow_pickle=True)
            acc = Acc.__new__(Acc)
            acc.v = z["v"].item()
        else:
            poses, acc = clearance(P, A, t0)
            np.savez_compressed(CACHE, v=np.array(acc.v, dtype=object))
        rows = summarize(P, A, poses, acc)
        out["regions"] = rows
        out["settings"] = {"cell": CELL, "sample": SAMPLE, "s_max": S_MAX, "step": STEP, "walk_every": WALK_EVERY,
                           "n_poses": len(poses), "gap": P.stop_check.servo_gap_min}
        TABLES.parent.mkdir(parents=True, exist_ok=True)
        TABLES.write_text(tables_md(P, rows), encoding="utf-8")
        map_figure(P, rows, FIG / "clearance_map.png")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, ensure_ascii=False, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)),
                   encoding="utf-8")
    _log(t0, f"{OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
