"""사서 쓰는 부품의 외곽 형상을 STEP으로 내보내고, 제자리에서 다른 부품과 겹치지 않는지 본다(params v0.17).

    python -m cad.bought            # out/step/bought/*.step + README.md(자리 표) + 겹침 검사
    python -m cad.bought check      # 겹침 검사만(영점 자세, 다 조립한 상태)
    python -m cad.bought figures    # docs/reports/bought/compare.png(상자 → 외곽 형상), shapes.png
    python -m cad.bought measure    # 공식 파일(OpenCR STEP, XIAO 3D 모델)·사용자가 준 충전 모듈 모델에서 다시 재어 params 값과 견준다(vendor/ 파일이 있을 때)

형상은 cad/parts/bought.py(제 좌표계), 자리는 cad/parts/torso.py bought_locations. 세부 부품(칩·저항·핀·선)은 그리지 않는다.
제 좌표계 파일은 사용자의 CAD에서 구매 부품 자리 잡기에 쓰고, bought_in_place.step은 로봇 좌표(base_link 영점 자세) 그대로다.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

from cad import ROOT
from cad.params import load

OUT = ROOT / "out" / "step" / "bought"
TOL_MM3 = 0.05                      # 이보다 작은 겹침은 수치 오차로 본다(cad/assembly51의 0.5보다 엄격하게)
TOL_THIN = 0.02                     # 겹친 조각의 가장 얇은 쪽이 이보다 얇으면 맞닿은 면의 수치 오차로 본다(mm)

# 이름 → (파일 이름, 한글 이름, 근거, 제 좌표계)
INFO = {
    "opencr": ("opencr_outline.step", "OpenCR 1.0",
               "ROBOTIS 공식 STEP REV H에서 잰 기판(105 × 75 × 1.65, 모서리 R2, 구멍 Ø4 네 개)과 부품 44개의 범위 상자",
               "공식 STEP과 같다: x = 75 쪽(+x가 TTL·RS485 포트 긴 변), y = 105 쪽, z = 0이 부품 면"),
    "battery": ("battery_pack_3s1p.step", "배터리 팩 3S1P",
                "Molicel P28A 데이터시트 최대 치수(Ø18.6 × 65.2) + 팩 주문 그림: 1열 3단, 둘레 여유 0.5, 맨 위 BMS 자리 8",
                "원점 = 셀 칸 가운데, x 두께(로봇 앞뒤)·y 셀 축(좌우)·z 위"),
    "power_hub": ("power_hub_perfboard.step", "전원 허브(만능기판)",
                  "허브 배치(docs/assembly/hub.yaml): 26 × 9 구멍 기판, JST B3B-EH-A 7(데이터시트 3.8 × 10 × 6), XIAO 소켓 2줄, 핀 헤더 2",
                  "원점 = 기판 가운데·부품 면, X 오른쪽(부품 면을 볼 때)·Y 위·Z 부품 면 바깥"),
    "xiao": ("xiao_esp32s3_outline.step", "XIAO ESP32S3",
             "Seeed 공식 3D 모델(XIAO-ESP32S3 v2.step)에서 잰 기판(20.955 × 17.78 × 1.25, R1.905)·USB-C·차폐 캔",
             "원점 = 핀 두 줄의 가운데·기판 아랫면, +X가 USB-C 쪽·Z 부품 면 바깥"),
    "charger": ("charger_ip2369_outline.step", "충전 모듈 IP2369",
                "사용자가 준 GrabCAD 모델(EasyEDA Pro 내보내기)에서 잰 기판(37.97 × 27.97 × 1.6, 구멍 Ø2.5 셋)·USB-C·인덕터·콘덴서 6 — 판매처 사진의 보드와 같은 배치",
                "원점 = 기판 가운데·아랫면, +x가 인덕터 쪽(USB-C가 −x 끝)·z 부품 면 쪽"),
}
CHARGER_FIT = "charger_ip2369_fit_40x37.step"      # 판매처 표기 크기(charger.size의 길이 × 폭)에 맞춰 자리만 비례해 늘린 판 — 로봇에는 넣지 않는다
# 형상을 새로 만들지 않은 것(이미 정밀 형상이거나 근거가 없어 자리값인 것) — in_place 파일과 표에만 넣는다
OTHERS = {
    "switch_module": ("스위치 모듈 Pololu #2813", "Pololu 공식 STEP 그대로(vendor/pololu — 저장소에는 넣지 않는다)"),
    "magsafe_ring": ("MagSafe 링 모듈", "제품 이름의 치수(Ø56 / Ø46 × 2.5) — 실측 전"),
    "head_friction_pad": ("받침판 마찰 패드", "설계 값(받침판 지름, 두께 1.0)"),
    "head_rest_pads": ("아래 받침 패드", "설계 값(12 × 18 × 2.0 두 개)"),
    "phone": ("폰(가장 큰 대상 외곽)", "설계 외곽 175 × 85 × 16(모서리 R9) — 케이스를 씌운 1호기 폰 실측은 TBD"),
}


def _r(v, n=3):
    return [round(float(x), n) for x in v]


def local_solids(P) -> dict:
    from cad.parts import bought
    return {"opencr": bought.opencr(P), "battery": bought.battery(P), "power_hub": bought.hub(P), "xiao": bought.xiao(P),
            "charger": bought.charger(P)}


def locations(P) -> dict:
    from cad.assemblies import robot
    from cad.parts import torso
    return torso.bought_locations(P, robot.frames(P))


def placement_row(loc) -> dict:
    """Location → 원점과 세 축(base 좌표)."""
    from build123d import Plane
    pl = Plane(loc)
    return {"origin": _r(tuple(pl.origin)), "x": _r(tuple(pl.x_dir), 4), "y": _r(tuple(pl.y_dir), 4), "z": _r(tuple(pl.z_dir), 4)}


def _axis_ko(v) -> str:
    names = ("앞(+x)", "왼쪽(+y)", "위(+z)"), ("뒤(−x)", "오른쪽(−y)", "아래(−z)")
    for i, c in enumerate(v):
        if abs(c) > 0.999:
            return names[0 if c > 0 else 1][i]
    return str(v)


# ---------------------------------------------------------------- 겹침 검사

def overlap(a, b) -> float:
    """두 솔리드가 겹친 부피(mm³). 맞닿은 면에서 생기는 얇은 조각(가장 얇은 쪽 < TOL_THIN)은 세지 않는다."""
    try:
        c = a & b
    except Exception:  # noqa: BLE001 — OCC 불리언 실패는 겹침으로 적는다
        return float("inf")
    v = 0.0
    for s in (c.solids() if c is not None else []):
        bb = s.bounding_box()
        if min(bb.max.X - bb.min.X, bb.max.Y - bb.min.Y, bb.max.Z - bb.min.Z) >= TOL_THIN:
            v += float(s.volume)
    return v


def clashes(P=None, log=print) -> list:
    """다 조립한 영점 자세에서 사서 쓰는 부품의 형상이 다른 부품(출력물·서보·다른 구매 부품)과 겹치는 곳 [(부품, 상대, 부피 mm³)]."""
    from cad.assembly51 import Scene, link_locs, _bb, _bb_hit
    P = P or load()
    sc = Scene(P)
    T = link_locs(P, {})
    names = [n for n in list(INFO) + list(OTHERS) if n in sc.parts]
    placed = {n: sc.placed(n, T) for n in sc.parts if n != "electronics_misc"}
    bbs = {n: _bb(s) for n, s in placed.items()}
    out, seen = [], set()
    for a in names:
        for b in placed:
            if a == b or (b, a) in seen:
                continue
            seen.add((a, b))
            if not _bb_hit(bbs[a], bbs[b]):
                continue
            v = overlap(placed[a], placed[b])
            if v > TOL_MM3:
                out.append((a, b, round(v, 2)))
    for a, b, v in out:
        log(f"  겹침 {a} × {b}: {v} mm³")
    log(f"사서 쓰는 부품 {len(names)}개 × 나머지 {len(placed)}개 — 겹침 {len(out)}곳")
    return out


# ---------------------------------------------------------------- 내보내기

def export(log=print) -> dict:
    from build123d import Compound, export_step
    from cad.assemblies import robot
    P = load()
    OUT.mkdir(parents=True, exist_ok=True)
    loc = locations(P)
    solids = local_solids(P)
    rows = []
    for name, (fn, ko, basis, frame) in INFO.items():
        s = solids[name]
        s.label = name
        export_step(s, str(OUT / fn))
        bb = s.bounding_box()
        rows.append({"name": name, "ko": ko, "file": fn, "basis": basis, "frame": frame,
                     "lo": _r((bb.min.X, bb.min.Y, bb.min.Z)), "hi": _r((bb.max.X, bb.max.Y, bb.max.Z)),
                     "volume_mm3": round(float(s.volume), 1), "placement": placement_row(loc[name])})
        log(f"  {fn}: {rows[-1]['lo']} ~ {rows[-1]['hi']}")
    from cad.parts import bought
    ch = P.torso_parts.charger
    fit = bought.charger(P, board=tuple(ch.size)[:2])          # 판매처 표기 크기에 맞춘 판(참고용)
    fit.label = "charger_fit"
    export_step(fit, str(OUT / CHARGER_FIT))
    # 로봇 좌표 그대로: 새 형상 + 나머지 구매 부품(스위치 모듈은 공식 STEP이 있을 때만 그 모양)
    parts = {p.name: p for p in robot.part_list(P)}
    kids, other_rows = [], []
    for name in list(INFO) + list(OTHERS):
        s = parts[name].solid
        s.label = name
        kids.append(s)
        if name in OTHERS:
            bb = s.bounding_box()
            other_rows.append({"name": name, "ko": OTHERS[name][0], "basis": OTHERS[name][1],
                               "lo": _r((bb.min.X, bb.min.Y, bb.min.Z)), "hi": _r((bb.max.X, bb.max.Y, bb.max.Z))})
    export_step(Compound(children=kids, label="bought_in_place"), str(OUT / "bought_in_place.step"))
    meta = {"params": str(P.version), "parts": rows, "others": other_rows,
            "charger_fit": {"file": CHARGER_FIT, "board": _r(tuple(ch.size)[:2]), "model_board": _r(tuple(ch.model.board)[:2])}}
    (OUT / "placement.json").write_text(json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")
    (OUT / "README.md").write_text(readme(meta), encoding="utf-8")
    log(f"→ {OUT.relative_to(ROOT)}")
    return meta


def readme(meta: dict) -> str:
    out = ["# 사서 쓰는 부품의 외곽 STEP", "",
           f"`python -m cad.bought`가 만든다(params v{meta['params']}). 단위 mm. 세부 부품(칩·저항·핀·선)은 그리지 않았다.", "",
           "## 파일(부품마다 제 좌표계)", "",
           "| 부품 | 파일 | 크기(x × y × z) | 근거 | 좌표계 |", "| --- | --- | --- | --- | --- |"]
    for r in meta["parts"]:
        sz = " × ".join(f"{h - l:.2f}" for l, h in zip(r["lo"], r["hi"]))
        out.append(f"| {r['ko']} | `{r['file']}` | {sz} | {r['basis']} | {r['frame']} |")
    out += ["", "## 로봇 안 자리(base_link 영점 자세, 원점 = 좌우 고관절 피치 축 가운데)", "",
            "부품 파일을 불러와 원점을 아래 자리에 놓고 세 축을 표의 방향으로 돌리면 `bought_in_place.step`과 같아진다.", "",
            "| 부품 | 원점 x, y, z | 부품 +x가 보는 쪽 | 부품 +y | 부품 +z |", "| --- | --- | --- | --- | --- |"]
    for r in meta["parts"]:
        p = r["placement"]
        out.append(f"| {r['ko']} | {', '.join(f'{v:.2f}' for v in p['origin'])} | {_axis_ko(p['x'])} | {_axis_ko(p['y'])} | {_axis_ko(p['z'])} |")
    cf = meta["charger_fit"]
    out += ["", f"충전 모듈은 받은 모델의 크기({cf['model_board'][0]:g} × {cf['model_board'][1]:g}) 그대로다. 판매처 표기 크기({cf['board'][0]:g} × {cf['board'][1]:g})에 맞춰 "
            f"부품 자리만 비례해 늘린 판은 `{cf['file']}`에 따로 있다(로봇에는 넣지 않았다 — params `torso_parts.charger.board`를 바꾸면 그 모양이 들어간다).",
            "", "## 한 파일에 모은 것", "",
            "`bought_in_place.step` — 위 부품과 아래 부품을 로봇 좌표 그대로 넣었다(이름표가 붙은 솔리드).", "",
            "| 부품 | 차지하는 범위 x / y / z | 모양의 근거 |", "| --- | --- | --- |"]
    for r in meta["others"]:
        rng = " / ".join(f"{l:.1f} ~ {h:.1f}" for l, h in zip(r["lo"], r["hi"]))
        out.append(f"| {r['ko']} | {rng} | {r['basis']} |")
    out += ["", "형상이 없는 것: 퓨즈 홀더, 주 버튼·폰 감지 택트 스위치, XT30·MR30, 전선·서보 케이블, 인서트·핀·너트(질량과 구멍 자리로만 들어 있다).", ""]
    return "\n".join(out)


# ---------------------------------------------------------------- 그림

FIG = ROOT / "docs" / "reports" / "bought"
COLOR = {"opencr": (0.16, 0.45, 0.30, 1.0), "battery": (0.27, 0.45, 0.72, 1.0), "power_hub": (0.76, 0.60, 0.28, 1.0), "xiao": (0.22, 0.22, 0.25, 1.0),
         "switch_module": (0.55, 0.25, 0.55, 1.0), "charger": (0.60, 0.62, 0.66, 1.0)}


def figures(log=print) -> list:
    """보고서 그림: 상자(붙이는 상자)와 외곽 형상 견줌, 부품 네 개의 모양 → docs/reports/bought/."""
    from cad import figures as fg, render
    from cad.assemblies import robot
    from cad.parts.prim import union
    P = load()
    parts = {p.name: p for p in robot.part_list(P)}
    FIG.mkdir(parents=True, exist_ok=True)

    def shot(names, boxes: bool, view):
        items = [render.Item(n, union(pr.solid() for pr in parts[n].add) if boxes else parts[n].solid, COLOR[n]) for n in names]
        return render.render_view(items, view, (0, 0, 1), px=760)[0]

    back, front = ["opencr", "switch_module", "charger"], ["battery", "power_hub", "xiao"]
    panels = [(shot(back, True, (1.0, 0.55, 0.5)), "전 — OpenCR · 스위치 모듈 · 충전 모듈(앞에서 봄)", None),
              (shot(back, False, (1.0, 0.55, 0.5)), "후 — OpenCR · 충전 모듈이 기판 + 부품 덩어리로", None),
              (shot(front, True, (-1.0, 0.6, 0.55)), "전 — 배터리 · 전원 허브 · XIAO(뒤에서 봄)", None),
              (shot(front, False, (-1.0, 0.6, 0.55)), "후 — 감싼 팩 + BMS 자리, 허브 포트 · 소켓, 소켓 위로 뜬 XIAO", None)]
    out = [fg.panel_sheet(panels, FIG / "compare.png", "사서 쓰는 부품: 상자(전) → 도면 · 공식 STEP에서 잰 외곽 형상(후)", ncols=2,
                          note="전 = 붙이는 상자(설계 외곽 · 시뮬 질량 자리 — XIAO만 공식 치수로 바뀌었고 나머지는 그대로 둠). 후 = 그림 · 조립 검사 · STEP에 쓰는 모양. "
                               "스위치 모듈은 전부터 Pololu 공식 STEP이다. 충전 모듈의 상자는 예약 공간(판매처 표기 40 × 37 × 8)이다.")]
    sol = local_solids(P)
    ps = []
    for name, (fn, ko, _basis, _frame) in INFO.items():
        bb = sol[name].bounding_box()
        size = " × ".join(f"{v:g}" for v in _r((bb.max.X - bb.min.X, bb.max.Y - bb.min.Y, bb.max.Z - bb.min.Z), 2))
        img = render.render_view([render.Item(name, sol[name], COLOR[name])], (1.0, -0.8, 0.9), (0, 0, 1), px=760)[0]
        ps.append((img, f"{ko} — {size} mm\n{fn}", None))
    out.append(fg.panel_sheet(ps, FIG / "shapes.png", "STEP으로 내보낸 외곽 형상(부품마다 제 좌표계)", ncols=3))
    for p in out:
        log(f"  {Path(p).relative_to(ROOT) if p else p}")
    return out


# ---------------------------------------------------------------- 공식 파일에서 다시 재기

def measure_opencr(P=None, log=print) -> list:
    """공식 STEP REV H의 솔리드 범위를 params opencr.parts와 견준다 → 어긋난 것 목록(0.02 mm 넘게)."""
    from build123d import import_step
    from cad.parts import bought
    from cad.vendor import FILES
    P = P or load()
    path = next(ROOT / k for k in FILES if k.endswith("OpenCR_REVH.step"))
    if not path.exists():
        log(f"없음 {path.relative_to(ROOT)} — python -m cad.vendor fetch")
        return ["파일 없음"]
    boxes = []
    for s in import_step(str(path)).solids():
        bb = s.bounding_box()
        boxes.append((bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.min.Z, bb.max.Z))
    bad = []
    c = P.torso.controller
    usb = str(P.opencr.outline.usb)
    tol = TOL_THIN
    for name, b in bought.opencr_boxes(P):
        if name == usb:
            continue                                   # STEP에 솔리드가 없다(connectors 자리)
        if name.endswith("_tail"):                     # 납땜 다리: 그 부품 솔리드의 범위 안이고 아래 끝이 같다
            hit = [q for q in boxes if q[0] - tol <= b[0] and b[1] <= q[1] + tol and q[2] - tol <= b[2] and b[3] <= q[3] + tol
                   and abs(q[4] - b[4]) < tol]
        else:                                          # 몸통: 평면 범위가 같고, 위 끝(아랫면 부품은 아래 끝)이 같다
            hit = [q for q in boxes if all(abs(q[i] - b[i]) < tol for i in range(4))
                   and (abs(q[4] - b[4]) < tol if abs(b[5] + c.board_t) < tol else abs(q[5] - b[5]) < tol)]
        if not hit:
            bad.append(name)
    log(f"OpenCR 부품 상자 {len(bought.opencr_boxes(P)) - 1}개 가운데 STEP과 어긋난 것 {len(bad)}개 {bad}")
    return bad


def measure_xiao(P=None, log=print) -> list:
    """Seeed 공식 3D 모델(zip 안 STEP)에서 다시 재어 params torso_parts.xiao와 견준다 → 어긋난 것 목록(0.01 mm 넘게)."""
    import zipfile
    from build123d import import_step
    from cad.vendor import FILES
    P = P or load()
    zpath = next(ROOT / k for k in FILES if k.endswith("xiao-esp32s3-3d_model.zip"))
    if not zpath.exists():
        log(f"없음 {zpath.relative_to(ROOT)} — python -m cad.vendor fetch")
        return ["파일 없음"]
    tmp = ROOT / "out" / "vendor_extract" / "xiao"
    tmp.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(zpath) as z:                      # 받은 묶음 속 이름은 믿지 않는다 — STEP 하나만 고정 이름으로 꺼낸다
        member = next(n for n in z.namelist() if n.lower().endswith(".step"))
        (tmp / "xiao.step").write_bytes(z.read(member))
    shape = import_step(str(tmp / "xiao.step"))

    def ext(s):
        b = s.bounding_box()
        return sorted((b.max.X - b.min.X, b.max.Y - b.min.Y, b.max.Z - b.min.Z))

    solids = sorted(shape.solids(), key=lambda s: -s.volume)
    exts = [ext(s) for s in solids]
    xi = P.torso_parts.xiao
    board, whole = exts[0], ext(shape)
    pairs = {"기판 두께": (board[0], xi.board_t), "기판 폭": (board[1], xi.size[1]), "기판 길이": (board[2], xi.size[0]),
             "두께(기판 아랫면 ~ USB-C 윗면)": (whole[0], xi.size[2]), "USB-C까지 길이": (whole[2], xi.size[0] + xi.usb_c.overhang)}
    bad = [f"{k}: 공식 {a:.3f} / params {b:.3f}" for k, (a, b) in pairs.items() if abs(a - b) > 0.01]
    u, sh = xi.usb_c, xi.shield
    if not any(abs(e[1] - u.l) < 0.01 and abs(e[2] - u.w) < 0.01 for e in exts):
        bad.append("USB-C 단자 크기")
    if not any(abs(e[1] - sh.l) < 0.01 and abs(e[2] - sh.w) < 0.01 for e in exts):
        bad.append("차폐 캔 크기")
    log(f"XIAO 값 {len(pairs) + 2}개 가운데 공식 3D 모델과 어긋난 것 {len(bad)}개 {bad}")
    return bad


def measure_charger(P=None, log=print) -> list:
    """사용자가 준 충전 모듈 모델(GrabCAD — 로그인해서 손으로 받는 파일)에서 다시 재어 params torso_parts.charger.model과 견준다(0.01 mm 넘게 어긋난 것)."""
    from build123d import GeomType, import_step
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from cad.vendor import MANUAL
    P = P or load()
    path = next(ROOT / k for k in MANUAL if "ip2369" in k)
    if not path.exists():
        log(f"없음 {path.relative_to(ROOT)} — {MANUAL[str(path.relative_to(ROOT))]['page']}에서 손으로 받는다")
        return ["파일 없음"]
    m = P.torso_parts.charger.model
    solids = sorted(import_step(str(path)).solids(), key=lambda s: -s.volume)
    boxes = []
    for s in solids:
        b = s.bounding_box()
        boxes.append((b.min.X, b.max.X, b.min.Y, b.max.Y, b.min.Z, b.max.Z))
    tol, bad = 0.01, []
    ln, wd, th = m.board
    b0 = boxes[0]
    if max(abs(b0[1] - b0[0] - ln), abs(b0[3] - b0[2] - wd), abs(b0[5] - b0[4] - th), abs(b0[0] + b0[1]), abs(b0[2] + b0[3]), abs(b0[4])) > tol:
        bad.append("기판 크기·원점")
    holes = set()
    for f in solids[0].faces():
        if f.geom_type == GeomType.CYLINDER:
            c = BRepAdaptor_Surface(f.wrapped).Cylinder()
            if abs(c.Radius() - m.holes.d / 2) < tol:
                holes.add((round(c.Location().X(), 2), round(c.Location().Y(), 2)))
    if holes != {(round(float(x), 2), round(float(y), 2)) for x, y in m.holes.xy}:
        bad.append(f"구멍 자리 {sorted(holes)}")
    u = m.usb_c
    want = (-ln / 2 - u.overhang, -ln / 2 - u.overhang + u.l, u.y - u.w / 2, u.y + u.w / 2, u.z[0], u.z[1])
    if not any(all(abs(q[i] - want[i]) < tol for i in range(6)) for q in boxes):
        bad.append("USB-C 단자")
    for name, cx, cy, dx, dy, h in m.parts:
        want = (cx - dx / 2, cx + dx / 2, cy - dy / 2, cy + dy / 2, th, th + h)
        if not any(all(abs(q[i] - want[i]) < tol for i in range(6)) for q in boxes):
            bad.append(str(name))
    log(f"충전 모듈 값 {len(m.parts) + 3}묶음 가운데 받은 모델과 어긋난 것 {len(bad)}개 {bad}")
    return bad


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else "all"
    if cmd == "measure":
        sys.exit(1 if (measure_opencr() + measure_xiao() + measure_charger()) else 0)
    if cmd == "figures":
        figures()
        return
    if cmd in ("all", "export"):
        export()
    if cmd in ("all", "check"):
        sys.exit(1 if clashes() else 0)


if __name__ == "__main__":
    main()
