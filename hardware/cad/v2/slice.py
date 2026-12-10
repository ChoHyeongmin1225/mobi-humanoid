"""v2 출력 부품의 무게를 슬라이서로 잰다(서포트는 뺀다) — 어림 식(robot.estimate_mass)과 견주고 결과를 hardware/cad/v2/print_mass.json에 적는다(질량 표 · 시뮬 모델이 읽는다).

    python -m cad.v2.slice            # 부품마다 STL을 뽑아 썬다(약 2분)

슬라이서: PrusaSlicer 2.8.1(vendor/tools/squashfs-root — 저장소 밖). 설정은 params/v2.yaml print.slicer.
놓는 방향은 무게에 거의 영향이 없어 대강의 출력 방향(ORIENT)으로 놓는다 — 출력 방향 검사는 따로 한다.
"""
from __future__ import annotations

import json
import re
import subprocess
import tempfile
from pathlib import Path

from build123d import Rot

from cad import render
from cad.v2 import robot, style
from cad.v2.params import ROOT, load

SLICER = ROOT / "vendor" / "tools" / "squashfs-root" / "AppRun"
RE_G = re.compile(r"^; total filament used \[g\] = ([0-9.]+)", re.M)
RE_T = re.compile(r"^; estimated printing time \(normal mode\) = (.+)$", re.M)
# 부품 → (출력할 때 돌려 놓는 방향 — 로봇 좌표의 부품에 곱한다, 설명). 없으면 그대로(z가 위)
ORIENT = {
    "tub": (Rot(X=0), "밑면을 베드에"),
    "lid": (Rot(X=180), "뒤집어서(윗면을 베드에)"),
    "tray": (Rot(X=0), "밑면을 베드에(턱이 위로)"),
    "deck": (Rot(X=0), "밑면을 베드에(받침 기둥 · 귀가 위로)"),
    "emblem": (Rot(Y=90), "눕혀서"),
    "hip_yoke": (Rot(X=180), "판을 베드에(귀가 위로)"),
    "hip_block": (Rot(X=0), "바닥판을 베드에"),
    "femur": (Rot(Y=90), "앞 덮개를 베드에"),
    "tibia": (Rot(X=180), "뒤집어서(껍데기 윗면을 베드에)"),
    "ankle_block": (Rot(X=180), "바닥판을 베드에(뒤집어서)"),
    "foot": (Rot(X=0), "발바닥을 베드에"),
    "shoulder_yoke": (Rot(X=90), "뒤판을 베드에"),
    "upper_arm_front": (Rot(Y=-90), "나눈 면을 베드에"),
    "upper_arm_back": (Rot(Y=90), "나눈 면을 베드에"),
    "forearm": (Rot(X=0), "세워서(손목 끝 면을 베드에)"),
    "hand": (Rot(X=180), "세워서(밑판을 베드에, 손끝이 위로)"),
    "neck_yoke": (Rot(X=90), "옆으로 눕혀서"),
    "head_pad": (Rot(Y=-90), "받침 판 뒷면을 베드에(턱이 위로)"),
    "head_bracket": (Rot(Y=90), "가로판을 베드에(옆판이 위로)"),
    # 조립 부품이 아닌 출력물(export.extras — 틀 · 시험 조각)
    "emblem_mold": (Rot(Y=-90), "뒷면을 베드에(파인 쪽이 위로)"),
    "test_chest_window": (Rot(X=0), "잘린 밑면을 베드에(통과 같은 방향)"),
    "test_cuff": (Rot(X=0), "손목 끝 면을 베드에(아래팔과 같은 방향)"),
    "zero_jig": (Rot(Y=-90), "바닥을 베드에(로봇이 눕는 쪽이 위로 — 받침면이 모두 위를 본다)"),
}


def args(P, support: bool = False) -> list:
    s = P.print.slicer
    bx, by, bz = P.print.bed
    return ["--bed-shape", f"0x0,{bx}x0,{bx}x{by},0x{by}", "--max-print-height", str(bz), "--center", f"{bx / 2},{by / 2}",
            "--nozzle-diameter", str(s.nozzle), "--layer-height", str(s.layer), "--first-layer-height", str(s.layer), "--perimeters", str(s.walls),
            "--top-solid-layers", str(s.top_bottom_layers), "--bottom-solid-layers", str(s.top_bottom_layers),
            "--fill-density", f"{s.infill:g}%", "--fill-pattern", s.pattern, "--filament-diameter", str(s.filament_d),
            "--filament-density", str(s.density), "--skirts", "0", "--brim-width", "0"] + (["--support-material", "--support-material-threshold", "40"] if support else ["--no-support-material"])


def slice_one(P, name: str, solid, tmp: Path, support: bool = False) -> dict:
    stl, out = tmp / f"{name}.stl", tmp / f"{name}{'_s' if support else ''}.gcode"
    placed = ORIENT.get(name, (Rot(X=0), ""))[0] * solid
    V, F = render.tessellate(placed, 0.02, 0.15)
    render.write_stl(stl, V, F)
    r = subprocess.run([str(SLICER), "--export-gcode", "--output", str(out), *args(P, support), str(stl)], capture_output=True, text=True, timeout=900)
    if r.returncode != 0 or not out.exists():
        raise RuntimeError(f"{name}: 슬라이서 실패\n{r.stdout[-400:]}\n{r.stderr[-400:]}")
    g = out.read_text(errors="ignore")
    bb = placed.bounding_box().size
    return {"g": float(RE_G.search(g).group(1)), "time": RE_T.search(g).group(1).strip(), "size": [round(bb.X, 1), round(bb.Y, 1), round(bb.Z, 1)]}


def unique_prints(P, sol=None) -> list:
    """[(이름, 솔리드, 개수)] — 왼쪽 · 오른쪽은 한 번만(거울상이라 무게가 같다)."""
    seen, out = {}, []
    for n, s, k in (sol or robot.solids(P)):
        if k != "print":
            continue
        base = n[2:] if n[:2] in ("l_", "r_") else n
        if base in seen:
            seen[base][2] += 1
            continue
        seen[base] = [base, s, 1]
        out.append(seen[base])
    return [tuple(x) for x in out]


def run(P, sol=None) -> dict:
    rows = {}
    with tempfile.TemporaryDirectory(prefix="v2_slice_") as tmp:
        for name, solid, n in unique_prints(P, sol):
            r = slice_one(P, name, solid, Path(tmp))
            sup = slice_one(P, name, solid, Path(tmp), support=True)
            rows[name] = {"count": n, "g": r["g"], "support_g": round(sup["g"] - r["g"], 2), "estimate_g": round(robot.estimate_mass(solid), 2), "volume_cm3": round(style.vol(solid) / 1000, 3),
                          "time": r["time"], "size": r["size"], "orient": ORIENT.get(name, (None, "그대로"))[1],
                          "fits_bed": bool(all(a < b for a, b in zip(r["size"], P.print.bed)))}
    total = sum(r["g"] * r["count"] for r in rows.values())
    est = sum(r["estimate_g"] * r["count"] for r in rows.values())
    return {"settings": vars(P.print.slicer), "version": P.version, "parts": rows, "total_g": round(total, 1), "estimate_total_g": round(est, 1), "extras": run_extras(P)}


def run_extras(P) -> dict:
    """조립 부품이 아닌 출력물(레진 틀 · 시험 조각)의 무게 · 시간 — 무게 합계에는 넣지 않는다."""
    from cad.v2 import export                                 # (export가 이 모듈을 불러온다 — 여기서 늦게 불러온다)
    out = {}
    with tempfile.TemporaryDirectory(prefix="v2_slice_") as tmp:
        for name, solid in export.extras(P).items():
            r = slice_one(P, name, solid, Path(tmp))
            sup = slice_one(P, name, solid, Path(tmp), support=True)
            out[name] = {"g": r["g"], "support_g": round(sup["g"] - r["g"], 2), "time": r["time"], "size": r["size"], "orient": ORIENT[name][1], "volume_cm3": round(style.vol(solid) / 1000, 3)}
    return out


def main():
    P = load()
    D = run(P)
    robot.MASS_JSON.write_text(json.dumps(D, indent=1, ensure_ascii=False), encoding="utf-8")
    print(f"{'부품':16s} {'개수':>3s} {'무게 g':>7s} {'받침 g':>7s} {'어림 g':>7s}  {'크기 mm':20s} 놓는 방향 · 시간")
    for n, r in D["parts"].items():
        print(f"{n:16s} {r['count']:3d} {r['g']:7.1f} {r['support_g']:7.1f} {r['estimate_g']:7.1f}  {' × '.join(f'{v:.0f}' for v in r['size']):20s} {r['orient']} · {r['time']}" + ("" if r["fits_bed"] else "  ← 베드보다 큼"))
    print(f"합계: 슬라이서 {D['total_g']:.0f} g · 어림 {D['estimate_total_g']:.0f} g")
    for n, r in D["extras"].items():
        print(f"(그 밖) {n:18s} {r['g']:6.1f} g · 받침 {r['support_g']:.1f} g · {r['time']} · {r['orient']}")


if __name__ == "__main__":
    main()
