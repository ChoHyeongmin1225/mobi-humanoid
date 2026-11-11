"""단계 2.1 B: 부품별 슬라이서 질량(SPEC 9장) + 나사·부속 한 줄 + 합계(XL430만 / XM430 4개).

    python -m cad.slicer_mass          # out/stage2/stl/*.stl을 썰어 docs/reports/stage21_mass.md, out/reports/stage21_mass.json

슬라이서: PrusaSlicer 2.8.1 AppImage를 풀어 둔 vendor/tools/squashfs-root(저장소 밖, 사용자 PC에서는 아무 PrusaSlicer 2.x).
설정: 노즐 0.4, 층 0.2, 외벽 4줄, 위아래 5층, 채움 40% gyroid, 필라멘트 1.75 PLA 1.24 g/cm³, 서포트는 질량에서 뺀다.
"""
from __future__ import annotations

import json
import math
import re
import subprocess
import tempfile
from pathlib import Path

from cad import ROOT
from cad.params import load

SLICER = ROOT / "vendor" / "tools" / "squashfs-root" / "AppRun"
STL = ROOT / "out" / "stage2" / "stl"
OUT_MD = ROOT / "docs" / "reports" / "stage21_mass.md"
OUT_JSON = ROOT / "out" / "reports" / "stage21_mass.json"
RE_G = re.compile(r"^; total filament used \[g\] = ([0-9.]+)", re.M)
RE_T = re.compile(r"^; estimated printing time \(normal mode\) = (.+)$", re.M)


def infill_for(P, name: str) -> float:
    """부품 채움(%) — 아래팔(손 포함)만 forearm_infill(SPEC v1.5 9장), 나머지는 infill."""
    s = P.print.slicer_mass_settings
    return float(s.forearm_infill) if "forearm" in name and "forearm_infill" in s else float(s.infill)


def slicer_args(P, infill=None):
    s, ps = P.print.slicer_mass_settings, P.print.slicer
    bx, by, bz = P.print.bed
    return ["--bed-shape", f"0x0,{bx}x0,{bx}x{by},0x{by}", "--max-print-height", str(bz), "--center", f"{bx / 2},{by / 2}",
            "--nozzle-diameter", str(P.print.nozzle), "--layer-height", str(P.print.layer),
            "--first-layer-height", str(P.print.layer), "--perimeters", str(s.walls),
            "--top-solid-layers", str(s.top_bottom_layers), "--bottom-solid-layers", str(s.top_bottom_layers),
            "--fill-density", f"{s.infill if infill is None else infill:g}%", "--fill-pattern", ps.pattern, "--filament-diameter", str(ps.filament_d),
            "--filament-density", str(P.print.density), "--skirts", "0", "--brim-width", "0",
            "--support-material" if ps.supports_in_mass else "--no-support-material"]


def slice_one(P, stl: Path, tmp: Path, infill=None) -> dict:
    out = tmp / (stl.stem + ".gcode")
    infill = infill_for(P, stl.stem) if infill is None else infill
    r = subprocess.run([str(SLICER), "--export-gcode", "--output", str(out), *slicer_args(P, infill), str(stl)],
                       capture_output=True, text=True, timeout=600)
    if r.returncode != 0 or not out.exists():
        raise RuntimeError(f"{stl.name}: 슬라이서 실패\n{r.stdout[-400:]}\n{r.stderr[-400:]}")
    g = out.read_text(errors="ignore")
    return {"g": float(RE_G.search(g).group(1)), "time": RE_T.search(g).group(1).strip(), "infill": infill}


def fastener_counts(P, A) -> dict:
    """CAD 구멍에서 나사·인서트 개수를 센다(원기둥 구멍 반지름으로 구분, 접시 자리 원뿔은 세지 않는다)."""
    fr, m3 = P.frame, P.fasteners_m3
    kinds = {"m2": fr.horn_hole_d / 2, "frame": fr.frame_hole_d / 2, "m3": m3.clear_d / 2, "m3_insert": m3.insert.hole_d / 2}
    out = {k: 0 for k in kinds}
    for p in A["parts"]:
        if not p.printed:
            continue
        for c in p.cut:
            if c.kind != "cyl":
                continue
            r = c.size[0]
            for k, rk in kinds.items():
                if abs(r - rk) < 0.02:
                    out[k] += 1
    return out


def pad_mass(P, A) -> dict:
    """패드 질량: CAD 고체 부피(기본 형상을 합친 것, 겹침 한 번) × 밀도(발 고무, 머리 EVA)."""
    fm = P.fastener_mass_g
    out = {}
    for p in A["parts"]:
        if p.kind == "pad":
            vol = (p.solid.volume if p.solid is not None else sum(pr.volume() for pr in p.add)) / 1000.0
            dens = fm.rubber_density if "foot" in p.name else fm.eva_density
            out[p.name] = vol * dens
    return out


def run(P=None, log=print):
    from cad.assemblies import robot as rb
    P = P or load()
    A = rb.assembly(P, cad_mass=True)
    printed = {p.name: p for p in A["parts"] if p.printed}
    rows = []
    with tempfile.TemporaryDirectory() as td:
        for name in sorted(printed):
            stl = STL / f"{name}.stl"
            if not stl.exists():
                raise FileNotFoundError(f"{stl} — 먼저 python -m cad.stage2")
            r = slice_one(P, stl, Path(td))
            cad = A["masses"][name]
            rows.append({"part": name, "kind": printed[name].kind, "link": printed[name].link, "slicer_g": r["g"],
                         "cad_g": round(cad, 2), "ratio": round(r["g"] / cad, 3) if cad else None, "time": r["time"]})
            log(f"{name:20s} 슬라이서 {r['g']:6.2f} g  (단계 2 어림 {cad:6.2f} g)  {r['time']}")
    fm = P.fastener_mass_g
    cnt = fastener_counts(P, A)
    pads = pad_mass(P, A)
    ring = sum(p.mass or 0.0 for p in A["parts"] if p.kind == "magnet")   # v0.9 MagSafe 링 모듈(머리 자석 6×3은 없앰)
    # 혼·아이들러 판 구멍은 XM 호환으로 8개씩 뚫었지만 XL430은 탭 4개만 쓴다(나머지 4는 Ø1.7 민구멍).
    n_disc = cnt["m2"] // int(P.servo_xm430.horn_holes.count)
    used = dict(cnt, m2=n_disc * int(P.servo.geometry.disc_holes.count))
    fasteners = {k: used[k] * fm[k] for k in used}
    xm_extra_m2 = 2 * len(P.servo.xm430_ready) * (int(P.servo_xm430.horn_holes.count) - int(P.servo.geometry.disc_holes.count))
    misc = {"magsafe_ring": ring, "pads": sum(pads.values()), "cable_misc": fm.cable_misc}
    line = sum(fasteners.values()) + sum(misc.values())
    prints = sum(r["slicer_g"] for r in rows)
    head_prints = sum(r["slicer_g"] for r in rows if r["link"] == "head")
    groups = {}
    for p in A["parts"]:
        if p.printed:
            continue
        g = {"servo": "servos", "phone": "phone", "battery": "battery", "pcb": "electronics"}.get(p.kind)
        if g:
            groups[g] = groups.get(g, 0.0) + A["masses"][p.name]
    e = P.mass_split_g.electronics
    groups["electronics"] += 2 * (e.cables_leg + e.cables_arm)          # 몸통 배선은 electronics_misc에 들어 있다
    xm = P.servo_xm430
    n_xm = 2 * len(P.servo.xm430_ready)
    dxm = n_xm * (xm.mass - P.servo.mass) + xm_extra_m2 * fm.m2
    total_xl = prints + line + sum(groups.values())
    res = {"rows": rows, "prints_g": prints, "head_prints_g": head_prints, "hole_counts": cnt, "fastener_counts": used,
           "discs": n_disc, "fasteners_g": fasteners, "pads_g": pads,
           "misc_g": misc, "line_g": line, "groups_g": groups, "total_xl_g": total_xl, "xm_delta_g": dxm,
           "n_xm": n_xm, "total_xm_g": total_xl + dxm, "limit_g": float(P.mass_budget_g.total_max),
           "budget_prints_g": float(P.mass_budget_g.other_prints), "budget_fasteners_g": float(P.mass_budget_g.fasteners_misc)}
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    return res


if __name__ == "__main__":
    r = run()
    print(json.dumps({k: v for k, v in r.items() if k != "rows"}, ensure_ascii=False, indent=1))
