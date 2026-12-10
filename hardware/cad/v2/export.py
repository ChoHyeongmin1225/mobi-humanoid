"""v2 출력용 파일 내보내기: 뽑는 부품마다 STL(놓는 방향 그대로 — 슬라이서에 올리면 바로 뽑을 자세)과 STEP(로봇 좌표, 고쳐 쓸 때).

    python -m cad.v2.export           # → out/v2/export/stl · step + README.md(저장소에 넣지 않는다 — 시험 출력 · 확인용)
    python -m cad.v2.export release   # → hardware/exports/v2/(저장소에 넣는 것 — 설계가 끝나 GitHub에 올릴 때만)

- 왼쪽 · 오른쪽에 하나씩 쓰는 부품은 오른쪽 것(거울상)을 `_r`로 따로 낸다.
- 조립 부품이 아닌 것 넷도 같이 낸다: 가슴 삼각형을 레진으로 굳힐 틀(emblem_mold), 통을 뽑기 전에 먼저 뽑아 볼 가슴 창 둘레 조각(test_chest_window), 아래팔 끝 조각(test_cuff — 손을 묶어 본다),
  다리 영점 지그(zero_jig — 바닥을 베드에, 받침 없이. 치수 · 검사는 python -m cad.v2.jig).
- 무게 · 받침 · 시간은 슬라이서 결과(print_mass.json — python -m cad.v2.slice)에서 README에 옮겨 적는다.
"""
from __future__ import annotations

import json
from pathlib import Path

from build123d import Plane, export_step, mirror

from cad import render
from cad.v2 import robot, slice as slicer
from cad.v2 import torso, upper
from cad.v2.params import ROOT, load
from cad.v2.report import PART_KO

RELEASE = ROOT / "hardware" / "exports" / "v2"
DRAFT = ROOT / "out" / "v2" / "export"
TOL, ANG = 0.03, 0.2           # 삼각망 허용 오차(mm) · 각(rad)
CUFF_H = 8.0                   # 아래팔 끝 시험 조각의 높이(밑구멍 깊이 4.3보다 넉넉히)


def extras(P) -> dict:
    """조립 부품이 아닌 출력물: 이름 → 솔리드(로봇 좌표). 놓는 방향은 slice.ORIENT에 있다."""
    T = P.trunk
    lf = torso.led_frame(P)
    c = torso.stack_box(P)
    cut = torso.tub(P) & torso._box_((c["x1"] - 2.0, -lf["y"] - 9.0, lf["z0"] - 14.0), (T.front[0] + 2.0, lf["y"] + 9.0, lf["z1"] + 6.0))
    A, g = P.arm, upper.geom(P)
    z_cuff = g.E[2] - A.fore + A.hand[2] + A.cuff[0]                 # 아래팔(소매)의 끝 면
    cuff = upper.parts(P)["forearm"] & torso._box_((g.E[0] - 40.0, g.E[1] - 40.0, z_cuff - 1.0), (g.E[0] + 40.0, g.E[1] + 40.0, z_cuff + CUFF_H))
    out = {"emblem_mold": torso.emblem_mold(P), "test_chest_window": cut, "test_cuff": cuff}
    from cad.v2 import jig
    if jig.OUT.exists():                                             # 다리 영점 지그 — jig.json의 치수로 짓는다(python -m cad.v2.jig가 쓴다)
        out["zero_jig"] = jig.solid(P)
    return out


def _stl(path: Path, solid) -> int:
    V, F = render.tessellate(solid, TOL, ANG)
    render.write_stl(path, V, F)
    return len(F)


def run(P, OUT: Path) -> list:
    from build123d import Rot
    (OUT / "stl").mkdir(parents=True, exist_ok=True)
    (OUT / "step").mkdir(parents=True, exist_ok=True)
    D = json.loads(robot.MASS_JSON.read_text(encoding="utf-8"))
    M, X = D["parts"], D.get("extras", {})
    rows = []
    for name, solid, n in slicer.unique_prints(P):
        rot, how = slicer.ORIENT.get(name, (Rot(X=0), "그대로"))
        placed = rot * solid
        files = [f"{name}.stl"]
        _stl(OUT / "stl" / files[0], placed)
        if n == 2:                                           # 오른쪽 것: 놓은 자세에서 세로 면에 비춘다(베드에 닿는 면이 그대로다)
            files.append(f"{name}_r.stl")
            _stl(OUT / "stl" / files[1], mirror(placed, Plane.XZ))
        export_step(solid, str(OUT / "step" / f"{name}.step"))
        m = M.get(name, {})
        rows.append((name, n, files, how, m.get("g"), m.get("support_g"), m.get("time")))
    for name, solid in extras(P).items():
        rot, how = slicer.ORIENT[name]
        _stl(OUT / "stl" / f"{name}.stl", rot * solid)
        x = X.get(name) or _jig_mass(name)
        rows.append((name, 0, [f"{name}.stl"], how, x.get("g"), x.get("support_g"), x.get("time")))
    return rows


def _jig_mass(name: str) -> dict:
    """영점 지그의 무게 · 시간은 jig.json에 있다(python -m cad.v2.jig가 슬라이서로 잰다)."""
    from cad.v2 import jig
    if name != "zero_jig" or not jig.OUT.exists():
        return {}
    return json.loads(jig.OUT.read_text(encoding="utf-8")).get("mass", {})


EXTRA_KO = {"emblem_mold": "가슴 삼각형을 레진으로 굳힐 틀(선택)", "test_chest_window": "시험 출력: 통의 가슴 창 둘레(LED 기판 자리 · 삼각형 조각 맞춤 확인)",
            "test_cuff": "시험 출력: 아래팔(소매)의 끝 8 mm — 손(hand.stl)을 나사 둘로 묶어 본다(밑구멍 · 접시머리 자리 · 윤곽 맞춤)",
            "zero_jig": "다리 영점 지그: 다 조립한 로봇을 등으로 눕혀 얹고 다리 서보의 가운데를 맞춘다(조립 설명서 6-2의 3번 — cad.v2.jig)"}


def readme(P, rows: list) -> str:
    lines = ["# Mobi v2 출력용 파일", "",
             f"`python -m cad.v2.export`가 쓴다(params/v2.yaml {P.version}). STL은 놓는 방향 그대로다 — 슬라이서에 올리면 베드에 닿을 면이 밑에 있다. STEP은 로봇 좌표(고쳐 쓸 때).",
             "재료 PLA, 노즐 0.4 · 층 0.2 · 외벽 3줄 · 윗면 · 밑면 4층 · 채움 15%. 무게 · 받침 · 시간은 PrusaSlicer로 잰 값이다(`python -m cad.v2.slice`).", "",
             "| 부품 | 개수 | 파일(stl/) | 놓는 방향 | 무게(g) | 받침(g) | 시간 |", "| --- | --- | --- | --- | --- | --- | --- |"]
    for name, n, files, how, g, sup, tm in rows:
        if n:
            lines.append(f"| {PART_KO.get(name, name)} | {n} | {' · '.join(f'`{f}`' for f in files)} | {how} | {g:.1f} | {sup:.1f} | {tm} |")
    lines += ["", "조립 부품이 아닌 것:", "", "| 무엇 | 파일(stl/) | 놓는 방향 | 무게(g) | 시간 |", "| --- | --- | --- | --- | --- |"]
    for name, n, files, how, g, sup, tm in rows:
        if not n:
            lines.append(f"| {EXTRA_KO[name]} | `{files[0]}` | {how} | {'—' if g is None else f'{g:.1f}'} | {tm or '—'} |")
    lines += ["", "- 개수가 2인 부품은 왼쪽 것과 오른쪽 것(`_r`, 거울상)을 하나씩 뽑는다.", "- 받침(서포트)은 '받침' 칸이 큰 부품(위팔 두 쪽 · 목 요크 · 고관절 요크)만 켠다. 통과 아래팔은 끄고 뽑기를 권한다(보고서 7절).",
              "- 전부 뽑기 전에 먼저: `hip_block.stl`(서보 자리 · 나사) · `test_chest_window.stl` + `emblem.stl` · `hand.stl` + `test_cuff.stl` — 무엇을 볼지는 [시험 출력 점검표](../../assembly/v2/test_prints.md). 끼우는 자리의 틈은 0.2~0.3 mm로 그렸다.",
              "- 조립은 [조립 설명서 초안](../../assembly/v2/manual.md), 설계 설명은 [보고서](../../../docs/reports/v2_style.md).", ""]
    return "\n".join(lines)


def main():
    import sys
    P = load()
    OUT = RELEASE if "release" in sys.argv else DRAFT
    rows = run(P, OUT)
    (OUT / "README.md").write_text(readme(P, rows), encoding="utf-8")
    size = sum(f.stat().st_size for f in OUT.rglob("*") if f.is_file()) / 1e6
    print(f"{OUT.relative_to(ROOT)}: 부품 {sum(1 for r in rows if r[1])}가지 + 그 밖 {sum(1 for r in rows if not r[1])}, {size:.1f} MB")


if __name__ == "__main__":
    main()
