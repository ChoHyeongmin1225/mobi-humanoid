"""STEP·STL 내보내기.

- STEP: 부품 좌표계 그대로(out/step).
- STL: print_rot이 있으면 출력 방향으로 돌려 바닥을 z=0, 가운데를 원점에 맞춘다(out/stl).
  SPEC 9장 '부품마다 출력 방향을 정하고 그 방향으로 STL을 내보낸다'.
"""
from __future__ import annotations

from pathlib import Path

from build123d import Pos, export_step, export_stl

from cad import ROOT

OUT = ROOT / "out"
STL_TOL = 0.01  # mm, STL 삼각망 허용 오차(내보내기 설정)
STL_ANG = 0.1  # rad


def to_bed(shape, rot=None):
    """출력 방향으로 돌리고 바닥 z=0, xy 가운데 0."""
    s = rot * shape if rot is not None else shape
    bb = s.bounding_box()
    return Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * s


def export(shape, name: str, print_rot=None, out: Path = OUT) -> tuple[Path, Path]:
    step = out / "step" / f"{name}.step"
    stl = out / "stl" / f"{name}.stl"
    step.parent.mkdir(parents=True, exist_ok=True)
    stl.parent.mkdir(parents=True, exist_ok=True)
    export_step(shape, str(step))
    export_stl(to_bed(shape, print_rot) if print_rot is not None else shape, str(stl),
               tolerance=STL_TOL, angular_tolerance=STL_ANG)
    return step, stl
