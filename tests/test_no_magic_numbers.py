"""형상 코드(cad/parts, cad/assemblies)에 치수를 숫자로 직접 쓰지 않았는지(SPEC 11장 작업 규칙).

허용: 0, 1, 2(반으로 나누기·부호), 0.5, 각도 90·180·270·360. 나머지 숫자는 params/robot.yaml로 옮긴다.
"""
import ast
from pathlib import Path

from cad import ROOT

ALLOWED = {0, 1, 2, 0.5, 90, 180, 270, 360}
DIRS = [ROOT / "hardware" / "cad" / "parts", ROOT / "hardware" / "cad" / "assemblies"]


def _numbers(path: Path):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)) and not isinstance(node.value, bool):
            yield node.lineno, node.value


def test_no_dimension_literals():
    bad = []
    for d in DIRS:
        for f in sorted(d.glob("*.py")):
            for line, v in _numbers(f):
                if v not in ALLOWED:
                    bad.append(f"{f.relative_to(ROOT)}:{line}: {v}")
    assert not bad, "치수는 params/robot.yaml에서 읽는다:\n" + "\n".join(bad)
