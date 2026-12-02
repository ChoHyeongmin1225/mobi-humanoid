"""hardware/exports/(출력용 STL·조립 위치 STEP 사본)가 지금 부품 목록·params와 맞는지 — 다르면 python -m cad.exports."""
import re

from cad import exports
from cad.params import load


def test_exports_match_printed_parts():
    P = load()
    names = {p.name for p in exports.printed(P)}
    stl = {f.stem for f in (exports.OUT / "stl").glob("*.stl")}
    step = {f.stem for f in (exports.OUT / "step").glob("*.step")}
    assert stl == names, f"hardware/exports/stl이 지금 출력 부품과 다르다: {sorted(stl ^ names)} — python -m cad.exports"
    assert step == names, f"hardware/exports/step이 지금 출력 부품과 다르다: {sorted(step ^ names)} — python -m cad.exports"


def test_exports_made_from_current_params():
    P = load()
    m = re.search(r"params v([0-9.]+)", (exports.OUT / "README.md").read_text(encoding="utf-8"))
    assert m and m.group(1) == str(P.version), "hardware/exports가 지난 params로 만든 것이다 — python -m cad.exports"
