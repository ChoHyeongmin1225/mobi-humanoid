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


def test_whole_robot_stl_fits_the_github_viewer():
    """mobi_assembly.stl: binary STL, under GitHub's 10 MB 3D-viewer limit, its triangle count matching its size."""
    import struct
    p = exports.ASSEMBLY
    assert p.exists(), "hardware/exports/mobi_assembly.stl is missing — python -m cad.exports"
    size = p.stat().st_size
    n = struct.unpack("<I", p.read_bytes()[80:84])[0]
    assert size < 10_000_000 and n > 10_000 and size == 84 + 50 * n


def test_readme_carries_the_3d_preview():
    """README.md has the ```stl block between the markers. The README is the v2 page now: the block comes from
    python -m cad.v2.readme_media preview (same markers; tests/test_v2_readme.py checks its content)."""
    from cad import readme_media as rm
    text = rm.README.read_text(encoding="utf-8")
    block = text.split(rm.BEGIN, 1)[1].split(rm.END, 1)[0]
    assert block.lstrip().startswith("```stl\nsolid mobi") and block.count("facet normal") > 1000
