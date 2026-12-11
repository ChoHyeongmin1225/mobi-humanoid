"""The v2 front page (README.md) and the three index pages: links and images resolve, the numbers equal their sources,
the 3D preview parses and fits GitHub's viewer, and no page carries a claude.ai address.

Media and generated blocks: python -m cad.v2.readme_media (after a new policy: python -m sim.v2.fw.record, then `walk` and `tables`)."""
import json
import re
import subprocess

import numpy as np
import pytest

from cad.v2 import readme_media as rm
from cad.v2.params import ROOT, load

PAGES = [ROOT / "README.md", ROOT / "hardware" / "README.md", ROOT / "software" / "README.md", ROOT / "docs" / "README.md"]
# links to files that appear only at publication (python -m cad.v2.export release): allowed to be missing until then
RELEASE_ONLY = {ROOT / "hardware" / "exports" / "v2" / "README.md": ROOT / "hardware" / "exports" / "v2"}
EXPORTS = ROOT / "hardware" / "exports" / "v2"
README = rm.README.read_text(encoding="utf-8")


def _strip_code(text: str) -> str:
    return re.sub(r"```.*?```", "", text, flags=re.S)


def _slug(heading: str) -> str:
    s = heading.strip().lower()
    s = re.sub(r"[^\w\- ]", "", s)
    return s.replace(" ", "-")


def _targets(text: str) -> list:
    body = _strip_code(text)
    links = re.findall(r"\]\(([^)\s]+)\)", body)
    imgs = re.findall(r'<img[^>]*\bsrc="([^"]+)"', body)
    return links + imgs


def _section(name: str) -> str:
    return README.split(f"## {name}\n", 1)[1].split("\n## ", 1)[0]


@pytest.mark.parametrize("page", PAGES, ids=lambda p: str(p.relative_to(ROOT)))
def test_links_and_images_exist(page):
    text = page.read_text(encoding="utf-8")
    anchors = {_slug(h) for h in re.findall(r"^#+ (.+)$", _strip_code(text), flags=re.M)}
    missing = []
    for t in _targets(text):
        if re.match(r"[a-z]+:", t):                       # https:, mailto:
            continue
        path, _, frag = t.partition("#")
        if not path:
            if frag not in anchors:
                missing.append(t)
            continue
        f = (page.parent / path).resolve()
        if f.exists():
            continue
        if f in RELEASE_ONLY and not RELEASE_ONLY[f].exists():
            continue
        missing.append(t)
    assert not missing, f"{page.relative_to(ROOT)}: missing link targets {missing}"


@pytest.mark.parametrize("page", PAGES, ids=lambda p: str(p.relative_to(ROOT)))
def test_no_claude_ai_address(page):
    assert "claude.ai" not in page.read_text(encoding="utf-8").lower()


def test_release_only_links_become_real():
    """Once hardware/exports/v2 exists (release), its README must exist too — the README links to it."""
    for f, folder in RELEASE_ONLY.items():
        if folder.exists():
            assert f.exists(), f"{folder.relative_to(ROOT)} exists but {f.relative_to(ROOT)} does not"


def test_media_files_are_light():
    for p in (rm.MEDIA).rglob("*"):
        if p.suffix == ".gif":
            assert p.stat().st_size <= rm.GIF_MAX, f"{p.relative_to(ROOT)} is over {rm.GIF_MAX / 1e6:.0f} MB"
    assert {p.name for p in rm.EVO.glob("*.jpg")} == {"2_sizing.jpg", "3_first_cad.jpg", "4_cad.jpg", "5_simulation.jpg"}


# ------------------------------------------------------------------ walking numbers
def test_walk_block_is_generated_from_the_current_summary():
    block = README.split(rm.WALK_BEGIN, 1)[1].split(rm.WALK_END, 1)[0]
    assert block.strip() == rm.walk_block().strip(), "README walking block is stale — python -m cad.v2.readme_media tables"


def test_walk_numbers_equal_summary():
    """Independent of the generator: read the table back and compare with summary.json and policy.json."""
    S = json.loads(rm.SUMMARY.read_text(encoding="utf-8"))
    spec = json.loads((rm.POLICY / "policy.json").read_text(encoding="utf-8"))
    run = S["policy"]["run"]
    assert spec["run"] == run, "the exported policy and the walking report describe different runs"
    r = next(x for x in S["main"]["runs"] if x["run"] == run)
    rows = {m.group(1): m.group(2) for m in re.finditer(r"^\| (.+?) \| (.+?) \|$", README, flags=re.M)}

    def nums(row_start):
        row = next(v for k, v in rows.items() if k.startswith(row_start))
        return [float(x) for x in re.findall(r"\d+(?:\.\d+)?", row)]

    assert nums("Walking speed at") == [round(r["speed"][c], 2) for c in ("0.1", "0.2", "0.3", "0.4")]
    assert nums("Falls after a push while walking") == [round(100 * r["push_walk"][p]) for p in ("0.3", "0.4", "0.5", "0.6")]
    assert nums("Falls after the same pushes while standing") == [round(100 * r["push_stand"][p]) for p in ("0.3", "0.4", "0.5", "0.6")]
    assert nums("Falls while the arms and head") == [round(100 * max(r["gesture_fell"].values()))]
    assert nums("Leg servo torque") == [round(100 * r["tau_p99"])]
    for p in ("0.3", "0.4", "0.5", "0.6"):                # the stated 512 runs per condition
        for k in ("push_walk", "push_stand"):
            assert abs(r[k][p] * 512 - round(r[k][p] * 512)) < 1e-6
    assert f"policy `{run}`" in README


def test_walking_gif_shows_the_current_policy():
    info = json.loads((rm.MEDIA / "walk_demo.json").read_text(encoding="utf-8"))
    spec = json.loads((rm.POLICY / "policy.json").read_text(encoding="utf-8"))
    assert info["policy"] == spec["run"], "walking GIFs were made with another policy — python -m cad.v2.readme_media walk"
    assert info["fell"] is False
    for name in ("walk_hero.gif", "walk_demo.gif"):
        assert name in README and (rm.MEDIA / name).exists()


# ------------------------------------------------------------------ other numbers and their sources
def test_spec_numbers_equal_sources():
    P = load()
    F = json.loads(rm.FACTS.read_text(encoding="utf-8"))
    pm = json.loads(rm.PRINT_MASS.read_text(encoding="utf-8"))
    parts = pm["parts"]
    model = json.loads(rm.MODEL.read_text(encoding="utf-8"))
    spec = json.loads((rm.POLICY / "policy.json").read_text(encoding="utf-8"))
    assert F["params_version"] == P.version, "facts.json comes from older params — python -m cad.v2.readme_media facts"
    h = F["height_mm"]
    assert f"| Height | {h:.0f} mm" in README and f"· {h / 10:.0f} cm ·" in README and f"| {h / 10:.0f} cm," in README
    assert f"{model['total_mass'] * 1000:,.0f} g" in README and f"about {model['total_mass']:.1f} kg" in README
    designs, pieces = len(parts), sum(v["count"] for v in parts.values())
    hours = sum(v["count"] * rm._hours(v["time"]) for v in parts.values())
    assert f"{designs} designs, {pieces} pieces" in README and f"{pieces} PLA pieces from {designs} designs" in README
    assert f"about {pm['total_g']:.0f} g" in README and f"about {hours:.0f} h" in README and f"{hours:.0f} hours" in README
    assert all(v["fits_bed"] for v in parts.values()) and "{:g} × {:g} × {:g} mm bed".format(*P.print.bed) in README
    assert f"{P.servo.mass:g} g each" in README and f"{P.head.phone_mass:g} g" in README
    t, w, hh = P.head.phone
    assert f"{w:g} × {hh:g} × {t:g} mm" in README
    assert len(spec["joints"]) == 20 and "20 degrees of freedom" in README
    assert f"{P.servo.model}" in README
    manual = (ROOT / "hardware" / "assembly" / "v2" / "manual.md").read_text(encoding="utf-8")
    assert "| 250(+ 여분) |" in manual and "about 250" in README                       # screws
    assert "3,500 mAh" in (ROOT / "docs" / "DECISIONS.md").read_text(encoding="utf-8") and "3,500 mAh" in README


def test_firmware_block_is_generated_from_the_record():
    """README 'Firmware in the loop'의 숫자 = 지금 정책으로 돌린 펌웨어 시험의 기록(firmware.json — python -m sim.v2.fw.record)."""
    block = README.split(rm.FW_BEGIN, 1)[1].split(rm.FW_END, 1)[0]
    assert block.strip() == rm.fw_block().strip(), "README firmware block is stale — python -m sim.v2.fw.record, then python -m cad.v2.readme_media tables"
    F = json.loads(rm.FIRMWARE.read_text(encoding="utf-8"))
    spec = json.loads((rm.POLICY / "policy.json").read_text(encoding="utf-8"))
    assert F["policy"] == spec["run"] and F["model_mass_kg"] == json.loads(rm.MODEL.read_text(encoding="utf-8"))["total_mass"]
    v = F["values"]
    assert f"gives {v['walk_vx']:.3f} m/s" in block and f"after {v['heartbeat_stand_s']:.2f} s" in block
    assert not v["push03_fallen"] and v["overruns"] == 0 and not v["cpp_policy_fell"] and not v["imu_est_fell"] and not v["servo_layer_fell"]


def test_firmware_numbers_equal_firmware_readme():
    """정책과 상관없는 값(보드 컴파일 크기 · 정책 계산 가정)은 펌웨어 README에서."""
    fw = (ROOT / "software" / "firmware" / "v2" / "README.md").read_text(encoding="utf-8")
    sec = _section("Firmware in the loop")
    pairs = {"8 ms": "정책 계산 8 ms", "67%": "67%"}
    for ours, theirs in pairs.items():
        assert ours in sec and theirs in fw, ours


def test_v1_numbers_equal_v1_readme():
    """The 'what changed' table quotes v1 from the README at tag v1.0-virtual."""
    try:
        v1 = subprocess.run(["git", "show", "v1.0-virtual:README.md"], cwd=ROOT, capture_output=True, text=True, check=True).stdout
    except (subprocess.CalledProcessError, FileNotFoundError):
        pytest.skip("tag v1.0-virtual not available")
    for s in ("43 cm", "about 2.7 kg", "XL430-W250-T × 16", "XC430-W240-T × 2", "XM430-W350-T × 2", "OpenCR 1.0", "XIAO ESP32S3",
              "three 18650 cells in series", "hand-soldered perfboard hub", "27 PLA parts, about 690 g and 72 hours"):
        assert s in v1, s
    sec = _section("Design philosophy")
    for s in ("43 cm, about 2.7 kg", "XL430 × 16, XC430 × 2, XM430 × 2", "three 18650 cells in series", "27 parts, about 690 g, about 72 h"):
        assert s in sec, s


# ------------------------------------------------------------------ 3D preview
def _preview():
    block = README.split(rm.BEGIN, 1)[1].split(rm.END, 1)[0]
    assert block.lstrip().startswith("```stl\nsolid mobi") and block.rstrip().endswith("endsolid mobi\n```".rstrip())
    return block


def test_preview_stl_parses_and_fits_the_viewer():
    block = _preview()
    text = block.strip().removeprefix("```stl").removesuffix("```").strip()
    assert len(text.encode()) < rm.STL_MAX
    lines = [ln.split() for ln in text.splitlines()]
    facets = [i for i, ln in enumerate(lines) if ln[:2] == ["facet", "normal"]]
    assert len(facets) > 1000
    V, N = [], []
    for i in facets:
        assert lines[i + 1] == ["outer", "loop"] and lines[i + 5] == ["endloop"] and lines[i + 6] == ["endfacet"]
        N.append([float(x) for x in lines[i][2:]])
        V.append([[float(x) for x in lines[i + k][1:]] for k in (2, 3, 4)])
        assert all(lines[i + k][0] == "vertex" for k in (2, 3, 4))
    V, N = np.array(V), np.array(N)
    n = np.cross(V[:, 1] - V[:, 0], V[:, 2] - V[:, 0])
    ln = np.linalg.norm(n, axis=1)
    assert (ln > 0).all()
    assert np.allclose(np.linalg.norm(N, axis=1), 1.0, atol=0.02)
    assert (np.einsum("ij,ij->i", n / ln[:, None], N) > 0.5).all(), "facet normals disagree with the vertex order"
    F = json.loads(rm.FACTS.read_text(encoding="utf-8"))
    assert V[..., 2].min() == 0.0 and abs(V[..., 2].max() - F["height_mm"]) <= 1.0       # standing on the floor, full height


@pytest.mark.slow
def test_facts_match_the_cad():
    """facts.json equals the CAD built now (≈ 1 min)."""
    from cad.v2 import robot
    P, sol = rm._cad()
    F = json.loads(rm.FACTS.read_text(encoding="utf-8"))
    assert abs(robot.height(P, sol) - F["height_mm"]) < 0.1
    assert abs(robot.table(P, sol)["sum"] - F["cad_mass_g"]["sum"]) < 0.1


def test_release_exports_match_params():
    """hardware/exports/v2 (written at publication) was made from the current params version, every file its table lists exists,
    and no STL is left over from an older part list — otherwise: python -m cad.v2.export release."""
    if not EXPORTS.exists():
        pytest.skip("not exported for release yet")
    text = (EXPORTS / "README.md").read_text(encoding="utf-8")
    m = re.search(r"params/v2\.yaml ([^)]+)\)", text)
    assert m and m.group(1) == str(load().version), "hardware/exports/v2 was made from another params version"
    listed = set(re.findall(r"`([a-z0-9_]+\.stl)`", text))
    have = {f.name for f in (EXPORTS / "stl").glob("*.stl")}
    assert listed and listed == have, sorted(listed ^ have)
    steps = {f.stem for f in (EXPORTS / "step").glob("*.step")}
    assert steps and steps <= {n[:-4] for n in have}, sorted(steps - {n[:-4] for n in have})
