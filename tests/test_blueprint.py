"""조립·설계도 페이지 데이터(cad/blueprint.py): 투영 선이 base 좌표 그대로인지, 형상 요소가 빠짐없이 나오는지,
조립 설명서 · BOM · 펌웨어 README의 글이 페이지에 빠짐없이 실리는지."""
import re

from cad import blueprint, fasteners
from cad.assemblies import robot
from cad.params import load
from cad.parts.stops import stop_prims


def _parts(P):
    return {p.name: p for p in robot.part_list(P)}


def test_projection_is_in_base_coordinates():
    """좌우·앞뒤·위아래가 모두 비대칭인 부품(어깨 선반)의 여섯 방향 투영 범위 = 솔리드 상자(부호·배율이 틀리면 어긋난다)."""
    P = load()
    s = _parts(P)["l_shoulder_shelf"].solid
    bb = s.bounding_box()
    lo, hi = (bb.min.X, bb.min.Y, bb.min.Z), (bb.max.X, bb.max.Y, bb.max.Z)
    views = blueprint.project(s, tuple((a + b) / 2 for a, b in zip(lo, hi)))
    for name, (_d, plane) in blueprint.VIEWS.items():
        lines = views[name]["v"] + views[name]["h"]
        assert lines, name
        for k, ax in enumerate(plane):
            i = "xyz".index(ax)
            vals = [q[j] for q in lines for j in range(k, len(q), 2)]
            assert abs(min(vals) - lo[i]) < 0.02 and abs(max(vals) - hi[i]) < 0.02, (name, ax, min(vals), max(vals), lo[i], hi[i])


def test_features_list_every_primitive_and_label_screw_holes():
    P = load()
    p = _parts(P)["l_thigh"]
    screws = [s for s in fasteners.inventory(P) if s.part == p.name]
    f = blueprint.features(P, p, screws, len(stop_prims(P, p.name)), 0)
    assert len(f["add"]) == len(p.add) and len(f["cut"]) == len(p.cut)
    holes = [c for c in f["cut"] if c["k"] == "cyl" and "sc" in c]
    assert len(holes) >= len(screws) == 16
    assert {c["t"] for c in f["cut"]} >= {"나사 구멍", "접시머리 자리", "끼움 홈", "케이블 틈"}
    assert [a["t"] for a in f["add"]].count("정지턱") == len(stop_prims(P, p.name))


def test_md_blocks_reads_the_grammar_the_documents_use():
    """문서에 쓰인 문법(제목 · 문단 · 표 · 목록과 안쪽 목록 · 이어지는 줄 · 그림 · 코드)이 블록으로 나오고, 링크가 페이지에서 깨지지 않게 바뀐다."""
    text = ("# 제목\n\n문단 **굵게** `코드`\n이어진 줄\n\n| 가 | 나 |\n| --- | --- |\n| 1 | [목록](bom.md) |\n| 2 | [밖](https://example.com/a) |\n\n"
            "1. 첫째\n   - 안쪽 하나\n   - 안쪽 둘\n2. 둘째\n   이어짐\n\n3. 빈 줄 뒤 셋째 [보고서](../../docs/reports/stage37.md)\n\n- 점 하나\n\n"
            "![그림](img/wiring.png)\n\n```\npython -m x --a 1\n```\n")
    b = blueprint.md_blocks(text)
    assert [x["t"] for x in b] == ["h", "p", "table", "ol", "ul", "img", "code"]
    assert b[0] == {"t": "h", "n": 1, "s": "제목"} and b[1]["s"] == "문단 **굵게** `코드` 이어진 줄"
    assert b[2]["head"] == ["가", "나"] and b[2]["rows"] == [["1", "[목록](#buy)"], ["2", "[밖](https://example.com/a)"]]
    assert [it["s"] for it in b[3]["items"]] == ["첫째", "둘째 이어짐", "빈 줄 뒤 셋째 보고서(저장소 `docs/reports/stage37.md`)"]
    assert b[3]["items"][0]["sub"] == ["안쪽 하나", "안쪽 둘"] and "sub" not in b[3]["items"][1]
    assert b[4]["items"] == [{"s": "점 하나"}] and b[5] == {"t": "img", "alt": "그림", "name": "wiring"} and b[6]["s"] == "python -m x --a 1"
    assert blueprint.plain("**굵게** `코드` [글](https://a.b/c)") == "굵게 코드 글"
    assert blueprint.md_blocks("[docs/reports/stage37.md](../../docs/reports/stage37.md) 13절")[0]["s"] == "저장소 `docs/reports/stage37.md` 13절"      # 글이 이미 경로면 한 번만


def test_page_documents_cover_the_manual_and_keep_check_keys_apart():
    """페이지에 싣는 글: 설명서 1·2·4·5·6·7장, BOM, 출력 목록, 펌웨어 README. 따라 하며 표시하는 줄의 열쇠가 겹치지 않고 수가 문서와 같다."""
    d = blueprint.docs()
    secs = {k: v for k, v in d.items() if isinstance(v, list)}
    assert set(secs) == {"prep", "servo", "asm", "wiring", "real", "care", "bringup", "bom", "prints_head", "prints_tail", "fw", "moves"} and all(secs.values())
    assert d["check_line"].startswith("조립 검사 결과")
    keys = {}
    for sec in secs.values():
        for b in sec:
            if "keys" in b:
                assert len(b["keys"]) == len(b["rows"] if b["t"] == "table" else b["items"])
                keys.setdefault(b["ck"], []).extend(b["keys"])
    every = [k for v in keys.values() for k in v]
    assert len(every) == len(set(every))
    man = (blueprint.DOC / "README.md").read_text(encoding="utf-8")
    fw = (blueprint.ROOT / "software" / "firmware" / "README.md").read_text(encoding="utf-8")
    rows = lambda text: sum(1 for ln in text.splitlines() if re.match(r"^\| \d+ \|", ln))          # '| 번호 |'로 시작하는 표 줄
    ch = lambda n: man.split(f"\n## {n}. ")[1].split("\n## ")[0]
    assert len(keys["servo"]) == rows(ch(2)) == 20 and len(keys["real"]) == rows(ch(5)) > 0
    assert len(keys["fw"]) == rows(fw.split("확인 목록(실물로만 답이 나오는 것)")[1]) > 0
    assert len(keys["prep"]) == 8 and len(keys["hub"]) > 0 and len(keys["hubtest"]) > 0 and len(keys["buy"]) > 50 and len(keys["bringup"]) > 8
    ids = {b["id"] for sec in secs.values() for b in sec if b["t"] == "h"}
    assert {"c4-1", "c4-2", "c4-3", "c4-4", "c4-5", "c7-1", "c7-2", "c7-3", "c7-4"} <= ids      # 글이 가리키는 '4-2장' · '7-4장'의 닻

    def strings(b):
        if b["t"] in ("h", "p"):
            return [b["s"]]
        if b["t"] == "table":
            return b["head"] + [c for r in b["rows"] for c in r]
        if b["t"] in ("ul", "ol"):
            return [it["s"] for it in b["items"]] + [s for it in b["items"] for s in it.get("sub", [])]
        return []
    assert all(p.exists() for p in blueprint.EXTRA_IMG.values())
    imgs = {p.stem for p in (blueprint.DOC / "img").glob("*.png")} | set(blueprint.EXTRA_IMG)
    assert any(b["t"] == "img" and b["name"] == "battery_pack" for b in secs["bom"])            # 팩 주문 그림이 구매 목록에 실린다
    for sec in secs.values():
        for b in sec:
            assert b["t"] != "img" or b["name"] in imgs, b
            for s in strings(b):
                for m in blueprint._LINK.finditer(s):                 # 저장소 파일로 가는 링크가 남으면 페이지에서 깨진다
                    assert m.group(2).startswith(("http://", "https://", "#")), s


def test_page_source_draws_every_document_section():
    page = (blueprint.WEB / "index.html").read_text(encoding="utf-8")
    for tab in ("model", "datum", "parts", "buy", "prep", "assembly", "wiring", "firmware", "check"):
        assert f'href="#{tab}"' in page and f'id="view-{tab}"' in page, tab
    for name in ("bom", "prints_head", "prints_tail", "prep", "servo", "asm", "wiring", "bringup", "fw", "moves", "real", "care", "check_line"):
        assert f"G.{name}" in page, name

