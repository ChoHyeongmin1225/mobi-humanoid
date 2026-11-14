"""사서 쓰는 부품의 외곽 형상(cad/parts/bought.py, params v0.17): 잰 값 그대로인지, 설계 상자 안에 있는지, 다른 부품과 겹치지 않는지."""
import math

import pytest

from cad import ROOT, bought as bx
from cad.assemblies import robot
from cad.params import load
from cad.parts import bought, torso


@pytest.fixture(scope="module")
def P():
    return load()


@pytest.fixture(scope="module")
def parts(P):
    return {p.name: p for p in robot.part_list(P)}


def _bb(s):
    b = s.bounding_box()
    return (b.min.X, b.min.Y, b.min.Z), (b.max.X, b.max.Y, b.max.Z)


def _prim_bb(p):
    lo = [min(pr.bounds()[0][k] for pr in p.add) for k in range(3)]
    hi = [max(pr.bounds()[1][k] for pr in p.add) for k in range(3)]
    return lo, hi


def test_each_outline_is_one_solid(P):
    for name, s in bx.local_solids(P).items():
        assert len(s.solids()) == 1 and s.volume > 0, name


def test_opencr_outline_follows_measured_values(P):
    oc, c = P.opencr, P.torso.controller
    lo, hi = _bb(bought.opencr(P))
    assert lo[0] == pytest.approx(oc.board_x[0]) and hi[0] == pytest.approx(oc.board_x[1])
    assert hi[1] == pytest.approx(oc.board_y[1])
    assert lo[1] == pytest.approx(min(e.y[0] for e in oc.edge_parts.values()), abs=0.06)      # 짧은 변 밖으로 나온 전원 스위치
    assert hi[2] == pytest.approx(c.above_board)                                             # 가장 높은 부품(Deans)
    assert lo[2] == pytest.approx(-(c.board_t + c.below_board), abs=0.02)                     # 아랫면 아래 가장 낮은 부품
    xs = sorted({round(x, 3) for x, _y in bought.opencr_holes(P)})
    ys = sorted({round(y, 3) for _x, y in bought.opencr_holes(P)})
    assert ys[1] - ys[0] == pytest.approx(c.mount_holes.pitch[0]) and xs[1] - xs[0] == pytest.approx(c.mount_holes.pitch[1])
    boxes = dict(bought.opencr_boxes(P))
    for conn, name in (("power_in", "deans_power_in"), ("ttl_to_hub", "jst_b3b_eh_3"), ("uart_xiao", "conn_uart2"), ("micro_usb", "micro_usb")):
        k, b = oc.connectors[conn], boxes[name]                                               # 쓰는 커넥터 자리(금지 공간의 바탕)가 같은 부품이다
        assert b[0] == pytest.approx(k.x[0], abs=0.06) and b[1] == pytest.approx(k.x[1], abs=0.06), conn
        assert b[2] == pytest.approx(k.y[0], abs=0.06) and b[3] == pytest.approx(k.y[1], abs=0.06), conn
    lows = [n for n, b in boxes.items() if b[5] > 0 and b[5] <= oc.outline.top_min]
    assert lows == []                                                                         # 낮은 부품은 넣지 않았다


def test_true_shapes_stay_inside_design_boxes(P, parts):
    """정밀 형상은 붙이는 상자(설계 외곽) 안에 있다. 알려진 예외: OpenCR 짧은 변 밖 부품(옆벽을 따 낸 자리), 배터리 BMS 자리(셀 칸 위), 허브 커넥터(기판 뒤),
    충전 모듈 USB-C(뒤벽 구멍 속으로)."""
    e = 1e-6
    lo, hi = _bb(parts["opencr"].solid)
    plo, phi = _prim_bb(parts["opencr"])
    assert plo[0] - e <= lo[0] and hi[0] <= phi[0] + e and plo[2] - e <= lo[2] and hi[2] <= phi[2] + e and plo[1] - e <= lo[1]
    assert hi[1] - phi[1] == pytest.approx(4.0, abs=0.01)                    # 전원 스위치가 기판 끝 밖으로 4.0
    m = P.torso.controller.envelope_margin
    assert lo[0] - plo[0] == pytest.approx(m, abs=0.02) and phi[0] - hi[0] == pytest.approx(m)   # 앞뒤로는 여유 2.0이 그대로 남는다

    lo, hi = _bb(parts["xiao"].solid)
    plo, phi = _prim_bb(parts["xiao"])
    assert lo == pytest.approx(plo, abs=1e-3) and hi == pytest.approx(phi, abs=1e-3)   # XIAO 상자 = 형상의 범위

    lo, hi = _bb(parts["battery"].solid)
    plo, phi = _prim_bb(parts["battery"])
    assert lo == pytest.approx(plo) and hi[:2] == pytest.approx(phi[:2])
    assert hi[2] - phi[2] == pytest.approx(P.battery_pack.bms_h_max)

    lo, hi = _bb(parts["power_hub"].solid)
    plo, phi = _prim_bb(parts["power_hub"])
    hb = P.torso_parts.hub_board
    assert lo[1:] == pytest.approx(plo[1:]) and hi == pytest.approx(phi)
    assert plo[0] - lo[0] == pytest.approx(max(hb.pin_header_h, hb.header_h))


def test_charger_outline_sits_at_back_wall_hole(P, parts):
    """충전 모듈: USB-C 단자 가운데가 뒤벽 구멍 가운데, 단자는 구멍 안에(벽 바깥 면을 넘지 않고), 나머지는 예약 공간(붙이는 상자) 안."""
    T = torso.layout(P, robot.frames(P))
    tp, ch = P.torso_parts, P.torso_parts.charger
    m = ch.model
    lo, hi = _bb(parts["charger"].solid)
    plo, phi = _prim_bb(parts["charger"])
    assert T["xb"] < lo[0] == pytest.approx(T["x_back_in"] - m.usb_c.overhang)          # 단자 끝: 뒤벽 두께 안
    assert hi[0] <= phi[0] + 1e-6 and plo[1] - 1e-6 <= lo[1] and hi[1] <= phi[1] + 1e-6 and plo[2] - 1e-6 <= lo[2] and hi[2] <= phi[2] + 1e-6
    uy, uz = bought.charger_usb(P)
    cx, cy, cz = torso.charger_center(P, T)
    assert cy + uy == pytest.approx(ch.y) and cz + uz == pytest.approx(torso.charger_z(P, T))
    w, h = tp.port_usb_c
    assert m.usb_c.w < w and (m.usb_c.z[1] - m.usb_c.z[0]) < h                         # 단자가 구멍보다 작다
    assert hi[2] - lo[2] == pytest.approx(m.board[2] + max(r[5] for r in m.parts))      # 두께 = 기판 + 가장 높은 부품(인덕터)
    assert tuple(ch.board) == tuple(m.board)[:2]                                        # 지금은 받은 모델 크기 그대로(스스로 정한 것 55)


def test_charger_fit_keeps_part_sizes_and_scales_positions(P):
    """기판 크기를 바꾸면(판매처 표기 40 × 37) 부품 크기는 그대로, 자리만 비례해서 옮긴다."""
    ch = P.torso_parts.charger
    m = ch.model
    board = tuple(ch.size)[:2]
    s0, s1 = bought.charger(P), bought.charger(P, board=board)
    (lo0, hi0), (lo1, hi1) = _bb(s0), _bb(s1)
    assert hi1[0] - lo1[0] == pytest.approx(board[0] + m.usb_c.overhang) and hi1[1] - lo1[1] == pytest.approx(board[1])
    assert (lo1[2], hi1[2]) == pytest.approx((lo0[2], hi0[2]))
    grow = (board[0] * board[1] - m.board[0] * m.board[1]) * m.board[2]                 # 늘어난 것은 기판 부피뿐
    assert s1.volume - s0.volume == pytest.approx(grow, rel=1e-3)
    sx, sy = bought.charger_scale(P, board)
    assert bought.charger_usb(P, board)[0] == pytest.approx(m.usb_c.y * sy) and sx == pytest.approx(board[0] / m.board[0])


def test_xiao_sits_on_sockets_with_header_spacer(P, parts):
    T = torso.layout(P, robot.frames(P))
    B = torso.board_frame(P, T)
    hb, xi = P.torso_parts.hub_board, P.torso_parts.xiao
    lo, hi = _bb(parts["xiao"].solid)
    assert hi[0] == pytest.approx(B["x0"] - hb.header_h - xi.header_spacer)         # 아랫면 = 소켓 윗면 + 핀 헤더 받침
    assert hi[0] - lo[0] == pytest.approx(xi.size[2]) and xi.size[2] == pytest.approx(xi.board_t + xi.usb_c.h)
    yc, zc = torso.hub_hole(P, T, *hb.xiao_center)
    assert (hi[1] - yc) - (yc - lo[1]) == pytest.approx(2 * xi.pin_rows.offset + xi.usb_c.overhang, abs=1e-3)   # USB-C가 +y(뒤에서 보아 왼쪽)
    assert (lo[2] + hi[2]) / 2 == pytest.approx(zc) and hi[2] - lo[2] == pytest.approx(xi.size[1])
    H = bought.hub_layout()
    assert list(H["xiao"]["size_mm"]) == [xi.size[0], xi.size[1]] and H["xiao"]["usb"] == "left"
    rows = [q["holes"][0][1] for q in H["parts"] if str(q["id"]).startswith("XS")]
    assert abs(rows[0] - rows[1]) * hb.grid == pytest.approx(xi.pin_rows.row_gap)   # 소켓 두 줄 사이 = XIAO 핀 줄 사이


def test_hub_blocks_follow_layout_file(P):
    H = bought.hub_layout()
    hb = P.torso_parts.hub_board
    names = [n for n, _s in bought.hub_blocks(P)]
    assert names == [p["id"] for p in H["ports"]] + ["XS1", "XS2", "P1", "P2"]
    for (name, s), p in zip(bought.hub_blocks(P), H["ports"]):
        lo, hi = _bb(s)
        x, y = bought.hub_xy(P, p["col"], H["rows"]["VDD"])
        assert (lo[0] + hi[0]) / 2 == pytest.approx(x) and (lo[1] + hi[1]) / 2 == pytest.approx(y), name   # 가운데 핀(VDD) 위
        assert [h - l for l, h in zip(lo, hi)] == pytest.approx(list(hb.port_body))
    lo, hi = _bb(bought.hub(P))
    assert hi[0] - lo[0] == pytest.approx(hb.n[0] * hb.grid) and hi[1] - lo[1] == pytest.approx(hb.n[1] * hb.grid)
    assert lo[2] == pytest.approx(-hb.t) and hi[2] == pytest.approx(max(hb.pin_header_h, hb.header_h))


def test_battery_outline_is_wrapped_column_with_bms(P):
    sx, sy, sz, cell = bought.battery_size(P)
    bms = P.battery_pack.bms_h_max
    s = bought.battery(P)
    lo, hi = _bb(s)
    assert lo == pytest.approx((-sx / 2, -sy / 2, -sz / 2)) and hi == pytest.approx((sx / 2, sy / 2, sz / 2 + bms))
    assert s.volume == pytest.approx(sx * sy * (sz + bms) - (1 - math.pi / 4) * cell * cell / 2 * sy, rel=1e-4)   # 아래만 둥글다


def test_step_export_roundtrip(tmp_path, P):
    from build123d import export_step, import_step
    for name, s in bx.local_solids(P).items():
        f = tmp_path / f"{name}.step"
        export_step(s, str(f))
        r = import_step(str(f))
        assert r.volume == pytest.approx(s.volume, rel=1e-6), name
        assert _bb(r)[0] == pytest.approx(_bb(s)[0], abs=1e-4) and _bb(r)[1] == pytest.approx(_bb(s)[1], abs=1e-4), name


def test_placement_table_matches_part_solids(P, parts):
    """제 좌표계 형상 + 자리 표 = 부품 솔리드(로봇 좌표)."""
    loc = bx.locations(P)
    for name, s in bx.local_solids(P).items():
        a, b = _bb(loc[name] * s), _bb(parts[name].solid)
        assert a[0] == pytest.approx(b[0], abs=1e-6) and a[1] == pytest.approx(b[1], abs=1e-6), name


@pytest.mark.slow
def test_no_overlap_with_other_parts(P):
    assert bx.clashes(P, log=lambda *_a: None) == []


@pytest.mark.slow
def test_opencr_table_matches_official_step(P):
    if not (ROOT / "vendor" / "robotis" / "OpenCR_REVH.step").exists():
        pytest.skip("공식 STEP 없음 — python -m cad.vendor fetch")
    assert bx.measure_opencr(P, log=lambda *_a: None) == []


@pytest.mark.slow
def test_xiao_values_match_official_model(P):
    if not (ROOT / "vendor" / "seeed" / "seeed-studio-xiao-esp32s3-3d_model.zip").exists():
        pytest.skip("공식 3D 모델 없음 — python -m cad.vendor fetch")
    assert bx.measure_xiao(P, log=lambda *_a: None) == []


@pytest.mark.slow
def test_charger_values_match_given_model(P):
    from cad.vendor import MANUAL
    if not all((ROOT / k).exists() for k in MANUAL):
        pytest.skip("사용자가 준 충전 모듈 모델 없음(로그인해서 손으로 받는 파일)")
    assert bx.measure_charger(P, log=lambda *_a: None) == []
