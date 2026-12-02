"""단계 0 산출물: 모델 내보내기, XL430 공식 STEP 대조, 렌더, 대조 결과 문서.

    source env.sh
    python -m cad.stage0                 # 전부(약 5분)
    python -m cad.stage0 --no-compare    # 대조 생략(내보내기·그림만)

만드는 것
- out/step/*.step, out/stl/*.stl                     (커밋하지 않음)
- out/renders/stage0/*.png → docs/reports/stage0/에 복사(커밋)
- docs/reports/stage0_checks.md                      (자동 숫자, 커밋)
- out/reports/stage0_checks.json
"""
from __future__ import annotations

import argparse
import json
import shutil
import time

import numpy as np
from build123d import Compound, Face, Keep, Location, Plane, Pos, Rot, split

from cad import ROOT, compare, export, figures, render
from cad.params import load
from cad.parts import dummy_phone, phone, xl430

REPORT_DIR = ROOT / "docs" / "reports"
FIG_DIR = REPORT_DIR / "stage0"
RENDER_DIR = ROOT / "out" / "renders" / "stage0"
CRITERION_MM = 0.1  # SPEC 11장 단계 0 완료 기준: XL430 외형이 공식 STEP과 0.1 mm 이내

# 그림 색(RGBA)
C_BODY = (0.24, 0.25, 0.28, 1)
C_DISC = (0.72, 0.73, 0.76, 1)
C_WIN = (0.95, 0.55, 0.15, 1)
C_PHONE = (0.55, 0.57, 0.62, 1)
C_SCREEN = (0.10, 0.12, 0.16, 1)
C_PRINT = (0.86, 0.86, 0.82, 1)
C_LID = (0.70, 0.78, 0.86, 1)
C_BALLAST = (0.55, 0.36, 0.26, 1)
VENDOR_COLORS = {
    "DC11_A01_DUMMY": (0.25, 0.25, 0.27, 1), "DC11_A01_CASE_CVR_DUMMY": (0.45, 0.45, 0.5, 1),
    "B3B-EH": (0.95, 0.95, 0.9, 1), "DC11_A01_IDLER_DUMMY": (0.55, 0.55, 0.6, 1),
    "DC11_A01_IDLER_CAP_DUMMY": (0.7, 0.7, 0.75, 1), "DC11_A01_SPACER_DUMMY": (0.35, 0.35, 0.4, 1),
    "FHS_M2_5X10": (0.8, 0.7, 0.3, 1), "DX124_SCREW-COVER": (0.8, 0.3, 0.3, 1),
    "DC11_A01_IDLER_SCREW": (0.8, 0.7, 0.3, 1),
}

SERVO_VIEWS = {
    "혼 쪽(+z)": ((0, 0, 1), (0, 1, 0)),
    "옆(+x)": ((1, 0, 0), (0, 1, 0)),
    "윗끝(+y)": ((0, 1, 0), (0, 0, 1)),
    "등각": ((1, 0.6, 1.2), (0, 1, 0)),
}
ROBOT_VIEWS = {
    "정면(+x)": ((1, 0, 0), (0, 0, 1)),
    "옆(+y, 로봇 왼쪽)": ((0, 1, 0), (0, 0, 1)),
    "위(+z)": ((0, 0, 1), (1, 0, 0)),
    "등각": ((1, 0.75, 0.6), (0, 0, 1)),
}


def _log(t0, msg):
    print(f"[{time.time() - t0:6.1f}s] {msg}", flush=True)


def export_all(P):
    body, horn, idler = xl430.body(P), xl430.horn(P), xl430.idler(P)
    body.label, horn.label, idler.label = "xl430_body", "xl430_horn", "xl430_idler"
    out = {"xl430_model": export.export(Compound(children=[body, horn, idler], label="XL430-W250-T params model"),
                                        "xl430_model")}
    out["phone_s23u_envelope"] = export.export(phone.envelope(P), "phone_s23u_envelope")
    # 더미 몸체는 화면 쪽(+Z)을 베드에, 뚜껑은 바깥면(-Z)을 베드에 둔다
    out["dummy_phone_body"] = export.export(dummy_phone.body(P), "dummy_phone_body", print_rot=Rot(180, 0, 0))
    out["dummy_phone_lid"] = export.export(dummy_phone.lid(P), "dummy_phone_lid", print_rot=Location())
    return out


def _vendor_items(P):
    v = xl430.vendor(P)
    return [render.Item(c.label, s, VENDOR_COLORS.get(c.label, (0.5, 0.5, 0.5, 1))) for c in v.children for s in c.solids()]


def _model_items(P, windows=True):
    items = [render.Item("body", xl430.body(P), C_BODY), render.Item("horn", xl430.horn(P), C_DISC),
             render.Item("idler", xl430.idler(P), C_DISC)]
    if windows:
        W = P.servo.body[0]
        for f in xl430.cable_windows(P):
            sx = np.sign(f.center().X)
            # 그림에서만 면을 살짝 바깥으로 띄워 겹침 깜빡임을 피한다
            items.append(render.Item("cable_window", Pos(sx * W * 0.002, 0, 0) * Face(f.wrapped), C_WIN))
    return items


def servo_figures(P, t0):
    vend, mod = _vendor_items(P), _model_items(P)
    ppm = 12.0
    panels_v, panels_m = [], []
    for name, (d, u) in SERVO_VIEWS.items():
        img, info = render.render_view(vend, d, u, ppm=ppm)
        render.save_png(img, RENDER_DIR / f"xl430_vendor_{list(SERVO_VIEWS).index(name)}.png")
        panels_v.append((img, f"공식 STEP · {name}", info["px_per_mm"] if name != "등각" else None))
        img, info = render.render_view(mod, d, u, ppm=ppm)
        render.save_png(img, RENDER_DIR / f"xl430_model_{list(SERVO_VIEWS).index(name)}.png")
        panels_m.append((img, f"모델(params) · {name}", info["px_per_mm"] if name != "등각" else None))
    _log(t0, "XL430 렌더")
    return figures.panel_sheet(
        panels_v + panels_m, RENDER_DIR / "xl430_compare.png",
        "XL430-W250-T: 공식 STEP(위) vs params로 다시 그린 모델(아래)",
        note="좌표 = STEP 좌표계(원점 = 출력축 위·몸체 두께 가운데, +z 혼 쪽, +y 가까운 끝면). "
             "주황 = 커넥터 케이블 창(±x 두 옆면, 브래킷이 막으면 안 됨). 모델은 오목한 곳을 채워 그린다.")


def phone_figures(P, t0):
    rot = phone.mount_location(P)
    env = phone.envelope(P)
    w, l, t = phone.dims(P)
    screen = Face.make_rect(w, l, Plane(origin=(0, 0, t / 2 * 1.02), z_dir=(0, 0, 1)))  # 그림에서만 살짝 띄움
    items = [render.Item("phone", rot * env, C_PHONE), render.Item("screen", rot * screen, C_SCREEN)]
    ppm = 4.0
    panels = []
    for name, (d, u) in ROBOT_VIEWS.items():
        img, info = render.render_view(items, d, u, ppm=ppm)
        title = name + (" — 왼쪽 끝이 폰 윗변(앞 카메라)" if name.startswith("정면") else "")
        panels.append((img, title, info["px_per_mm"] if name != "등각" else None))
    _log(t0, "폰 렌더")
    corner = ("모서리 반경이 TBD라 각진 상자(실제 폰을 감싸는 바깥 모양)로 그렸다." if phone.is_envelope(P)
              else f"모서리 반경 {P.phone.s23_ultra.corner_radius} mm(실측). 카메라 섬·구멍은 그리지 않았다.")
    note = ("로봇 좌표계(x 앞, y 왼쪽, z 위)로 장착 방향만 맞춘 그림(위치는 단계 1·2). 정면 그림의 왼쪽 끝 = 폰 윗변 = 앞 카메라 쪽. "
            + corner)
    return figures.panel_sheet(panels, RENDER_DIR / "phone.png",
                               f"{P.phone.model} 외형 {l:g} × {w:g} × {t:g} mm, 가로 장착(화면 = 로봇 앞)", note=note)


def dummy_figures(P, t0, s, out_dir=None):
    """더미 폰 그림: 뒤(뚜껑 뺌), 화면 쪽, 칸 단면, 나사 단면, 분해."""
    out_dir = out_dir or RENDER_DIR
    body, lid = dummy_phone.body(P), dummy_phone.lid(P)
    slabs = dummy_phone.ballast_slabs(P)
    w, l, t = phone.dims(P)
    base = [render.Item("body", body, C_PRINT)] + [render.Item("ballast", b, C_BALLAST) for b in slabs]
    ppm = 4.0
    panels = []
    img, info = render.render_view(base, (0, 0, -1), (0, 1, 0), ppm=ppm)
    panels.append((img, f"뒤에서(뚜껑 뺌): 추 칸 {s['n_cells']}개, 나사 보스 {P.dummy_phone.screws}개", info["px_per_mm"]))
    img, info = render.render_view([render.Item("body", body, C_PRINT), render.Item("lid", lid, C_LID)],
                                   (0, 0, -1), (0, 1, 0), ppm=ppm)
    panels.append((img, "뒤 뚜껑(접시머리 나사 자리)", info["px_per_mm"]))

    def section(x, y_hi, label):
        cut = Plane.YZ.offset(x)
        sec = [render.Item("body", split(body, cut, keep=Keep.TOP), C_PRINT),
               render.Item("lid", split(lid, cut, keep=Keep.TOP), C_LID)] + \
              [render.Item("ballast", split(b, cut, keep=Keep.TOP), C_BALLAST) for b in slabs]
        img, info = render.render_view(sec, (-1, 0, 0), (0, 0, 1), ppm=ppm * 4,
                                       bounds=((x, y_hi - l / 5, -t / 2), (x, y_hi, t / 2)))
        panels.append((img, label, info["px_per_mm"]))

    section(dummy_phone.layout(P)["cavity"][0] / 4, l / 2, "칸 단면(윗변 쪽 끝, 위 = 화면 쪽)")
    sx, sy = max(dummy_phone.screw_positions(P))
    section(sx, sy + l / 10, f"나사 단면(X={sx:.1f}): 보스·인서트 구멍·접시 자리")
    gap = t * 3
    ex = [render.Item("body", body, C_PRINT), render.Item("lid", Pos(0, 0, -2 * gap) * lid, C_LID)] + \
         [render.Item("ballast", Pos(0, 0, -gap) * b, C_BALLAST) for b in slabs]
    img, info = render.render_view(ex, (1.0, -0.35, -0.6), (0, 1, 0), ppm=ppm)
    panels.append((img, "분해: 몸체 · 추 · 뚜껑", None))
    _log(t0, "더미 폰 렌더")
    d = P.dummy_phone
    note = (f"출력물 {s['mass_body'] + s['mass_lid']:.1f} g(PLA {P.print.density} g/cm³ 꽉 찬 출력 가정) + 추 {s['mass_ballast']:.1f} g "
            f"= {d.weight_material} {s['mass_brass']:.1f} g + {d.weight_binder} {s['mass_epoxy']:.1f} g(볼 채움률 {d.weight_packing:.2f}, 칸의 "
            f"{s['fill'] * 100:.0f}%) = {s['mass_total']:.1f} g. 뚜껑은 M2 접시머리 {P.dummy_phone.screws}개 + 열압입 인서트. "
            "껍데기를 조립해 저울로 잰 뒤 남은 무게를 추로 맞춘다.")
    return figures.panel_sheet(panels, out_dir / "dummy_phone.png",
                               f"더미 폰: 폰과 같은 외형 {l:g} × {w:g} × {t:g} mm, 총 {P.dummy_phone.mass} g", note=note, ncols=5,
                               cell_in=3.6)


def run_compare(P, t0) -> dict:
    m = xl430.model(P)
    v = Compound(xl430.vendor(P).solids())
    res = {"criterion_mm": CRITERION_MM}
    res["bbox"] = compare.bbox_diff(m, v)
    _log(t0, "bbox")
    sil = compare.compare_silhouettes(m, v)
    res["silhouette"] = {ax: {"hausdorff": r["hausdorff"], "area_model": r["area_model"], "area_vendor": r["area_vendor"],
                              "holes_vendor": [list(h.bounds) for h in r["holes_vendor"]]} for ax, r in sil.items()}
    _log(t0, "윤곽")
    figures.outline_sheet(sil, RENDER_DIR / "xl430_outline.png", "XL430 바깥 윤곽 겹침: 공식 STEP vs 모델",
                          {"x": "옆에서(x 방향, 가로 y · 세로 z)", "y": "끝면에서(y 방향, 가로 x · 세로 z)",
                           "z": "혼 쪽에서(z 방향, 가로 x · 세로 y)"})
    c = compare.containment(v, m)
    res["containment"] = {k: (list(map(float, x)) if k == "worst_point" and x is not None else x)
                          for k, x in c.items()}
    _log(t0, "감쌈")
    rows = compare.compare_features(P, v, m, CRITERION_MM)
    res["features"] = [{k: (float(x) if isinstance(x, (np.floating,)) else x) for k, x in r.items()} for r in rows]
    res["volume_model"] = m.volume
    res["volume_vendor"] = sum(s.volume for s in v.solids())
    _log(t0, "구멍·원판")
    return res


def verdict(res) -> dict:
    crit = res["criterion_mm"]
    bbox = max(abs(x) for x in res["bbox"].values())
    sil = max(r["hausdorff"] for r in res["silhouette"].values())
    cont = res["containment"]["max_out"]
    feats = res["features"]
    f_ok = all(r["found_vendor"] and r["found_model"] for r in feats)
    f_err = max(max(r.get("center_err", 0), r.get("d_err", 0), r.get("depth_err", 0)) for r in feats)
    return {"bbox": bbox, "silhouette": sil, "containment": cont, "features_found": f_ok, "features_err": f_err,
            "pass": bbox <= crit and sil <= crit and cont <= crit and f_ok and f_err <= crit}


def write_checks_md(P, res, s, exports) -> None:
    v = verdict(res) if res else None
    L = []
    L.append("# 단계 0 자동 확인 결과\n")
    L.append(f"`python -m cad.stage0`가 만든 숫자다. params 버전 {P.version}.\n")
    if v:
        ok = lambda b: "통과" if b else "실패"  # noqa: E731
        L.append("## XL430 모델 vs 공식 STEP (기준 0.1 mm)\n")
        L.append("| 항목 | 값 | 판정 |\n| --- | --- | --- |")
        L.append(f"| 바깥 범위(bbox) 6개 값의 최대 차 | {v['bbox']:.4f} mm | {ok(v['bbox'] <= CRITERION_MM)} |")
        for ax, r in res["silhouette"].items():
            L.append(f"| 바깥 윤곽 최대 차({ax} 방향 정사영) | {r['hausdorff']:.4f} mm | {ok(r['hausdorff'] <= CRITERION_MM)} |")
        c = res["containment"]
        L.append(f"| 원본 겉면 점이 모델 밖으로 나간 최대 거리(점 {c['points']:,}개) | {c['max_out']:.4f} mm | "
                 f"{ok(c['max_out'] <= CRITERION_MM)} |")
        nf = len(res["features"])
        L.append(f"| 구멍·원판 {nf}곳 위치·지름·깊이 최대 차 | {v['features_err']:.4f} mm | "
                 f"{ok(v['features_found'] and v['features_err'] <= CRITERION_MM)} |")
        L.append(f"\n**종합: {ok(v['pass'])}**\n")
        L.append(f"- 부피: 모델 {res['volume_model']:,.0f} mm³, 원본 {res['volume_vendor']:,.0f} mm³ "
                 "(모델은 케이블 창·라벨 홈·속 공간을 채운 바깥 모양이라 더 크다).")
        holes = res["silhouette"]["x"]["holes_vendor"]
        if holes:
            hb = "; ".join(f"(y {h[0]:.1f}…{h[2]:.1f}, z {h[1]:.1f}…{h[3]:.1f})" for h in holes)
            L.append(f"- 원본은 옆(x 방향)에서 보면 뚫린 통로가 있다: {hb}. 몸체 뒤쪽 케이블 통로다. "
                     "바깥 윤곽 비교에서는 메우고, 모델도 채워 그렸다.")
        L.append("\n| 구멍·원판 | 지름 | 원본 | 모델 | 중심 차 | 지름 차 | 깊이(원본/모델) |")
        L.append("| --- | --- | --- | --- | --- | --- | --- |")
        for r in res["features"]:
            dep = (f"{r['depth_vendor']:.2f} / {r['depth_model']:.2f}" if "depth_vendor" in r else "—")
            L.append(f"| {r['name']} | {r['d']:g} | {'있음' if r['found_vendor'] else '없음'} | "
                     f"{'있음' if r['found_model'] else '없음'} | {r.get('center_err', float('nan')):.3f} | "
                     f"{r.get('d_err', float('nan')):.3f} | {dep} |")
    L.append("\n## 더미 폰 질량\n")
    L.append("| 항목 | 값 |\n| --- | --- |")
    L.append(f"| 몸체(PLA) | {s['mass_body']:.1f} g |")
    L.append(f"| 뚜껑(PLA) | {s['mass_lid']:.1f} g |")
    L.append(f"| 추({P.dummy_phone.weight_material} + {P.dummy_phone.weight_binder}) | {s['mass_ballast']:.1f} g = 칸 {s['n_cells']}개 × {s['ballast_per_cell']:.1f} g |")
    L.append(f"| 합계 | {s['mass_total']:.1f} g (목표 dummy_phone.mass {P.dummy_phone.mass} g) |")
    L.append(f"| 추 부피 / 칸 부피(볼 채움률 {P.dummy_phone.weight_packing:.2f}) | {s['ballast_volume'] / 1000:.1f} cm³ / "
             f"{s['cell_volume'] / 1000:.1f} cm³ = {s['fill'] * 100:.0f}% |")
    com = [round(c, 2) + 0.0 for c in s["com"]]
    L.append(f"| 무게중심(폰 좌표, mm) | ({com[0]:.2f}, {com[1]:.2f}, {com[2]:.2f}) — +Z가 화면 쪽 |")
    L.append("\n## 내보낸 파일\n")
    for name, (step, stl) in exports.items():
        L.append(f"- {name}: `{step.relative_to(ROOT)}`, `{stl.relative_to(ROOT)}`")
    L.append("\n## 아직 TBD인 params\n")
    L.append(", ".join(f"`{p}`" for p in P.tbd_paths()))
    (REPORT_DIR / "stage0_checks.md").write_text("\n".join(L) + "\n", encoding="utf-8")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--no-compare", action="store_true", help="공식 STEP 대조를 건너뛴다")
    args = ap.parse_args(argv)
    t0 = time.time()
    P = load()
    RENDER_DIR.mkdir(parents=True, exist_ok=True)
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    exports = export_all(P)
    _log(t0, "STEP·STL 내보내기")
    s = dummy_phone.summary(P)
    figs = [servo_figures(P, t0), phone_figures(P, t0), dummy_figures(P, t0, s)]
    res = None
    if not args.no_compare:
        res = run_compare(P, t0)
        figs.append(RENDER_DIR / "xl430_outline.png")
        out = ROOT / "out" / "reports"
        out.mkdir(parents=True, exist_ok=True)
        (out / "stage0_checks.json").write_text(json.dumps({**res, "verdict": verdict(res), "dummy": s}, ensure_ascii=False,
                                                           indent=1, default=float), encoding="utf-8")
        print("판정:", verdict(res))
    write_checks_md(P, res, s, exports)
    for f in figs:
        shutil.copy2(f, FIG_DIR / f.name)
    _log(t0, f"끝 — 그림 {len(figs)}장을 {FIG_DIR.relative_to(ROOT)}에 복사")


if __name__ == "__main__":
    main()
