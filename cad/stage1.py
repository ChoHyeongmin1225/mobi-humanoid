"""단계 1 산출물: 골격·상자 모델 MJCF, 참고 그림 겹침, 관절 범위 간섭, 전장 배치 두 안, 정적 토크.

    source env.sh
    python -m cad.stage1          # 약 1분

만드는 것
- sim/mjcf/box_backpack.xml, box_inside.xml   (생성 파일, 커밋)
- out/renders/stage1/*.png → docs/reports/stage1/에 복사(커밋)
- docs/reports/stage1_checks.md               (자동 숫자, 커밋)
- out/reports/stage1.json
"""
from __future__ import annotations

import json
import shutil
import time

import mujoco
import numpy as np

from cad import ROOT, figures, refs, render
from cad.assemblies import skeleton as sk
from cad.params import load
from cad.parts import dummy_phone
from sim.scripts import gen_mjcf, range_sweep, static_torque

REPORT_DIR = ROOT / "docs" / "reports"
FIG_DIR = REPORT_DIR / "stage1"
RENDER_DIR = ROOT / "out" / "renders" / "stage1"
CRIT = 0.10  # SPEC 11장 단계 1: 키·머리 폭·다리 길이·어깨 폭 오차 10% 이내
PLACEMENT_LABEL = {"backpack": "등 뒤 백팩", "inside": "몸통 안"}
POSE_LABEL = {"stand": "서기(무릎 30°)", "single_leg": "한 발 서기", "squat": "쪼그려 앉기",
              "arms_forward": "팔 앞으로 수평", "arms_side": "팔 옆으로 수평"}
VIEWS = {"front": ((1, 0, 0), (0, 0, 1)), "side": ((0, 1, 0), (0, 0, 1)), "top": ((0, 0, 1), (-1, 0, 0)),
         "iso": ((1.0, 0.8, 0.55), (0, 0, 1))}
VIEW_LABEL = {"front": "정면(+x)", "side": "옆(+y, 왼쪽에서)", "top": "위(+z, 앞이 아래)", "iso": "등각"}


def _log(t0, msg):
    print(f"[{time.time() - t0:6.1f}s] {msg}", flush=True)


def _hide_floor(xml):
    """그림용: 바닥 줄을 뺀다(바닥이 화면을 가리지 않게)."""
    return "\n".join(line for line in xml.splitlines() if '<geom name="floor"' not in line) + "\n"


def world_bounds(links, P, pad=0.0):
    lo, hi = sk.bounds(links)
    sole = sk.frames(P)["sole"]
    lo = np.array([lo[0], lo[1], lo[2] - sole]) - pad
    hi = np.array([hi[0], hi[1], hi[2] - sole]) + pad
    return lo, hi


# ---------------- 키·머리 폭·다리 길이·어깨 폭 ----------------
def _phone_len(P) -> float:
    from cad.parts import phone
    return phone.size(P, "case")[0]                       # v1.9: 머리 폭 = 1호기 폰(케이스) 길이


def metrics(P, links, cal):
    F = sk.frames(P)
    sole = F["sole"]
    lo, hi = sk.bounds(links)
    model = {
        "height": F["head_top"] - sole,
        "head_width": _phone_len(P),
        "hip_pitch_height": -sole,
        "crotch_to_sole": F["torso_bottom"] - sole,
        "shoulder_outer_width": P.arm.shoulder_outer_width,
        "max_width": hi[1] - lo[1],
    }
    r = P.refs_mm
    ref = {"height": r.height, "head_width": r.head[0], "hip_pitch_height": r.hip_pitch_height,
           "crotch_to_sole": r.crotch_to_sole, "shoulder_outer_width": r.shoulder_outer_width,
           "max_width": cal["front"]["max_width_mm"]}
    rows = []
    labels = {"height": "키(발바닥~머리 끝)", "head_width": "머리 폭", "hip_pitch_height": "다리 길이(고관절 피치 축 높이)",
              "crotch_to_sole": "다리 길이(가랑이~발바닥)", "shoulder_outer_width": "어깨 바깥 폭(피치 출력면 사이)",
              "max_width": "참고: 가장 넓은 폭(손 끝 사이)"}
    gate = {"height", "head_width", "hip_pitch_height", "shoulder_outer_width"}
    for k in labels:
        err = (model[k] - ref[k]) / ref[k]
        rows.append({"key": k, "label": labels[k], "model": model[k], "ref": ref[k], "err": err,
                     "gate": k in gate, "ok": abs(err) <= CRIT})
    return rows


# ---------------- 그림 ----------------
def box_views(P, t0):
    links = sk.build(P, "backpack")
    xml, _ = gen_mjcf.build_xml(P, "backpack")
    xml = _hide_floor(xml)
    lo, hi = world_bounds(links, P)
    ppm = 2.4
    panels = []
    for v, (d, u) in VIEWS.items():
        img, _, info = render.render_mjcf(xml, d, u, ppm, (lo, hi))
        render.save_png(img, RENDER_DIR / f"box_{v}.png")
        panels.append((img, VIEW_LABEL[v], info["px_per_mm"] if v != "iso" else None))
    _log(t0, "상자 모델 렌더")
    F = sk.frames(P)
    note = (f"영점 자세, 등 뒤 백팩 안. 키 {F['head_top'] - F['sole']:.0f} mm, 고관절 피치 축 높이 {-F['sole']:.0f}, "
            f"몸통 아랫면 {F['torso_bottom'] - F['sole']:.0f}, 어깨 피치 축 높이 {F['shoulder_z'] - F['sole']:.0f}. "
            "어두운 상자 = 서보 모듈, 검정 = 폰(화면), 속 상자는 안 보임.")
    return figures.panel_sheet(panels, RENDER_DIR / "box_model.png", "단계 1 상자 모델(MJCF): 정면·옆·위·등각",
                               note=note)


def overlay_views(P, cal, t0):
    links = sk.build(P, "backpack")
    xml, _ = gen_mjcf.build_xml(P, "backpack")
    xml = _hide_floor(xml)
    lo, hi = world_bounds(links, P)
    F = sk.frames(P)
    head_front = max(b.center[0] + b.size[0] / 2 for b in links["head"].boxes)
    anchors = {"front": (0.0, 0.0, 0.0), "side": (0.0, 0.0, 0.0), "top": (head_front, 0.0, F["head_top"] - F["sole"])}
    out = []
    for v in ("front", "side", "top"):
        c = cal[v]
        d, u = VIEWS[v]
        img, mask, info = render.render_mjcf(xml, d, u, c["ppm"], (lo, hi), ss=2)
        ma = render.world_to_px(anchors[v], info)
        ref = refs.load_rgb(v)
        comp = refs.overlay(ref, img, mask, c["anchor_px"], ma)
        render.save_png(comp, RENDER_DIR / f"overlay_{v}.png")
        out.append((comp, v))
    _log(t0, "참고 그림 겹침")
    return out


def overlay_sheet(P, comps, rows, out_path):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(17, 7.6), gridspec_kw={"width_ratios": [1.6, 0.85, 1.35]})
    names = {"front": "정면도(머리 폭 175 mm로 축척)", "side": "측면도(키로 축척)", "top": "위 그림(머리 폭으로 축척)"}
    for ax, (img, v) in zip(axes, comps):
        ax.imshow(img)
        ax.set_title(names[v], fontsize=11)
        ax.axis("off")
    txt = "   ".join(f"{r['label']}: 모델 {r['model']:.0f} / 그림 {r['ref']:.0f} ({r['err'] * 100:+.1f}%)"
                     for r in rows if r["gate"])
    fig.suptitle("참고 그림(흐리게) 위에 상자 모델(파랑, 빨간 윤곽)", fontsize=13)
    fig.text(0.01, 0.01, txt, fontsize=8.5)
    fig.tight_layout(rect=(0, 0.03, 1, 0.95))
    fig.savefig(out_path, dpi=100)
    plt.close(fig)
    return out_path


def electronics_views(P, t0):
    panels = []
    alpha = {"torso": 0.22, "backpack": 0.3}
    for side in sk.SIDES:  # 팔·어깨 상자도 비치게(옆에서 몸통 속이 보이게)
        for n in ("shoulder_block", "shoulder_roll_module", "elbow_module", "forearm", "hand"):
            alpha[f"{side}_{n}"] = 0.12
    for pl in sk.PLACEMENTS:
        links = sk.build(P, pl)
        xml, _ = gen_mjcf.build_xml(P, pl, alpha=alpha)
        xml = _hide_floor(xml)
        lo, hi = world_bounds(links, P)
        tsize, tc, _, bp = sk.electronics_layout(P, pl)
        zc = tc[2] - sk.frames(P)["sole"]
        lo = np.array([lo[0], lo[1], zc - tsize[2]])
        hi = np.array([hi[0], hi[1], zc + tsize[2]])
        for v in ("side", "top", "iso"):
            d, u = VIEWS[v]
            img, _, info = render.render_mjcf(xml, d, u, 3.0, (lo, hi))
            render.save_png(img, RENDER_DIR / f"electronics_{pl}_{v}.png")
            label = f"{PLACEMENT_LABEL[pl]} · {VIEW_LABEL[v]}"
            panels.append((img, label, info["px_per_mm"] if v != "iso" else None))
    _log(t0, "전장 배치 렌더")
    return figures.panel_sheet(panels, RENDER_DIR / "electronics.png",
                               "OpenCR(초록)·18650 3개(주황) 배치: 등 뒤 백팩(위 줄) vs 몸통 안(아래 줄)", ncols=3,
                               note="몸통은 반투명. 어두운 상자 = 서보(목 팬, 고관절 요 2, 어깨 피치 2). "
                                    "배터리는 두 안 모두 몸통 안 아래쪽(SPEC 7장). 몸통 안 안은 몸통이 커진다(표 참고).")


def pose_views(P, res, t0, placement="backpack"):
    xml, _ = gen_mjcf.build_xml(P, placement)
    M = static_torque.Model(xml)
    xml_r = _hide_floor(xml)
    links = sk.build(P, placement)
    lo, hi = world_bounds(links, P, pad=40.0)
    panels = []
    for name, r in res.items():
        M.place(r["angles"], r["base_pitch"], r["support"])
        img, _, info = render.render_mjcf(xml_r, (1.0, 0.75, 0.35), (0, 0, 1), 1.8, (lo, hi), qpos=M.d.qpos.copy())
        render.save_png(img, RENDER_DIR / f"pose_{name}.png")
        panels.append((img, POSE_LABEL[name], None))
    _log(t0, "자세 렌더")
    return figures.panel_sheet(panels, RENDER_DIR / "poses.png", "정적 토크를 잰 자세(등 뒤 백팩 안)", ncols=5,
                               cell_in=3.4,
                               note="발바닥은 바닥에 평평. 쪼그려 앉기는 몸통을 숙여, 한 발 서기는 두 다리를 나란히 옆으로 "
                                    "기울여 무게중심을 지지 발 위에 맞췄다.")


GROUPS = [("neck_pan", "목 팬"), ("neck_tilt", "목 틸트"), ("shoulder_pitch", "어깨 피치"), ("shoulder_roll", "어깨 롤"),
          ("elbow", "팔꿈치"), ("hip_yaw", "고관절 요"), ("hip_roll", "고관절 롤"), ("hip_pitch", "고관절 피치"),
          ("knee", "무릎"), ("ankle_pitch", "발목 피치"), ("ankle_roll", "발목 롤")]


def group_values(tau):
    out = {}
    for key, lab in GROUPS:
        vals = [abs(v) for j, v in tau.items() if j == key or j.endswith("_" + key)]
        out[lab] = max(vals)
    return out


# ---------------- 문서 ----------------
def fmt_angle(a):
    return "—" if a is None else f"{a:+.0f}°"


def write_checks(P, data):
    L = ["# 단계 1 자동 확인 결과\n", f"`python -m cad.stage1`가 만든 숫자다. params 버전 {P.version}.\n"]
    L.append("## 1. 참고 그림과 크기 비교(기준 ±10%)\n")
    L.append("| 항목 | 모델 | 그림 환산 | 차이 | 판정 |\n| --- | --- | --- | --- | --- |")
    for r in data["metrics"]:
        verdict = ("통과" if r["ok"] else "미달") if r["gate"] else "참고"
        L.append(f"| {r['label']} | {r['model']:.1f} | {r['ref']:.1f} | {r['err'] * 100:+.1f}% | {verdict} |")
    c = data["calibration"]
    L.append(f"\n그림 축척: 정면 {c['front']['ppm']:.3f} px/mm(머리 폭 {P.refs_mm.head[0]} mm), "
             f"측면 {c['side']['ppm']:.3f}(키 {c['side']['height_mm']:.1f} mm), 위 {c['top']['ppm']:.3f}(머리 폭).")
    L.append("\n## 2. 관절 범위 간섭(영점에서 한 관절씩, 구조 상자끼리)\n")
    for pl in sk.PLACEMENTS:
        rows, ctx = data["sweep"][pl]
        L.append(f"### {PLACEMENT_LABEL[pl]} 안\n")
        L.append("| 관절 | 방향 | 표 범위 끝 | 처음 닿는 각도 | 닿는 쌍 | 종류 |\n| --- | --- | --- | --- | --- | --- |")
        for r in rows + ctx:
            ctxs = f" (맥락 {', '.join(f'{k} {v:+g}°' for k, v in r['base'].items())})" if r["base"] else ""
            if r["hit"] is None:
                L.append(f"| {r['joint']}{ctxs} | {r['dir']} | {r['end']:+.0f}° | 닿지 않음 | | |")
            else:
                pairs = ", ".join(f"{a}–{b}" for a, b in r["pairs"])
                L.append(f"| {r['joint']}{ctxs} | {r['dir']} | {r['end']:+.0f}° | **{r['hit']:+.0f}°** | {pairs} | "
                         f"{range_sweep.classify(r['pairs'])} |")
        L.append(f"\n영점에서 이미 겹쳐 검사에서 뺀 쌍: {', '.join(f'{a}–{b}' for a, b in data['baseline'][pl])}\n")
    L.append("## 3. 정적 관절 토크(N·m, 절댓값)\n")
    cont, peak = data["limits"]
    L.append(f"연속 기준 {cont:.2f} N·m(스톨 {P.servo.stall_torque_nm[P.torque_gate.voltage]} × "
             f"{P.torque_gate.continuous_ratio}), 순간 기준 {peak:.2f} N·m(× {P.torque_gate.peak_ratio}). "
             "**굵게** = 연속 기준 넘음, × = 순간 기준 넘음.\n")
    for pl in sk.PLACEMENTS:
        res = data["torque"][pl]
        L.append(f"### {PLACEMENT_LABEL[pl]} 안\n")
        L.append("| 관절 | " + " | ".join(POSE_LABEL[p] for p in res) + " |")
        L.append("| --- |" + " --- |" * len(res))
        joints = list(next(iter(res.values()))["tau"])
        for j in joints:
            cells = []
            for p in res:
                v = abs(res[p]["tau"][j])
                s = f"{v:.3f}"
                if v >= peak:
                    s = f"× **{s}**"
                elif v > cont:
                    s = f"**{s}**"
                cells.append(s)
            L.append(f"| {j} | " + " | ".join(cells) + " |")
        L.append("\n| 자세 | 맞춘 값 | 무게중심(mm, 바닥 기준) | 반력 작용점 | 균형 나머지 | 자세에서 닿는 쌍 |")
        L.append("| --- | --- | --- | --- | --- | --- |")
        for p, r in res.items():
            com = ", ".join(f"{v * 1000:.1f}" for v in r["com"])
            cts = ", ".join(f"{a}–{b}" for a, b in r["contacts"]) or "없음"
            L.append(f"| {POSE_LABEL[p]} | {r['note'] or '—'} | ({com}) | {'발 안' if r['cop_inside'] else '발 밖'} | "
                     f"{r['residual']:.1e} | {cts} |")
        L.append("")
    L.append("## 4. 전장 배치 두 안\n")
    L.append("| 항목 | 등 뒤 백팩 | 몸통 안 |\n| --- | --- | --- |")
    e = data["electronics"]
    mx = tuple(P.torso.size_max)
    L.append(f"| 몸통 상자(폭 × 깊이 × 높이, mm) | {e['backpack']['torso']} | {e['inside']['torso']} |")
    L.append(f"| SPEC 4장 최대 | {mx} | {mx} |")
    L.append(f"| 백팩 상자(폭 × 깊이 × 높이, mm) | {e['backpack']['backpack']} | — |")
    L.append(f"| 어깨 피치 서보와 몸통 옆면 틈(mm) | {e['backpack']['shoulder_gap']:.1f} | {e['inside']['shoulder_gap']:.1f} |")
    L.append(f"| 전체 무게중심(x, y, z mm, 바닥 기준) | {e['backpack']['com']} | {e['inside']['com']} |")
    L.append(f"| 총질량 | {e['backpack']['mass']:.1f} g | {e['inside']['mass']:.1f} g |")
    s = data["dummy"]
    L.append("\n## 5. 더미 폰(황동 볼 + 2액형 에폭시, M2 나사 뚜껑)\n")
    L.append("| 항목 | 값 |\n| --- | --- |")
    L.append(f"| 몸체 + 뚜껑(PLA) | {s['mass_body']:.1f} + {s['mass_lid']:.1f} = {s['mass_body'] + s['mass_lid']:.1f} g |")
    L.append(f"| 추 = 황동 + 에폭시 | {s['mass_brass']:.1f} + {s['mass_epoxy']:.1f} = {s['mass_ballast']:.1f} g "
             f"(칸 {s['n_cells']}개 × {s['brass_per_cell']:.1f} + {s['epoxy_per_cell']:.1f} g) |")
    L.append(f"| 합계 | {s['mass_total']:.1f} g |")
    L.append(f"| 추 부피 / 칸 부피 | {s['ballast_volume'] / 1000:.1f} / {s['cell_volume'] / 1000:.1f} cm³ = "
             f"{s['fill'] * 100:.0f}% |")
    L.append(f"| 나사 | M2 접시머리(DIN 965) × {P.dummy_phone.screw_length} mm × {P.dummy_phone.screws}개, "
             f"인서트 CNC Kitchen M2×{P.fasteners.m2_insert.length} |")
    (REPORT_DIR / "stage1_checks.md").write_text("\n".join(L) + "\n", encoding="utf-8")


def main():
    t0 = time.time()
    P = load()
    RENDER_DIR.mkdir(parents=True, exist_ok=True)
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    written = gen_mjcf.write_all(P)
    _log(t0, "MJCF 생성")
    data = {"baseline": {pl: w["baseline"] for pl, w in written.items()}}
    cal = refs.calibrate(P)
    data["calibration"] = {k: {kk: vv for kk, vv in v.items() if kk != "mask"} for k, v in cal.items()}
    links = sk.build(P, "backpack")
    data["metrics"] = metrics(P, links, cal)
    data["sweep"] = {pl: range_sweep.run(P, pl) for pl in sk.PLACEMENTS}
    _log(t0, "범위 훑기")
    data["limits"] = static_torque.limits(P)
    data["torque"] = {pl: static_torque.run(P, pl) for pl in sk.PLACEMENTS}
    _log(t0, "정적 토크")
    F = sk.frames(P)
    data["electronics"] = {}
    for pl in sk.PLACEMENTS:
        L_ = sk.build(P, pl)
        ts, tc, _, bp = sk.electronics_layout(P, pl)
        blk = next(b for b in L_["base_link"].boxes if b.name == "r_shoulder_block")
        gap = (abs(blk.center[1]) - blk.size[1] / 2) - ts[1] / 2
        servo_in = abs(blk.center[1]) + blk.size[1] / 2 - P.servo.body[2]  # 서보 몸체 안쪽 면
        c = sk.com(L_)
        data["electronics"][pl] = {
            "torso": tuple(round(v, 1) for v in (ts[1], ts[0], ts[2])),
            "backpack": tuple(round(v, 1) for v in (bp.size[1], bp.size[0], bp.size[2])) if bp else None,
            "shoulder_gap": servo_in - ts[1] / 2, "block_gap": gap,
            "com": tuple(round(v, 1) for v in (c[0], c[1], c[2] - F["sole"])), "mass": sk.total_mass(L_)}
    data["dummy"] = dummy_phone.summary(P)
    _log(t0, "더미 폰")
    from cad.stage0 import dummy_figures, export_all

    export_all(P)  # 바뀐 더미 폰 STEP·STL도 다시 내보낸다(out/)
    figs = [box_views(P, t0), dummy_figures(P, t0, data["dummy"], RENDER_DIR)]
    comps = overlay_views(P, cal, t0)
    figs.append(overlay_sheet(P, comps, data["metrics"], RENDER_DIR / "overlay.png"))
    figs.append(electronics_views(P, t0))
    figs.append(pose_views(P, data["torque"]["backpack"], t0))
    for pl in sk.PLACEMENTS:
        res = data["torque"][pl]
        vals = {p: group_values(r["tau"]) for p, r in res.items()}
        cont, peak = data["limits"]
        figs.append(figures.torque_chart([lab for _, lab in GROUPS], list(res), vals, cont, peak,
                                         RENDER_DIR / f"torque_{pl}.png",
                                         f"정적 관절 토크(대략치) — {PLACEMENT_LABEL[pl]} 안", POSE_LABEL))
    _log(t0, "그림")
    write_checks(P, data)
    out = ROOT / "out" / "reports"
    out.mkdir(parents=True, exist_ok=True)

    def conv(o):
        if isinstance(o, (np.floating, np.integer)):
            return o.item()
        if isinstance(o, np.ndarray):
            return o.tolist()
        return str(o)

    (out / "stage1.json").write_text(json.dumps(data, ensure_ascii=False, indent=1, default=conv), encoding="utf-8")
    for f in figs:
        shutil.copy2(f, FIG_DIR / f.name)
    _log(t0, f"끝 — 그림 {len(figs)}장을 {FIG_DIR.relative_to(ROOT)}에 복사")
    gate = [r for r in data["metrics"] if r["gate"]]
    print("크기 기준:", "통과" if all(r["ok"] for r in gate) else "미달",
          {r["key"]: f"{r['err'] * 100:+.1f}%" for r in gate})


if __name__ == "__main__":
    main()
