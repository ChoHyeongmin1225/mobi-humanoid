"""v2 겉모양 · 조립 검사 보고서(docs/reports/v2_style.md)를 자료 파일에서 다시 쓴다 — 숫자는 모두 파일에서 온다.

    python -m cad.v2.report

읽는 것: hardware/cad/v2/print_mass.json(슬라이서 무게 · 받침), ranges.json(관절 범위), assembly.json(조립 검사), docs/reports/v2_style/walk.json(걷기 다시 확인 —
out/v2/rl/D_s*_style/eval.json이 있으면 거기서 다시 뽑는다), params/v2.yaml. 글은 이 파일의 TEXT에 있다.
"""
from __future__ import annotations

import json
from pathlib import Path

from cad.v2 import assembly, leg, torso, upper
from cad.v2.params import ROOT, load

HERE = Path(__file__).resolve().parent
DOC = ROOT / "docs" / "reports" / "v2_style.md"
FIG = ROOT / "docs" / "reports" / "v2_style"
WALK = FIG / "walk.json"
OLD_PRINTS_G = 348          # 예전 모양(8c40bc1)의 출력물을 같은 슬라이서 설정으로 잰 값
OLD_RANGE = {"hip_yaw": (-40, 40), "hip_roll": (-25, 40), "hip_pitch": (-95, 32.5), "knee": (0, 80), "ankle_pitch": (-50, 25), "ankle_roll": (-35, 35)}
MISC_G = 40
KO = {"hip_yaw": "고관절 요", "hip_roll": "고관절 롤", "hip_pitch": "고관절 피치", "knee": "무릎", "ankle_pitch": "발목 피치", "ankle_roll": "발목 롤", "shoulder_pitch": "어깨 피치",
      "shoulder_roll": "어깨 롤", "elbow": "팔꿈치", "neck_pan": "목 팬", "neck_tilt": "목 틸트"}
PART_KO = {"tub": "통(몸통)", "lid": "덮개", "tray": "배터리 받침판", "deck": "보드 받침판", "emblem": "가슴 삼각형 조각", "hip_yoke": "고관절 요크", "hip_block": "고관절 덩어리", "femur": "허벅지",
           "tibia": "정강이", "ankle_block": "발목 덩어리", "foot": "발", "shoulder_yoke": "어깨 요크", "upper_arm_front": "위팔 앞쪽", "upper_arm_back": "위팔 뒤쪽", "forearm": "아래팔(소매)", "hand": "손",
           "neck_yoke": "목 요크", "head_pad": "폰 받침", "head_bracket": "머리 받침대"}


def walk_summary() -> dict:
    """걷기 다시 확인의 요약(두 번 학습한 평균). out/의 평가 결과가 있으면 다시 뽑아 walk.json에 적는다.

    new = 겉모양을 다시 그린 직후의 모델(D_s*_style), old = 예전 설계 모델(D_s*), now = 손 · LED · 몸통 안쪽 고정 · 폰 자석 링까지 넣은 모델(D_s*_style2 — 있으면),
    arm = 팔 · 손을 리쿠처럼 다시 그린 모델(D_s*_style3 — 있으면).
    """
    rl = ROOT / "out" / "v2" / "rl"

    def avg(tag):
        rows = [json.loads((rl / f"D_s{k}{tag}" / "eval.json").read_text()) for k in (1, 2)]
        m = lambda f: [round(sum(f(r)[i] for r in rows) / len(rows), 3) for i in range(len(f(rows[0])))]
        return {"speed": m(lambda r: [x["speed"] for x in r["speeds"]]), "push_walk": m(lambda r: [x["fell"] for x in r["push_walk"]]), "push_stand": m(lambda r: [x["fell"] for x in r["push_stand"]]),
                "tau_p99": round(max(max(v["tau_p99"] for v in r["servo_at_0.3"].values()) for r in rows), 3), "w_p99": round(max(max(v["w_p99"] for v in r["servo_at_0.3"].values()) for r in rows), 3),
                "tau_joint": max(((v["tau_p99"], j) for r in rows for j, v in r["servo_at_0.3"].items()))[1]}

    have = lambda tag: all((rl / f"D_s{k}{tag}" / "eval.json").exists() for k in (1, 2))
    D = json.loads(WALK.read_text(encoding="utf-8")) if WALK.exists() else {}
    if have("_style") and have(""):
        D.update({"new": avg("_style"), "old": avg("")})
        D["note"] = "new = 겉모양을 다시 그리고 슬라이서 무게를 넣은 모델(1,249 g), old = 예전 설계 모델(1,171 g으로 낮게 잡았던 것), now = 손 · LED · 몸통 안쪽 고정 · 폰 자석 링까지 넣은 모델. 씨앗 1 · 2의 평균(토크 · 속도는 둘 가운데 큰 값)"
    if have("_style2") and "now" not in D:                   # 그때의 모델 무게를 같이 적어 둔다(뒤에 모델이 바뀌어도 이 결과의 무게는 그대로)
        sim = json.loads((ROOT / "software" / "sim" / "v2" / "model_cad.json").read_text(encoding="utf-8"))
        D["now"] = {**avg("_style2"), "mass_g": round(sim["total_mass"] * 1000)}
    if have("_style3") and "arm" not in D:
        sim = json.loads((ROOT / "software" / "sim" / "v2" / "model_cad.json").read_text(encoding="utf-8"))
        D["arm"] = {**avg("_style3"), "mass_g": round(sim["total_mass"] * 1000)}
    FIG.mkdir(parents=True, exist_ok=True)
    WALK.write_text(json.dumps(D, indent=1, ensure_ascii=False), encoding="utf-8")
    return D


def walk_table(Wk: dict) -> str:
    """걷기 다시 확인 표: 지금 모델(있으면) · 겉모양 직후 모델 · 예전 설계 모델."""
    cols = ([(f"팔 · 손을 다시 그린 모델({Wk['arm']['mass_g']:,} g)", Wk["arm"])] if "arm" in Wk else []) + ([(f"몸통 안쪽 고정 · 폰 자석 링까지 넣은 모델({Wk['now']['mass_g']:,} g)", Wk["now"])] if "now" in Wk else []) \
        + [("겉모양을 다시 그린 직후(1,249 g)", Wk["new"]), ("예전 설계 모델(1,171 g으로 낮게 잡았던 것)", Wk["old"])]
    rows = [("0.3 · 0.4 m/s 명령의 속도(m/s)", lambda w: f"{w['speed'][2]:.2f} · {w['speed'][3]:.2f}"),
            ("걷는 중 0.4 · 0.5 · 0.6 m/s로 밀었을 때 넘어진 비율", lambda w: " · ".join(pct(x) for x in w["push_walk"][2:5])),
            ("서 있을 때 0.4 · 0.5 · 0.6 m/s", lambda w: " · ".join(pct(x) for x in w["push_stand"][2:5])),
            ("걸을 때 서보 토크(상한 대비, 가장 센 1% 순간)", lambda w: f"{pct(w['tau_p99'])}({KO.get(w['tau_joint'], w['tau_joint'])})"),
            ("걸을 때 서보 속도(무부하 대비, 가장 빠른 1% 순간)", lambda w: pct(w["w_p99"]))]
    out = ["| | " + " | ".join(c for c, _ in cols) + " |", "| --- |" + " --- |" * len(cols)]
    out += [f"| {name} | " + " | ".join(f(w) for _, w in cols) + " |" for name, f in rows]
    return "\n".join(out)


def root_stress(P, force: float) -> float:
    """손끝을 force(N)로 앞뒤로 밀 때 아래팔 바깥 옆판 뿌리(덧살 바로 위)의 굽힘 응력(MPa) 어림 — 팔꿈치 토크는 구동 혼 쪽 옆판 하나가 받는다고 본다.

    옆판을 폭 w · 두께 t의 판으로 보고 M / (t w² / 6). M = force × (손끝까지 − 뿌리까지의 반): 축에서의 가로 힘은 두 옆판이 반씩 나눈다고 봤다.
    """
    A, L = P.arm, P.leg
    t, w = L.arm_t + A.cheek[0], 2.0 * upper.cheek_edge(P, 1)
    h = A.joint_r + A.sleeve_top[0] - A.sleeve_top[2]
    return force * (A.fore - h / 2.0) / (t * w * w / 6.0)


def ko_names(text: str) -> str:
    """겹침 쌍의 부품 이름을 한국어로(긴 이름부터 바꾼다)."""
    names = {**PART_KO, "phone": "폰", "tub": "통(몸통)"}
    names.update({f"{j}_servo": f"{KO[j]} 서보" for j in KO})
    for k in sorted(names, key=len, reverse=True):
        text = text.replace(k, names[k])
    return text


def pct(x: float) -> str:
    return f"{round(100 * x)}%"


def strength_fills() -> dict:
    """6-8절 · 결론 표의 강도 숫자 — hardware/cad/v2/strength.json(python -m cad.v2.strength가 쓴다)."""
    D = json.loads((HERE / "strength.json").read_text(encoding="utf-8"))
    T = D["targets"]
    ko = {"walk_stiff": "걷기(단단한 바닥)", "walk_soft": "걷기", "push_soft": "밀림", "push_stiff": "밀림(단단한 바닥)", "stall": "스톨", "fall_tc20": "넘어짐"}
    part = {"hip_yoke": "고관절 요크", "hip_block": "고관절 덩어리", "femur": "허벅지", "tibia": "정강이", "ankle_block": "발목 덩어리", "foot": "발"}
    short = T["short"]
    mode = {"thread": "나사산", "bearing": "구멍 벽 누름", "tearout": "가장자리 찢김", "pull_through": "머리 뚫림"}
    if short:
        items = {}
        for p, w, c, sf_, need, *_ in short:                            # 같은 자리의 묶음끼리 모은다
            items.setdefault((p, w), []).append(f"{ko.get(c, c)} {sf_:g} / {need:g}")
        segs = []
        for (p, w), vals in sorted(items.items()):
            label, m = w.rsplit(" ", 1) if w.rsplit(" ", 1)[-1] in mode else (w, None)
            segs.append(f"{part.get(p, p)} {label}" + (f"의 {mode[m]}" if m else "") + f"({' · '.join(vals)})")
        text = " · ".join(segs)
        for j in sorted(KO, key=len, reverse=True):                     # 관절 이름(hip_yaw …)을 한국어로
            text = text.replace(j, KO[j])
        text += " — 까닭과 실물에서 볼 것은 [v2_strength.md](v2_strength.md)의 '남은 것'"
    else:
        text = "없다"
    sf = T["sf"]
    return {"{{flex_typ}}": f"{T['flex']['typical']:.2g}", "{{flex_peak}}": f"{T['flex']['peak']:.2g}", "{{str_short}}": text,
            "{{t_walk}}": f"{sf['walk_soft']:g}", "{{t_push}}": f"{sf['push_soft']:g}(단단한 바닥 {sf['push_stiff']:g})", "{{t_stall}}": f"{sf['stall']:g}", "{{t_fall}}": f"{sf['fall_tc20']:g}",
            "{{leg_g}}": f"{2 * sum(v for v in D['mass_g'].values() if v):.0f}"}


def build() -> str:
    P = load()
    M = json.loads((HERE / "print_mass.json").read_text(encoding="utf-8"))
    R = json.loads((HERE / "ranges.json").read_text(encoding="utf-8"))
    A = json.loads((HERE / "assembly.json").read_text(encoding="utf-8"))
    Wk = walk_summary()
    sim = json.loads((ROOT / "software" / "sim" / "v2" / "model_cad.json").read_text(encoding="utf-8"))
    prints = sum(r["g"] * r["count"] for r in M["parts"].values())
    support = sum(r["support_g"] * r["count"] for r in M["parts"].values())
    servo_g, part_g, phone_g = 20 * P.servo.mass, P.battery.mass + P.controller.mass + P.led.mass + P.head.ring[4], P.head.phone_mass
    total = prints + servo_g + part_g + phone_g + MISC_G
    old_part_g = P.battery.mass + P.controller.mass
    old_total = OLD_PRINTS_G + servo_g + old_part_g + phone_g + MISC_G
    sc = A["screws"]
    bad_steps = [s["id"] for s in A["steps"] if not s["path"]["ok"] or not s["fit"]["ok"] or any(not (r["hole_ok"] and r["tool_ok"]) for r in s["screws"])]
    bad_conn = [k for k, v in A["connectors"].items() if v]
    n_checks = sum(2 + len(s["screws"]) for s in A["steps"]) + len(A["connectors"])            # 단계마다 넣는 길 + 맞춤 틈 + 나사 묶음, 그리고 커넥터 자리
    # ---- 표들
    mass_rows = "\n".join(f"| {PART_KO.get(n, n)} | {r['count']} | {r['g']:.1f} | {r['orient']} | {' × '.join(f'{v:.0f}' for v in r['size'])} | {r['support_g']:.1f} |" for n, r in M["parts"].items())
    want = {**leg.WANT, **upper.WANT}
    rng_rows = []
    for kind in ("leg", "arm"):
        for j, (lo, hi) in R[kind].items():
            why = "; ".join(f"{'+' if k.split()[1] == '+' else '−'}쪽은 {ko_names(v[1])}" for k, v in R["why"].items() if k.split()[0] == j)
            old = f"{OLD_RANGE[j][0]:+g} ~ {OLD_RANGE[j][1]:+g}" if j in OLD_RANGE else "재지 않음"
            rng_rows.append(f"| {KO[j]} | {lo:+g} ~ {hi:+g} | {old} | {want[j][0]:+d} ~ {want[j][1]:+d} | {why or '바라는 범위까지 닿는 것 없음'} |".replace("-", "−"))
    pair_rows = "\n".join(f"| {n} | {'닿지 않음' if not r['pairs'] else str(r['pairs']) + '쌍이 닿음 — 가장 크게는 ' + ko_names(r['worst'][0])} |" for n, r in R["both_legs"].items())
    step_rows = []
    extra = {"T6": f"덮개 {sc['lid']}"}
    for s in A["steps"]:
        ok = s["id"] not in bad_steps
        n = {k: sum(r["n"] for r in s["screws"] if r["kind"] == k) for k in ("몸체", "혼", "받침판", "UNO Q", "머리", "손")}
        scr = " · ".join([f"{k} {v}" for k, v in n.items() if v] + ([extra[s["id"]]] if s["id"] in extra else [])) or "—"
        step_rows.append(f"| {s['id']} | {s['text']} | {scr} | {'○' if ok else '✕'} |")
    cab = assembly.cables(P)

    def servo_ko(name: str) -> str:
        if name == "보드":
            return name
        side = {"l_": "왼 ", "r_": "오른 "}.get(name[:2], "")
        base = name[2:] if side else name
        return side + {"shoulder": "어깨 피치"}.get(base, KO.get(base, base))

    cab_rows = "\n".join(f"| {line} | {servo_ko(a)} → {servo_ko(b)} | {d} | {L} |" for line, a, b, d, L in cab)
    from collections import Counter
    cab_cnt = " · ".join(f"{L} mm × {n}" for L, n in sorted(Counter(L for *_, L in cab).items()))
    ow = Wk["old"]
    last = next(k for k in ("arm", "now", "new") if k in Wk)  # 가장 뒤에 확인한 모델
    lw = Wk[last]
    last_g, sim_g = lw.get("mass_g", 1249), sim["total_mass"] * 1000
    diff = sim_g - last_g                                     # 그 뒤에 형상이 바뀌어 달라진 무게
    stale = abs(diff) > 10                                    # 다시 돌려야 할 만큼 달라졌다
    small = (f"(그 뒤 아래팔 옆판을 보강해 지금 모델은 {sim_g:,.0f} g — {abs(diff):.0f} g 차이라 다시 돌리지 않았다)" if 0.5 < abs(diff) <= 10 else "")
    from cad.v2.manual import fit_rows                        # (manual이 이 모듈의 PART_KO를 쓴다 — 여기서 늦게 불러온다)
    Ar, by = P.arm, upper.geom(P).H + P.leg.arm_t
    roll_in = abs(R["arm"]["shoulder_roll"][0])
    tx = TEXT
    rep = {
        "{{height}}": "390", "{{total}}": f"{total:,.0f}", "{{prints}}": f"{prints:.0f}", "{{old_total}}": f"{old_total:,.0f}", "{{old_prints}}": str(OLD_PRINTS_G), "{{support}}": f"{support:.0f}",
        "{{servo_g}}": f"{servo_g:.0f}", "{{part_g}}": f"{part_g:.0f}", "{{old_part_g}}": f"{old_part_g:.0f}",
        "{{sleeve_w}}": f"{2 * by + Ar.cheek[0]:g}", "{{sleeve_t}}": f"{2 * Ar.sleeve[0]:g}", "{{cheek_t}}": f"{P.leg.arm_t + Ar.cheek[0]:g}", "{{root_mpa}}": f"{root_stress(P, 50.0):.0f}", "{{cuff_w}}": f"{2 * by + Ar.sleeve[2]:g}", "{{cuff_t}}": f"{2 * (Ar.sleeve[0] + Ar.sleeve[3]):g}",
        "{{hand_w}}": f"{2 * Ar.hand[0]:g}", "{{hand_t}}": f"{2 * Ar.hand[1]:g}", "{{hand_l}}": f"{Ar.hand[2] + Ar.cuff[0]:g}", "{{hand_ratio}}": f"{round(100 * 2 * Ar.hand[0] / (2 * by + Ar.sleeve[2]))}%",
        "{{fore_g}}": f"{M['parts']['forearm']['g']:.1f}", "{{hand_g}}": f"{M['parts']['hand']['g']:.1f}", "{{fore_support}}": f"{M['parts']['forearm']['support_g']:.1f}",
        "{{elbow_abs}}": f"{abs(R['arm']['elbow'][0]):g}", "{{plug_t}}": f"{P.trunk.skin + torso.BOSS_T:.1f}", "{{n_parts}}": str(len(M["parts"])), "{{fit_rows}}": fit_rows(A), "{{screw_hand}}": str(sc["hand"]),
        "{{prints_note}}": ("껍데기 1.6 mm, 판 2.4 mm로 줄여 예전보다 가볍다" if prints < OLD_PRINTS_G else
                            f"껍데기 1.6 mm, 판 2.4 mm로 줄여 처음 다시 그렸을 때는 320 g이었다. 그 뒤 더한 것(LED 기판 자리 · 몸통 안쪽 고정 · 폰 자석 링 자리 +8 g, 굵은 소매 팔과 따로 뽑는 손 +{prints - 327.6:.0f} g)으로 예전과 비슷해졌다"),
        "{{roll_note}}": (f"어깨 롤이 안쪽으로 {roll_in:g}°뿐인 것은 팔이 몸통 옆에 3 mm 틈으로 내려와 있어서다." if roll_in > 0 else
                          "어깨 롤은 안쪽으로 가지 않는다(0°): 소매가 몸통 옆에 3 mm, 허벅지 옆에 2 mm 틈으로 내려와 있다 — 서 있는 자세에서는 팔을 10° 벌린다."),
        "{{led_cable_path}}": str(A["led_cable"]["path_mm"]), "{{led_cable_buy}}": str(A["led_cable"]["buy_mm"]), "{{led_gap}}": f"{P.led.gap - P.led.leds[2]:.2f}".rstrip("0").rstrip("."),
        "{{led_rear}}": f"{torso.led_frame(P)['xr'] - torso.stack_box(P)['x1']:.2f}", "{{led_back}}": f"{torso.led_frame(P)['x0'] - torso.stack_box(P)['x1']:.1f}", "{{phone_g}}": f"{phone_g:.0f}", "{{misc_g}}": str(MISC_G), "{{sim_g}}": f"{sim['total_mass'] * 1000:,.0f}",
        "{{mass_rows}}": mass_rows, "{{range_rows}}": "\n".join(rng_rows), "{{pair_rows}}": pair_rows, "{{step_rows}}": "\n".join(step_rows), "{{cable_rows}}": cab_rows, "{{cable_count}}": cab_cnt,
        "{{n_steps}}": str(len(A["steps"])), "{{n_checks}}": str(n_checks), "{{n_bad}}": str(len(bad_steps) + len(bad_conn)),
        "{{assembly_line}}": ("**조립 검사 " + str(n_checks) + "항목이 모두 통과한다**" if not bad_steps and not bad_conn else f"**걸리는 곳이 {len(bad_steps) + len(bad_conn)}곳 남았다**({', '.join(bad_steps + bad_conn)})"),
        "{{screw_total}}": str(sc["total"]), "{{screw_body}}": str(sc["servo_body"]), "{{screw_horn}}": str(sc["horn"]), "{{screw_lid}}": str(sc["lid"]), "{{screw_head}}": str(sc["head"]), "{{screw_inner}}": str(sc["inner"]), "{{head_up}}": f"{M['parts']['head_pad']['g'] - 9.7 + P.head.ring[4]:.0f}",
        "{{walk_table}}": walk_table(Wk), **strength_fills(),
        "{{walk_line}}": f"{last_g:,} g 모델로 다시 학습했다" + (f"(그 뒤 형상을 고쳐 지금 모델은 {sim_g:,.0f} g — 이 무게로는 아직 돌리지 않았다)" if stale else small),
        "{{walk_now_note}}": ((f" 새 손 · LED · 몸통 안쪽 고정 · 폰 자석 링까지 넣은 모델({Wk['now']['mass_g']:,} g)로도 두 번 학습했다." if "now" in Wk else "")
                              + (f" 팔 · 손을 리쿠처럼 다시 그린 모델({Wk['arm']['mass_g']:,} g)로도 두 번 학습했다{small}." if "arm" in Wk else "")
                              + (f" 그 뒤 형상을 고쳐 지금 모델은 {sim_g:,.0f} g이다 — 이 무게로는 아직 돌리지 않았다(본 학습 때 다시 본다)." if stale else "")),
        "{{tau_new}}": pct(lw["tau_p99"]), "{{tau_old}}": pct(ow["tau_p99"]), "{{tau_joint}}": KO.get(lw["tau_joint"], lw["tau_joint"]),
        "{{margin_new}}": pct(1 - lw["tau_p99"]), "{{margin_old}}": pct(1 - ow["tau_p99"]),
        "{{tau_range}}": "~".join(dict.fromkeys(pct(f(Wk[k]["tau_p99"] for k in ("arm", "now", "new", "old") if k in Wk)) for f in (min, max))),
        "{{knee}}": f"{R['leg']['knee'][1]:g}", "{{ankle_plantar}}": f"{R['leg']['ankle_pitch'][1]:g}", "{{hip_ext}}": f"{R['leg']['hip_pitch'][1]:g}", "{{roll_in}}": f"{abs(R['arm']['shoulder_roll'][0]):g}",
        "{{elbow}}": f"{R['arm']['elbow'][0]:g}", "{{sh_pitch}}": f"{R['arm']['shoulder_pitch'][0]:g}",
        "{{tub_support}}": f"{M['parts']['tub']['support_g']:.1f}", "{{arm_support}}": f"{2 * (M['parts']['upper_arm_front']['support_g'] + M['parts']['upper_arm_back']['support_g']):.0f}",
    }
    for k, v in rep.items():
        tx = tx.replace(k, v)
    left = [w for w in tx.split() if "{{" in w]
    assert not left, left
    return tx


def main():
    DOC.write_text(build(), encoding="utf-8")
    print(DOC)


TEXT = ""            # 글은 report_text.py에(길어서 따로 둔다)
from cad.v2.report_text import TEXT  # noqa: E402

if __name__ == "__main__":
    main()
