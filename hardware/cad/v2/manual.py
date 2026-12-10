"""v2 조립 설명서 초안을 자료 파일에서 쓴다 — 조립 순서(assembly.STEPS)와 검사 결과(assembly.json), 뽑는 부품(print_mass.json), 관절 범위(ranges.json).

    python -m cad.v2.manual           # → hardware/assembly/v2/manual.md

순서나 형상을 바꾸면 python -m cad.v2.assembly를 다시 돌린 뒤 이 명령으로 다시 쓴다(손으로 고치지 않는다 — 글은 이 파일의 TEXT에 있다).
"""
from __future__ import annotations

import json
from collections import Counter
from pathlib import Path

from cad.v2 import assembly, ranges, robot, torso
from cad.v2.params import ROOT, load
from cad.v2.report import PART_KO

OUT = ROOT / "hardware" / "assembly" / "v2" / "manual.md"
FIG = "../../../docs/reports/v2_style"

WHERE = {"T": "몸통", "D": "책상", "L": "왼다리", "A": "왼팔", "H": "머리"}
NOTE = {
    "T1": "서보 케이블 둘을 먼저 꽂는다(서보 윗면). 오른쪽도 같다",
    "T2": "혼 나사는 여덟 구멍 가운데 다섯(앞 귀 밑의 셋은 드라이버가 닿지 않는다). 오른쪽도 같다",
    "T3": "팩의 전선(XH 플러그)은 왼쪽으로 빼 둔다. 폼 패드는 보드 받침판 가운데 살이 누르는 자리에",
    "T3a": "LED 없이 가면 건너뛴다. 뺄 때는 왼쪽 걸쇠를 옆으로 젖힌다",
    "D1": "UNO Q 밑면의 긴 커넥터 둘이 받침판의 창으로 내려오는지 본다. 나사는 살살(기판 구멍 가장자리에 머리가 걸린다). 디지털 단자 옆 구멍은 단자까지 2.05 mm라 나사 머리(반지름 1.95)가 거의 닿는다 — 안 들어가면 그 구멍은 비워 둔다(셋으로도 잡힌다)",
    "T3b": "내리기 전에 다리 쪽 서보 케이블과 배터리 전선을 받침판 옆(벽 쪽 빈 자리)으로 올려 둔다. 나사는 왼쪽 · 오른쪽 벽에 둘씩",
    "T4": "혼이 벽 구멍으로 나온다. 벽 밖에서 나사 넷. 오른쪽도 같다",
    "L1": "여기부터 L10까지는 한쪽 다리. 오른다리는 거울상으로 똑같이 한 번 더",
    "L4": "허벅지 안쪽 판의 홈 둘은 케이블 타이 자리(서보 사이 케이블을 판 안쪽에 묶는다)",
    "L10": "정강이 안쪽 판의 홈 둘도 케이블 타이 자리",
    "A1": "여기부터 A4까지는 한쪽 팔(D3 포함). 오른팔은 거울상으로 똑같이 한 번 더",
    "D3": "드라이버는 손 옆(모서리 쪽)으로 곧게 넣는다. 팔을 몸에 단 뒤에도 조이거나 풀 수 있다. 손은 따로 뽑는 부품이라 다른 색으로 뽑아도 된다",
    "A3": "아래팔(소매)은 세워 뽑은 것이라 옆판을 벌려 끼울 때 살살(층 방향으로 약하다)",
    "D2": "링 뒷면의 접착 면을 홈 바닥에 붙인다(링 앞면이 받침 앞면과 같은 높이). 나사 넷 가운데 위 둘은 링 안쪽, 아래 둘은 링 바깥",
    "T6": "덮기 전에 목 서보 케이블을 덮개의 구멍으로 빼 보드에 꽂는다. 나사는 등 둘 · 가슴 위 둘",
}

TEXT = """# Mobi v2 조립 설명서(초안)

> **초안이다.** 순서 · 나사 자리 · 드라이버 길 · 끼우는 자리의 틈은 형상 검사(`python -m cad.v2.assembly`, {{n_checks}}항목 통과)로 확인했지만 실물로 조립해 본 적은 없다. 첫 조립 때 고쳐 쓴다.
> 이 파일은 `python -m cad.v2.manual`이 다시 쓴다.

![조립 그림]({{fig}}/assembly.png)

## 0. 준비

### 0-1. 뽑는 부품({{n_prints}}가지 · {{n_pieces}}개 · 약 {{print_g}} g)

재료 PLA, 노즐 0.4 · 층 0.2 · 외벽 3줄 · 채움 15%. 놓는 방향은 표 그대로 — 받침(서포트)은 '받침' 칸이 큰 것만 켠다.

| 부품 | 개수 | 놓는 방향 | 무게(g) | 받침(g) | 시간 |
| --- | --- | --- | --- | --- | --- |
{{print_rows}}

선택: 가슴 삼각형을 레진으로 굳힐 틀(`torso.emblem_mold`) 하나.

**먼저 뽑아 볼 것**: ① 고관절 덩어리 하나 — 서보가 들어가고 나사가 물리는지(틈 0.3 mm) ② 통의 가슴 창 둘레 — LED 기판이 걸쇠에 걸리고 삼각형 조각이 맞는지 ③ 손 하나 + 아래팔 끝 조각(`test_cuff` — 소매의 끝 8 mm) — 나사 둘이 물리고 두 윤곽이 맞는지. 파일은 `python -m cad.v2.export`가 내고, 조각마다 볼 것은 [시험 출력 점검표](test_prints.md)에 있다.

### 0-1-1. 빡빡할 수 있는 자리

끼우는 자리는 모두 옆으로 0.15 mm 넘게 틈을 두고 그렸다(형상 검사 — 제자리에서 옆으로 0.15 mm 흔들어도 닿지 않는다). 프린터가 조금 크게 뽑으면 틈이 작은 곳부터 빡빡해진다. 안 들어가면 아래 순서로 본다(사포로 다듬거나, 슬라이서의 '가로 치수 보정'을 −0.1 mm쯤 준다).

| 옆 틈 | 단계 | 어디(검사에서 처음 닿는 짝) |
| --- | --- | --- |
{{fit_rows}}

### 0-2. 사는 부품

| 부품 | 개수 | 적어 둘 것 |
| --- | --- | --- |
| 서보 FEETECH HD-1910-C001 | 20(+ 여분) | 혼 둘이 달린 채로 쓴다 |
| Arduino UNO Q(2 GB) | 1 | |
| Luwu 서보 구동 보드(Robot Driver Board for Arduino UNO Q, V1.1) | 1 | 서보 단자 셋 · 스위치 · 충전 잭 · 배터리 단자 · IMU |
| 8.4 V 배터리 팩(18650 두 개, XH2.54 플러그) + 8.4 V 충전기(DC 잭) | 1 | 팩 크기는 어림(38 × 70 × 20)으로 그렸다 — 받으면 잰다 |
| 서보 케이블(AMP 2.0 mm 3핀) | {{cable_count}} | 길이는 4절(어림) |
| 나사 M2 × 5 접시머리 셀프태핑(납작 끝) | {{screw_total}}(+ 여분) | 한 가지뿐이다 |
| MagSafe 호환 자석 링(마운트용, 56 × 46 × 2.5 mm) | 1 | 폰 쪽은 MagSafe 케이스나 붙이는 쇠 링 |
| LED: Arduino Modulino Pixels + Qwiic 케이블 {{led_cable}} mm | 1 | 선택(없으면 삼각형 조각을 몸통 색으로 뽑는다) |
| 케이블 타이(폭 2.5 mm) | 4 | 허벅지 · 정강이 안쪽 판 |
| 폼 패드(1.5~2 mm, 붙이는 것) | 조금 | 배터리 팩 위 |
| 접착제 | 조금 | 삼각형 조각 · 자석 링 |

### 0-3. 도구

십자 드라이버(M2 접시머리용, 날 길이 40 mm 이상), 핀셋. 납땜은 없다.

## 1. 조립 전에

| # | 할 일 |
| --- | --- |
| 1 | **서보 번호와 가운데 자리.** 서보마다 번호(ID)를 써 넣고 가운데 자리로 보낸 뒤 조립한다 — 번호 표와 절차는 펌웨어 단계에서 정한다(아직 없다). 그때까지는 혼을 돌리지 않은 채로 조립한다 |
| 2 | **케이블 먼저.** 서보의 커넥터 둘은 뒷면(구동 혼의 반대쪽)에 있고, 부품에 넣고 나면 손이 닿지 않는 곳이 많다. 단계에 '케이블 먼저'라고 적힌 곳은 서보를 넣기 전에 꽂는다 |
| 3 | **나사는 살살.** 플라스틱과 서보 몸체에 나사산을 내며 들어간다. 멈추면 더 돌리지 않는다 |
| 4 | 오른쪽(다리 · 팔 · 어깨 · 고관절 요)은 왼쪽의 거울상이다 — 같은 단계를 한 번 더 한다 |

## 2. 단계

'나사' 칸의 수는 그 단계에서 조이는 M2 × 5의 개수다(왼쪽 한 번 분량). 한 대에 모두 {{screw_total}}개: 서보 몸체 {{screw_body}} + 혼 {{screw_horn}} + 덮개 {{screw_lid}} + 머리 {{screw_head}} + 몸통 안 {{screw_inner}} + 손 {{screw_hand}}.

| 단계 | 어디서 | 할 일 | 나사 | 적어 둘 것 |
| --- | --- | --- | --- | --- |
{{step_rows}}

몸통 안쪽: ![몸통 안쪽]({{fig}}/inner.png)

가슴 창과 LED 기판: ![가슴 창]({{fig}}/chest_led.png)

## 3. 순서 요약

1. 책상에서 미리: D1(UNO Q + 구동 보드를 보드 받침판에), D2(폰 받침 + 자석 링), D3(손을 아래팔 끝에), 다리 둘(L1~L10의 서보 넣기), 팔 둘(A1~A3), 목(H1~H3)
2. 통: T1 → T2 → T3 → T3a → T3b → T4 → T5
3. 다리를 통에(L2), 팔을 통에(A4), 머리(H4)
4. 케이블을 꽂고(4절) 덮개(T6)
5. 폰을 붙인다

## 4. 케이블(어림)

서보는 세 줄로 이어 단다(구동 보드의 단자 셋): 왼다리 6 · 오른다리 6 · 상체 8. 길이는 커넥터에서 커넥터까지 곧게 잰 거리로 어림한 것이다 — 실물로 맞춰 본 뒤 고친다.

| 줄 | 어디서 → 어디로 | 권하는 길이(mm) |
| --- | --- | --- |
{{cable_rows}}
| LED | LED 기판({{led_side}} 단자) → UNO Q의 Qwiic 단자 | {{led_cable}}(Qwiic) |

- 다리 케이블은 통 바닥의 구멍 둘로, 팔 케이블은 옆벽의 구멍 둘로, 목 케이블은 덮개의 구멍 둘로 지나간다(Ø7 — 플러그가 지나간다).
- 통 안에서는 보드 받침판 옆(벽 쪽 빈 자리)으로 위아래를 오간다.
- 배터리 전선은 구동 보드의 배터리 단자(왼쪽 뒤)에, 충전기는 등의 구멍으로 잭에 꽂는다. **충전할 때는 스위치를 끈다.**

## 5. 조립 뒤 확인

전원을 넣기 전에 손으로 천천히 돌려 본다. 아래 범위 안에서는 어디도 닿지 않아야 한다(형상 검사 값).

| 관절 | 범위(°) |
| --- | --- |
{{range_rows}}

## 6. 아직 정하지 않은 것

| # | 내용 |
| --- | --- |
| 1 | 서보 번호 표, 가운데 자리로 보내는 절차, 첫 전원 순서 — 펌웨어 단계 |
| 2 | 케이블 길이와 묶는 자리 — 실물로 맞춰 본 뒤 |
| 3 | 배터리 팩의 실제 크기(받침판의 턱은 38 × 70에 틈 0.7로 그렸다) |
| 4 | LED 기판과 삼각형 조각 — 가슴 창 둘레 시험 출력으로 확인 |
| 5 | 끼우는 자리의 틈(0-1-1) — 고관절 덩어리 시험 출력으로 프린터의 치수 오차를 본 뒤 필요하면 보정 |
"""


def build() -> str:
    P = load()
    A = json.loads(assembly.OUT.read_text(encoding="utf-8"))
    M = json.loads(robot.MASS_JSON.read_text(encoding="utf-8"))["parts"]
    R = ranges.load_ranges()
    sc = A["screws"]
    n_checks = sum(2 + len(s["screws"]) for s in A["steps"]) + len(A["connectors"])            # 단계마다 넣는 길 + 맞춤 틈 + 나사 묶음
    print_rows = "\n".join(f"| {PART_KO.get(n, n)} | {r['count']} | {r['orient']} | {r['g']:.1f} | {r['support_g']:.1f} | {r['time']} |" for n, r in M.items())
    step_rows = []
    for s in A["steps"]:
        kinds = Counter()
        for r in s["screws"]:
            kinds[r["kind"]] += r["n"]
        scr = " · ".join(f"{k} {v}" for k, v in kinds.items()) or "—"
        if s["id"] == "T6":
            scr = f"덮개 {sc['lid']}"
        step_rows.append(f"| {s['id']} | {WHERE[s['id'][0]]} | {s['text']} | {scr} | {NOTE.get(s['id'], '')} |")
    cab = assembly.cables(P)
    ko = {"보드": "구동 보드", **assembly_names()}
    cable_rows = "\n".join(f"| {line} | {ko.get(a, a)} → {ko.get(b, b)} | {L} |" for line, a, b, d, L in cab)
    counts = Counter(L for *_, L in cab)
    cable_count = " · ".join(f"{L} mm × {n}" for L, n in sorted(counts.items()))
    KO = {"hip_yaw": "고관절 요", "hip_roll": "고관절 롤", "hip_pitch": "고관절 피치", "knee": "무릎", "ankle_pitch": "발목 피치", "ankle_roll": "발목 롤",
          "shoulder_pitch": "어깨 피치", "shoulder_roll": "어깨 롤", "elbow": "팔꿈치", "neck_pan": "목 팬", "neck_tilt": "목 틸트"}
    lim = {**R["leg"], **R["arm"]}
    range_rows = "\n".join(f"| {KO[j]} | {lim[j][0]:+g} ~ {lim[j][1]:+g} |".replace("-", "−") for j in KO if j in lim)
    rep = {
        "{{fig}}": FIG, "{{n_checks}}": str(n_checks), "{{n_prints}}": str(len(M)), "{{n_pieces}}": str(sum(r["count"] for r in M.values())),
        "{{print_g}}": f"{sum(r['g'] * r['count'] for r in M.values()):.0f}", "{{print_rows}}": print_rows, "{{step_rows}}": "\n".join(step_rows),
        "{{cable_rows}}": cable_rows, "{{cable_count}}": cable_count, "{{range_rows}}": range_rows,
        "{{screw_total}}": str(sc["total"]), "{{screw_body}}": str(sc["servo_body"]), "{{screw_horn}}": str(sc["horn"]), "{{screw_lid}}": str(sc["lid"]),
        "{{screw_head}}": str(sc["head"]), "{{screw_inner}}": str(sc["inner"]), "{{screw_hand}}": str(sc["hand"]), "{{fit_rows}}": fit_rows(A),
        "{{led_cable}}": str(A["led_cable"]["buy_mm"]), "{{led_side}}": A["led_cable"]["side"],
    }
    text = TEXT
    for k, v in rep.items():
        text = text.replace(k, v)
    assert "{{" not in text, text[text.index("{{"):][:40]
    return text


TEST_OUT = OUT.parent / "test_prints.md"
TEST_TEXT = """# Mobi v2 시험 출력 점검표 — 전부 뽑기 전에 셋

> `python -m cad.v2.manual`이 쓴다. 파일은 `python -m cad.v2.export`가 `out/v2/export/stl/`에 낸다(STL은 놓는 방향 그대로다).

끼우는 자리의 틈(0.2~0.3 mm)과 나사 구멍(밑구멍 Ø{{pilot}})은 형상 검사로 확인했다. 그래도 프린터마다 치수가 0.1~0.2 mm 다르게 나오고, 나사가 실제로 물리는 힘과 걸쇠가 휘는 정도는 뽑아 봐야 안다.
작은 조각 셋으로 먼저 맞춰 본다 — 합쳐서 약 {{g_total}} g · {{t_total}}.

설정은 본 출력과 같게 한다: PLA, 노즐 0.4 · 층 0.2 · 외벽 3줄 · 위아래 4층 · 채움 15%, 받침(서포트) 없음.

| # | 조각 | 파일 | 무게 · 시간 | 같이 필요한 것 |
| --- | --- | --- | --- | --- |
| 1 | 고관절 덩어리(왼쪽 것) | `hip_block.stl` | {{hip}} | 서보 2개(하나만 있어도 된다), M2 × 5 나사 6개, 십자 드라이버 |
| 2 | 통의 가슴 창 둘레 + 가슴 삼각형 조각 | `test_chest_window.stl` · `emblem.stl` | {{chest}} | LED 기판(Arduino Modulino Pixels)과 Qwiic 케이블 — 기판이 아직 없으면 삼각형 조각과 창 윗변만 본다 |
| 3 | 손 + 아래팔 끝 조각 | `hand.stl` · `test_cuff.stl` | {{handcuff}} | M2 × 5 나사 2개 |

## 1. 고관절 덩어리

| 해 볼 것 | 통과 | 안 맞으면 알려 줄 것(→ 고칠 값) |
| --- | --- | --- |
| 롤 서보를 위에서 넣는다 | 손으로 눌러 들어가고, 넣은 뒤 덜컹거리지 않는다 | 안 들어간다 · 헐겁다(→ 서보 자리 틈 `print.clearance`, 지금 {{clear}} mm) |
| 케이블 플러그 둘을 꽂은 채로 넣는다 | 플러그와 전선이 벽에 눌리지 않는다 | 눌리는 자리 |
| 벽 밖에서 몸체 나사 둘을 조인다 | 서보의 구멍에 물려 조여지고, 나사 머리가 벽 면과 같거나 조금 낮다 | 구멍이 어긋난 방향과 양, 머리가 뜨는지 · 너무 깊은지(→ `fastener.head_h` · `grip`) |
| 피치 서보를 앞에서 밀어 넣는다 | 끝까지 들어가고 나사 넷이 물린다 | 걸리는 자리 |
| 나사마다 드라이버를 댄다 | 곧게 닿는다 | 막히는 자리 |

## 2. 가슴 창 둘레

| 해 볼 것 | 통과 | 안 맞으면 알려 줄 것(→ 고칠 값) |
| --- | --- | --- |
| 창 윗변(길이 19 mm, 허공에 놓이는 다리)을 본다 | 처지지 않고 뽑혔다 | 처진 정도(→ 창 윗변 모양) |
| 삼각형 조각을 밖에서 창에 끼운다 | 손으로 눌러 들어가고 안으로 빠지지 않는다 | 빡빡하다 · 헐겁다(→ 조각 여유) |
| LED 기판에 케이블을 꽂고, 기울여 아래 변을 턱 뒤에 넣은 뒤 위를 앞으로 민다 | 위 못 둘에 끼워지고 걸쇠가 기판 뒤로 걸린다 | 못이 안 들어간다(→ `led.peg`), 걸쇠가 뻑뻑하다 · 안 걸린다 · 부러진다(→ `led.latch`) |
| 걸쇠를 옆으로 젖혀 기판을 뺀다 | 걸쇠가 부러지지 않고 빠진다 | 부러진 자리 |

## 3. 손 + 아래팔 끝 조각

| 해 볼 것 | 통과 | 안 맞으면 알려 줄 것(→ 고칠 값) |
| --- | --- | --- |
| 손 밑판을 조각의 끝 면에 맞대고 손끝 쪽에서 나사 둘을 조인다 | 헛돌지 않고 조여지고, 플라스틱이 갈라지지 않는다 | 헛돈다(→ 밑구멍을 작게) · 갈라진다(→ 크게). 지금 Ø{{pilot}} |
| 드라이버를 손 옆으로 넣는다 | 손에 닿지 않고 곧게 들어간다 | 닿는 자리 |
| 나사 머리를 본다 | 밑판 면보다 튀어나오지 않는다 | 뜨는 양 |
| 두 부품의 둘레를 손끝으로 훑는다 | 어긋남이 느껴지지 않는다(이음매의 홈이 고르다) | 어긋난 방향과 양 |

## 재서 알려 주면 좋은 것

캘리퍼스가 있으면 아래 넷을 잰다. 프린터의 치수 오차를 알면 틈을 한 번에 맞출 수 있다.

| 무엇 | 그린 값(mm) |
| --- | --- |
| 아래팔 끝 조각의 좌우 폭(끝 면 바로 위) | {{cuff_w}} |
| 아래팔 끝 조각의 앞뒤 두께 | {{cuff_t}} |
| 아래팔 끝 조각의 높이 | {{cuff_h}} |
| 고관절 덩어리의 서보 자리 안쪽 폭(롤 서보 자리의 좁은 쪽) | {{pocket}} |

## 결과에 따라

- 셋 다 통과하면 전부 뽑는다 — [조립 설명서](manual.md) 0-1의 표.
- 안 맞는 곳이 있으면 값을 고쳐 그 조각만 다시 뽑는다. 빡빡한 정도가 조금이면 슬라이서의 '가로 치수 보정'(−0.05~−0.1 mm)으로도 된다.
"""


def _minutes(t: str) -> int:
    """슬라이서의 시간 글('1h 43m 49s')을 분으로."""
    import re
    h, m, sec = (int(x.group(1)) if (x := re.search(rf"(\d+){u}", t)) else 0 for u in "hms")
    return h * 60 + m + (1 if sec >= 30 else 0)


def build_tests() -> str:
    from cad.v2 import export, upper
    P = load()
    D = json.loads(robot.MASS_JSON.read_text(encoding="utf-8"))
    M, X = D["parts"], D["extras"]
    rows = {"hip": [M["hip_block"]], "chest": [X["test_chest_window"], M["emblem"]], "handcuff": [M["hand"], X["test_cuff"]]}
    cell = lambda rs: f"{sum(r['g'] for r in rs):.1f} g · {sum(_minutes(r['time']) for r in rs)}분"
    every = [r for rs in rows.values() for r in rs]
    total = sum(_minutes(r["time"]) for r in every)
    A, g = P.arm, upper.geom(P)
    rep = {**{"{{" + k + "}}": cell(rs) for k, rs in rows.items()},
           "{{g_total}}": f"{sum(r['g'] for r in every):.0f}", "{{t_total}}": f"{total // 60}시간 {total % 60}분",
           "{{pilot}}": f"{P.fastener.d - 0.3:g}", "{{clear}}": f"{P.print.clearance:g}",
           "{{cuff_w}}": f"{2 * (g.H + P.leg.arm_t) + A.sleeve[2]:g}", "{{cuff_t}}": f"{2 * (A.sleeve[0] + A.sleeve[3]):g}", "{{cuff_h}}": f"{export.CUFF_H:g}",
           "{{pocket}}": f"{P.servo.body[0] + 2 * P.print.clearance:g}"}
    text = TEST_TEXT
    for k, v in rep.items():
        text = text.replace(k, v)
    assert "{{" not in text, text[text.index("{{"):][:40]
    return text


def fit_rows(A: dict) -> str:
    """빡빡할 수 있는 자리 표: 맞춤 틈 검사에서 더 크게 흔들어 처음 닿은 단계끼리 묶는다(틈이 작은 것부터)."""
    names = {**PART_KO, "tub": "통", "tub_led": "통(LED 자리)", "lid": "덮개", "tray": "배터리 받침판", "deck": "보드 받침판", "led": "LED 기판", "battery": "배터리 팩", "controller": "보드 묶음"}
    servo = assembly_names()

    def ko(pair: str) -> str:
        out = []
        for n in pair.split(" × "):
            if n.startswith("@"):
                out.append(servo.get(n[1:], n[1:]).replace("왼 ", "") + " 서보")
            else:
                out.append(names.get(n[2:] if n[:2] in ("l_", "r_") else n, n))
        return " × ".join(out)

    label = {0.15: "0.15 mm보다 작다", 0.25: "0.15~0.25 mm", 0.35: "0.25~0.35 mm", 0.5: "0.35~0.5 mm"}
    groups = {}
    for s in A["steps"]:
        groups.setdefault(s["fit"]["tight_mm"], []).append(s)
    rows = []
    for lv in sorted(k for k in groups if k is not None):
        where = list(dict.fromkeys(ko(s["fit"]["tight_where"]) for s in groups[lv]))
        rows.append(f"| {label.get(lv, str(lv))} | {' · '.join(s['id'] for s in groups[lv])} | {' · '.join(where)} |")
    if None in groups:
        rows.append(f"| 0.5 mm 넘음 | {' · '.join(s['id'] for s in groups[None])} | 옆으로 걸리는 곳 없음(맞닿는 면에 나사로 붙인다) |")
    return "\n".join(rows)


def assembly_names() -> dict:
    """서보 이름 → 한국어(케이블 표)."""
    part = {"hip_yaw": "고관절 요", "hip_roll": "고관절 롤", "hip_pitch": "고관절 피치", "knee": "무릎", "ankle_pitch": "발목 피치", "ankle_roll": "발목 롤",
            "shoulder": "어깨 피치", "shoulder_roll": "어깨 롤", "elbow": "팔꿈치"}
    out = {"neck_pan": "목 팬", "neck_tilt": "목 틸트"}
    for sd, ko in (("l", "왼"), ("r", "오른")):
        for k, v in part.items():
            out[f"{sd}_{k}"] = f"{ko} {v}"
    return out


def main():
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(build(), encoding="utf-8")
    print(OUT)
    TEST_OUT.write_text(build_tests(), encoding="utf-8")
    print(TEST_OUT)


if __name__ == "__main__":
    main()
