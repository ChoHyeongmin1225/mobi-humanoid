"""v2 조립 설명서 초안을 자료 파일에서 쓴다 — 조립 순서(assembly.STEPS)와 검사 결과(assembly.json), 뽑는 부품(print_mass.json), 관절 범위(ranges.json),
서보 번호 · 방향(software/firmware/v2/servos.yaml)과 펌웨어 값(config.yaml — 첫 전원의 배터리 · 넘어짐 값).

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

선택: 가슴 삼각형을 레진으로 굳힐 틀(`torso.emblem_mold`) 하나. 도구(선택 — 없어도 된다): 다리 영점 지그(`zero_jig` — {{jig_size}} mm, {{jig_g}} g, {{jig_time}}, 받침 없음 — 6-3절).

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
| USB 서보 버스 어댑터(FEETECH FE-URT-1 또는 Waveshare Bus Servo Adapter (A)) | 1 | 서보는 모두 같은 번호(1)로 온다 — 조립 전에 PC에서 하나씩 번호 · 설정 · 가운데를 써 넣을 때 쓴다(1-2절). 나중에 실물 서보를 잴 때도 쓴다 |
| AMP2.0 ↔ 5264 변환 케이블 | 1(+ 여분) | 서보 커넥터가 어댑터에 바로 안 꽂힌다(1-2절) |
| 나사 M2 × 5 접시머리 셀프태핑(납작 끝) | {{screw_total}}(+ 여분) | 한 가지뿐이다 |
| MagSafe 호환 자석 링(마운트용, 56 × 46 × 2.5 mm) | 1 | 폰 쪽은 MagSafe 케이스나 붙이는 쇠 링 |
| LED: Arduino Modulino Pixels + Qwiic 케이블 {{led_cable}} mm | 1 | 선택(없으면 삼각형 조각을 몸통 색으로 뽑는다) |
| 케이블 타이(폭 2.5 mm) | 4 | 허벅지 · 정강이 안쪽 판 |
| 폼 패드(1.5~2 mm, 붙이는 것) | 조금 | 배터리 팩 위 |
| 접착제 | 조금 | 삼각형 조각 · 자석 링 |

### 0-3. 도구

십자 드라이버(M2 접시머리용, 날 길이 40 mm 이상), 핀셋, 멀티미터(변환 케이블의 핀과 구동 보드의 단자를 꽂기 전에 잰다), 전류 한도를 정할 수 있는 직류 전원(7.4 V — 서보 준비 1-2절, 연구실의 전원 공급기면 된다). 납땜은 없다.

## 1. 조립 전에

| # | 할 일 |
| --- | --- |
| 1 | **서보 번호와 가운데 자리.** 서보마다 번호(ID)를 써 넣고 가운데 자리로 보낸 뒤 조립한다 — 번호 표는 1-1, 서보마다 할 일은 1-2, 관절을 어느 자리에 두고 조립하는지는 1-3 |
| 2 | **케이블 먼저.** 서보의 커넥터 둘은 뒷면(구동 혼의 반대쪽)에 있고, 부품에 넣고 나면 손이 닿지 않는 곳이 많다. 단계에 '케이블 먼저'라고 적힌 곳은 서보를 넣기 전에 꽂는다 |
| 3 | **나사는 살살.** 플라스틱과 서보 몸체에 나사산을 내며 들어간다. 멈추면 더 돌리지 않는다 |
| 4 | 오른쪽(다리 · 팔 · 어깨 · 고관절 요)은 왼쪽의 거울상이다 — 같은 단계를 한 번 더 한다 |

### 1-1. 서보 번호 표

서보마다 번호(ID)가 정해져 있다(v1과 같은 번호). 이 표는 `software/firmware/v2/servos.yaml`(펌웨어가 쓰는 표)에서 만든다 — **실물로 확인한 값은 아직 없다**(`verified: {{srv_verified}}`).

- **줄 · 순서**: 구동 보드의 서보 단자 셋 가운데 어느 줄인지(4절)와 그 줄에서 보드부터 몇 번째인지. 세 단자는 한 버스에 이어져 있어 어느 줄을 어느 단자에 꽂아도 된다 — 펌웨어는 번호로 부른다.
- **이름**: 시험 명령에 쓰는 관절 이름. **P**: 서보 안의 위치 제어 세기(설정 때 쓰고, 펌웨어가 켤 때마다 다시 쓴다).
- **Monitor 비트**: 첫 전원 때 보드가 찍는 `servos missing 0x…`에서, 이 서보가 답하지 않으면 켜지는 값(6장 12번). 둘 이상이면 더해진다.

| 줄 · 순서 | 번호 | 관절 | 이름 | P | Monitor 비트 |
| --- | --- | --- | --- | --- | --- |
{{servo_rows}}

### 1-2. 서보 준비 — 조립하기 전에 하나씩

서보마다 번호를 바꾸고, 설정을 쓰고, 가운데 자리를 정하고, 표시한다. 서보는 모두 번호 1로 온다고 알려져 있어서(확인 전) **버스에는 서보를 하나만 꽂는다** — 둘이면 답이 섞인다.

| 준비물 | 메모 |
| --- | --- |
| USB 서보 버스 어댑터(FEETECH FE-URT-1 또는 Waveshare Bus Servo Adapter (A)) | PC에 꽂는다. 리눅스에서는 `/dev/ttyUSB0` 같은 이름이 `<포트>`다 |
| AMP2.0 ↔ 5264 변환 케이블 | 서보 커넥터가 어댑터에 바로 안 꽂힌다. **어느 끝이 신호인지 자료가 갈린다** — 꽂기 전에 멀티미터로 어댑터의 GND 핀과 케이블의 핀을 맞춘다 |
| 직류 전원 7.4 V, 전류 한도 0.5 A | 어댑터의 서보 전원 단자에 |
| 가는 유성 펜, 작은 스티커(또는 마스킹 테이프) | 혼 표시와 번호 |
| 이 저장소의 파이썬 | 저장소 맨 위에서 `source env.sh` 뒤에 돌린다(`pip install pyserial` 필요). 결과는 `software/bench/results/hd1910/`에 남는다 |

자세한 준비물과 서보 측정 시험은 `software/bench/hd1910/README.md`. 처음 한 번은 서보 없이 `python -m bench.hd1910.scan --dry-run`으로 명령이 도는지 본다. `<이름>` · `<번호>`는 1-1 표의 값이다.

| # | 할 일 | 명령 | 통과 |
| --- | --- | --- | --- |
| 1 | 이 서보 하나만 어댑터에 꽂고 전원을 켠다 | — | — |
| 2 | 찾기 | `python -m bench.hd1910.scan --port <포트>` | 번호 1, 전압 7.4 V쯤. 없으면 `--all-bauds`, 그래도 없으면 변환 케이블의 방향 |
| 3 | **첫 서보만**: 서보가 세는 방향. 혼에 테이프 한 조각을 붙이고 | `python -m bench.hd1910.direction --port <포트> --id 1` | 혼이 조금 돈다 — 혼 쪽에서 보아 반시계(c)면 지금 가정(`ccw_positive: {{ccw}}`) 그대로. 시계(w)면 아래 '방향이 반대면' |
| 4 | 번호 바꾸기 | `python -m bench.hd1910.setid --port <포트> --from 1 --joint <이름>` | 새 번호로 답한다. 첫 서보는 `--verify`를 붙여 전원을 껐다 켜도 남는지 본다 |
| 5 | 설정 쓰기(각도 모드 · 보호 · P · D) | `python -m bench.hd1910.config --port <포트> --joint <이름>` | 끝의 대조가 모두 같다 |
| 6 | 혼을 반듯하게: 전원을 켠 채(힘은 꺼져 있다) 혼을 손으로 천천히 돌려 나사 구멍 하나가 몸체의 긴 쪽 가운데 선 위에 오게 한다 | — | 구멍은 45°마다 있어 가까운 쪽으로 22.5° 안만 돌리면 된다. 세게 돌리지 않는다 |
| 7 | 가운데 맞추기 — 지금 혼의 자리를 가운데({{centre}})로 정한다 | `python -m bench.hd1910.centre --port <포트> --id <번호>` | 묻는 말에는 혼을 그대로 두고 Enter. '뒤 위치' {{centre}} · '2° 안' 예. 첫 서보는 `--verify`(전원을 껐다 켜도 남는지) |
| 8 | 표시: 혼과 몸체에 걸쳐 펜으로 선 하나, 몸체 옆에 번호 스티커(나사 구멍 · 커넥터 · 혼을 가리지 않게) | — | — |
| 9 | 전원을 끄고 뺀다. **조립할 때까지 혼을 돌리지 않는다** — 돌아갔으면(선이 어긋났으면) 6 · 7을 다시 | — | — |

- 7에서 가운데가 {{centre}}이 아니라 2047로 읽히면(공개 자료가 갈린다) `software/bench/hd1910/README.md` 2절 4번을 따른다.
- **방향이 반대면**(3에서 시계): `software/firmware/v2/servos.yaml`의 `ccw_positive`를 바꾸고 `python -m sim.v2.fw.gen_servo` → `python -m cad.v2.manual`(6-4의 방향 표가 바뀐다) → 펌웨어를 다시 올린다. 그 한 줄이 모든 관절의 방향을 같이 뒤집는다.
- 스무 개 모두 같은 차례로 한다. 끝난 서보는 몸체에 번호가, 혼에 선이 있다.

### 1-3. 영점 자세 — 관절을 0°에 두고 조립한다

2절의 단계에서 혼에 부품을 나사로 묶을 때는 **그 관절을 0°(영점 자세)에 두고, 혼은 1-2에서 표시한 자리 그대로** 둔다. 영점 자세는 맨 위 조립 그림의 모습이다.

| 관절 | 0°일 때 |
| --- | --- |
| 고관절 요 | 발끝이 곧게 앞을 본다 |
| 고관절 롤 · 피치 | 다리가 곧게 아래로 — 앞에서 보아도 옆에서 보아도 |
| 무릎 · 팔꿈치 | 곧게 편다 |
| 발목 피치 · 롤 | 발바닥이 다리와 직각 — 다리를 곧게 세우면 발바닥이 바닥에 평평하다 |
| 어깨 피치 | 팔이 곧게 아래로 |
| 어깨 롤 | 팔이 몸통 옆에 붙는다(벌리지 않는다) |
| 목 팬 · 틸트 | 머리가 정면을 본다(숙이거나 들지 않는다) |

- 혼이 반듯하면 혼의 구멍과 부품의 구멍이 맞는다(제조사 3D 파일의 혼 구멍 자리로 그렸다 — 실물 확인 전). 45° 어긋난 자리에서도 구멍은 맞으니, 나사를 넣기 전에 관절이 0°인지 눈으로 본다. 구멍이 맞지 않으면 혼을 돌리지 말고 관절의 각을 고친다.
- 그래도 손으로 맞춘 혼의 반듯함 · 나사 구멍의 틈 · 기어의 놀이만큼은 어긋난다(몇 도). 걷기 정책은 **서보 영점이 3° 안**이면 된다 — 영점 오차를 관절마다 ±2.9°까지 겪으며 배웠고, 6°까지도 걷다가 0.3 m/s로 밀릴 때 넘어지지 않았다(`docs/reports/v2_robust.md` 5 · 7절). 3°는 축에서 10 cm 떨어진 곳에서 5 mm쯤이다.
- 그래서 **다 조립한 뒤 영점 자세로 붙들고 가운데 맞추기를 한 번 더** 한다(6장 3번). 남은 어긋남은 그것으로 없어진다. 그 뒤로 혼과 부품을 풀었으면 그 관절만 다시 한다.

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

## 6. 첫 전원

> **실물로 해 본 적 없는 차례다.** 펌웨어(`software/firmware/v2`)는 PC에서 가짜 서보 · 시뮬 물리로만 시험했고, 보드에는 컴파일까지만 했다. 보드에서 확인할 것 전체(18항)와 틀렸을 때 고칠 곳은 `software/firmware/v2/board/README.md`의 '실물 확인 목록'에 있다 — 아래는 그 가운데 조립한 로봇으로 하는 차례다. **한 줄이라도 통과하지 못하면 다음으로 가지 않는다.**

### 6-1. 안전 — 먼저 읽는다

| 무엇 | 내용 |
| --- | --- |
| 폰 대신 추 | 처음 서고 걷는 시험은 폰 대신 같은 무게(약 {{phone_g}} g)의 추를 폰 받침에 테이프나 고무줄로 단단히 묶어서 한다. 넘어질 때 폰을 지키는 동작은 아직 없다 |
| 넘어지면 | 몸통이 {{fall_deg}}° 넘게 기운 채 {{fall_s}}초가 지나면 모든 서보의 힘을 뺀다 — 로봇은 그대로 쓰러진다. 다시 세우려면 들어 올려 '끄기'를 보낸 뒤, 붙든 채 '서기'(6-2의 18번부터) |
| 힘이 빠질 때 | 끄기 · 넘어짐 · 배터리 바닥 · 서보가 답하지 않을 때 힘이 빠진다. 앉은 자세에서 힘이 빠지면 **0.6초 안에 뒤로 눕는다** — 끌 때는 등 뒤를 손으로 받친다 |
| 배터리 | {{batt_warn}} V 아래 알림 · {{batt_walk}} V 아래에서는 걷지 않고 선다 · {{batt_cut}} V 아래가 {{batt_hold}}초 이어지면 앉은 뒤 힘을 뺀다. 걷는 시험은 충전한 배터리로 |
| 서보 온도 | {{temp_c}} °C에 닿으면 걷기를 멈춘다 |
| 폰 연결 | 살아 있음 신호가 {{hb_s}}초 끊기면 걷기를 멈추고 선다 |
| 충전 | **충전할 때는 스위치를 끈다**(4절) |
| 보드의 서비스 | 리눅스 쪽 `arduino-router`를 다시 켜면 마이크로컨트롤러가 처음부터 다시 시작한다 — 서 있는 로봇에서는 하지 않는다 |
| 자리 | 평평하고 미끄럽지 않은 바닥, 둘레 1 m를 비운다. 처음 몇 번은 한 사람이 늘 로봇 곁에서 붙들 수 있게 |
| 세게 미는 시험 | 처음에는 하지 않는다. 옆으로 세게 밀리면(시뮬의 0.5 m/s 밀림) 발을 엇걸어 디디다 두 발이 부딪힐 수 있고, 그 순간 고관절 요크에 계산한 강도를 넘는 힘이 걸린다(`docs/reports/v2_strength.md`의 '남은 것') — 발끼리 부딪히는 것이라 매트 위에서도 같다. 하려면 고관절 요크(`hip_yoke.stl` · `hip_yoke_r.stl`) 여분을 먼저 뽑아 둔다 |

### 6-2. 차례

서기 · 걷기 · 끄기는 **보드의 명령 콘솔**(`mobi_console.py` — 폰 · 블루투스 없이 UNO Q의 리눅스 셸에서)로 보낸다. 명령은 `stand` · `sit` · `off` · `walk:앞[:옆[:돌기]]` · `stop` · `wait:초`이고, 대화로 쓰면 빈 줄(Enter)이 걷기 멈춤이다. 상태는 1초에 한 줄(모드 · 배터리 · 롤 · 피치 · 표시)로, 사건은 말로 찍힌다. 콘솔을 끝내면(Ctrl-C · 터미널이 닫힘) 멈춤을 보내고, 로봇은 0.5초 뒤 걷기를 멈추고 선다 — 힘은 켜진 채이고 힘을 빼는 것은 `off`(또는 스위치)뿐이다. 보드 위의 명령은 UNO Q의 리눅스 셸에서 친다.

**PC에서 먼저 연습한다**(하드웨어 없이 — 같은 명령이 펌웨어 코어 + 가짜 서보 + 시뮬 물리로 가고 같은 줄이 찍힌다): `python -m bench.mobi_tool --sil stand wait:5 walk:0.1 wait:4 stop wait:2 off`. 서보 전원이 늦게 들어오는 순서(12번)는 `--power-at 3`, 움짤은 `--gif <파일>`.

| # | 할 일 | 통과 | 아니면 |
| --- | --- | --- | --- |
| | **가. 보드 단자 — 서보 줄을 보드에 꽂기 전에**(조립 중 4절에서 꽂기 전에 해 두면 좋다) | | |
| 1 | 구동 보드가 V1.1인지 본다(보드에 적힌 판). 서보를 꽂지 않은 채 멀티미터로: 스위치를 끈 채 단자 셋의 핀마다 배터리 단자(XH)의 − 쪽과 통하는지 보고(통하는 핀이 GND), 배터리를 꽂고 스위치를 켠 뒤 가운데 핀과 GND 사이를 잰다 | GND · 전원(배터리 전압) · 신호의 자리가 서보 케이블(서보 사양서: 1 신호 · 2 전원 · 3 GND)과 맞는다 | 꽂지 않는다 — 옛 판(2026-10-02 전)은 신호와 GND가 뒤바뀌어 있다 |
| | **나. 어댑터로 — 줄마다**(보드는 꺼 둔다. 덮개 T6을 덮기 전이 편하다) | | |
| 2 | 서보 줄 하나를 보드에서 빼 USB 어댑터에 꽂는다(1-2와 같은 연결, 전류 한도 2 A). `python -m bench.hd1910.scan --port <포트>` | 그 줄의 번호가 모두 답한다(6-3 표) | 빠진 번호 앞뒤의 케이블, 스티커와 1-1 표 |
| 3 | **가운데 맞추기를 한 번 더**: 6-3 표의 묶음마다 관절을 영점 자세(1-3)에 두고 — 다리 두 묶음은 영점 지그에 얹거나(지그는 선택 — 없으면 6-3 표의 '지그가 없으면'대로), 팔 · 목은 손으로 붙들고 — `python -m bench.hd1910.centre --port <포트> --ids <번호들>` | 모두 '2° 안' 예 | 그 묶음을 다시 |
| 4 | 관절 방향: 힘이 꺼진 채 6-4 표의 관절을 '돌려 볼 쪽'으로 손으로 20°쯤 돌려 붙들고 `scan` | 그 번호의 위치가 표의 '서보 값'처럼 {{centre}}보다 커지거나 작아진다 | 걷지 않는다. 스티커와 번호가 맞는지 먼저 보고, 맞으면 `servos.yaml`의 그 관절 `dir`이 틀린 것이다 — 알린다 |
| 5 | 설정 대조: `python -m bench.hd1910.config --port <포트> --ids <그 줄의 번호들> --check` | 모두 같다 | `config --joint <이름>`으로 다시 쓴다 |
| 6 | 줄을 보드에 다시 꽂는다. 세 줄 모두 2~6을 되풀이한다 | — | — |
| | **다. 전원을 넣기 전** | | |
| 7 | 배터리를 충전하고(스위치를 끈 채 충전기를 잭에), 팩의 플러그를 보드의 배터리 단자에 꽂는다. 스위치는 꺼 둔다 | — | — |
| 8 | 마이크로컨트롤러 프로그램(개발 빌드): UNO Q를 USB-C로 PC에 잇고(스위치는 끈 채 — 서보에는 전원이 가지 않는다) `bash software/firmware/v2/board/build.sh --dev --upload /dev/ttyACM0` | 컴파일과 올리기가 끝난다 | 컴파일 도구 받기는 `software/firmware/v2/board/README.md` '빌드 · 올리기' |
| 9 | 리눅스 쪽 프로그램: `software/firmware/v2/board/linux/`의 세 파일(`bridge.py` · `mobi_proto.py` · `mobi_console.py`)을 보드의 `/home/arduino/mobi/`에 복사한다(저장소 없이 돈다). 첫 시험은 다리(`bridge.py`)를 서비스로 두지 않는다 — 다리와 콘솔은 같이 돌지 않는다 | `python3 mobi_console.py --help`가 명령을 찍는다 | 폰과 이으려면 python3-dbus · python3-gi가 있어야 한다(콘솔에는 필요 없다) |
| 10 | 보드에서 `nc 127.0.0.1 7500`(Monitor) | 5초마다 `mobi pol_us …` 한 줄 | 줄이 없으면 프로그램이 적재되지 않은 것(board/README 11번) |
| | **라. 첫 전원 — 로봇을 등으로 눕혀 둔 채** | | |
| 11 | 스위치를 켠다(UNO Q가 USB-C로 먼저 켜져 있어도 된다 — 12번). 켠 뒤 서기 전까지 1초 넘게 건드리지 않는다(자이로 영점 — 움직이면 다시 잡는다) | 켜는 순간 서보가 움찔하지 않는다. Monitor 첫 줄까지 걸린 시간을 적어 둔다 | 움찔하면 끈다(board/README 4번 — 켤 때의 글이 서보 버스로 나간다) |
| 12 | 서보 20개. 프로그램은 힘을 넣지 않은 동안 빠진 서보를 1초에 10번 다시 부른다 — USB-C로 UNO Q가 먼저 켜져 있던 채 스위치를 켜도, 서보 전원이 들어오면 모두 찾아 설정(P · D)을 다시 쓰고, 1초 가만히 둔 동안 자이로 영점을 다시 잡은 뒤 서기를 받는다(시뮬 1.1초). 힘은 스스로 넣지 않는다 — `stand`가 있어야 한다 | Monitor에 `servos missing 0x0`, 콘솔의 상태 줄에서 '서보 오류'가 사라진다 | 켜진 값을 1-1 표의 'Monitor 비트'에서 찾는다 → 그 서보의 케이블 · 번호(콘솔은 '서보 18번(왼 무릎) 답 없음'처럼 찍는다). 고친 뒤 꽂으면 다시 찾는다. 찾지 못하면 보드를 다시 켠다(USB-C를 빼고 스위치를 껐다 켜기) — board/README 18번 |
| 13 | 정책 계산 시간 | `pol_us`의 가장 큰 값이 15000(15 ms) 아래, `overruns 0`(시뮬은 8 ms로 가정했다) | 걷지 않는다 — board/README 5번 |
| 14 | IMU | `imu n/err`의 n이 1초에 약 450씩 늘고 err가 늘지 않는다 | board/README 7번 |
| 15 | 기울기 방향: 보드에서 `python3 mobi_console.py`(대화)를 켜 두고(상태가 1초에 한 줄 — `롤 +0.3° 피치 −1.2°`) 로봇을 세워 앞으로 · 오른쪽으로 기울인다 | 앞으로 숙이면 피치가 +, 오른쪽으로 기울면 롤이 + | `software/firmware/v2/config.yaml`의 `imu.mount` → `python -m sim.v2.fw.gen` → 8번을 다시(board/README 9번) |
| | **마. 기울기 영점 — 한 번만** | | |
| 16 | 로봇을 평평한 바닥에 세워(다리를 곧게, 두 발바닥을 바닥에 평평히) 몸통이 앞에서도 옆에서도 똑바로 서게 붙든 채 보드에서 `python3 bridge.py --zero-tilt`(15번의 콘솔은 먼저 끝낸다 — Ctrl-C). 보드를 다시 켜고(USB-C를 뺀 채 스위치를 껐다 켠다) 15번처럼 본다 | 바로 선 채 roll · pitch가 0 가까이 — 꺼도 남는다 | 8°가 넘는 보정은 받지 않는다 → 15번(방향)부터. 남지 않으면 board/README 10번 |
| | **바. 서기 · 걷기 · 끄기 — 명령 콘솔로** | | |
| 17 | 폰 받침에 추를 묶는다(6-1). 보드에서 `python3 mobi_console.py`(대화)를 켠다 — 다리가 서비스로 돌고 있으면 먼저 `sudo systemctl stop mobi-bridge` | `이어짐: 펌웨어 2.0 · 규약 1 · 관절 20`과 상태 줄 | '이미 돌고 있다' → 다리를 멈춘다. '답하지 않는다' → 10번(Monitor)부터 |
| 18 | 로봇을 바닥에 세워 몸통을 두 손으로 붙든 채 `stand` | 3초 동안 서기 자세로 가고, 0.6초 뒤 걷기 정책이 맡는다 | 관절 하나라도 반대로 가면 바로 스위치를 끈다 → 4번부터 |
| 19 | 손을 조금씩 늦추다가 뗀다(손은 몸통 곁에 둔다) | 혼자 서고, 몸통이 크게 흔들리지 않는다 | 다시 붙들고 `off` |
| 20 | 첫 걸음: `walk:0.1`로 2~3초 → 빈 줄(Enter)로 멈춤 | 앞으로 걷고(상태 줄 '걷기 · … · 걷는 중'), 멈추면 선다('서기') | 붙들고 `off`. 배터리가 {{batt_walk}} V 아래면 걷지 않는 것이 맞다 |
| 21 | 등 뒤에 손을 대고 `off` | 걷던 중이면 1초 서 있다가 앉고, 힘을 뺀 뒤 0.6초 안에 뒤로 눕는다 — 손으로 받아 눕힌다 | — |
| 22 | 콘솔을 끝내고(Ctrl-C) 스위치를 끈다 | 상태 줄이 '끄기'였다 | — |

- 걷기 속도는 앞 {{vx_hi}} · 뒤 {{vx_lo}} m/s · 옆 ±{{vy}} m/s · 돌기 ±{{wz}} rad/s까지 받는다(정책이 배운 범위). 처음에는 0.10부터 조금씩.
- 18~21번은 대본으로도 된다: `python3 mobi_console.py stand wait:6 walk:0.1 wait:3 stop wait:2 off`(끝이 `off`면 힘이 빠질 때까지 본다) — 첫 시험은 한 줄씩 치는 대화가 낫다.
- 폰으로 하려면: 콘솔을 끝내고 다리를 서비스로 켠다(board/README — 처음 본딩한 폰만 받는다). PC 블루투스로 폰 대신 보내는 길(`python -m bench.mobi_tool --ble`)은 bleak가 있어야 하고 시험하지 못했다.
- 몇 번 잘 되면 추 대신 폰으로 한다 — 넘어질 때 폰을 지키는 동작이 아직 없다는 것을 알고.

### 6-3. 가운데 맞추기 묶음(6-2의 2~3번)

| 묶음 | 줄 | 번호(`--ids`) | 붙드는 법 |
| --- | --- | --- | --- |
{{centre_rows}}

{{jig_text}}

### 6-4. 관절 방향 표(6-2의 4번)

'돌려 볼 쪽'은 관절 범위 안쪽으로 고른 방향이다(왼쪽 · 오른쪽은 로봇의 왼쪽 · 오른쪽). 서보 값은 가운데({{centre}})에서 그쪽으로 돌렸을 때. 서보가 세는 방향의 가정(`ccw_positive: {{ccw}}`)이 바뀌면 이 표도 바뀐다.

| 번호 | 관절 | 돌려 볼 쪽 | 서보 값 |
| --- | --- | --- | --- |
{{dir_rows}}

## 7. 아직 정하지 않은 것

| # | 내용 |
| --- | --- |
| 1 | 서보 번호 표 · 서보 준비 · 영점 자세 · 첫 전원 차례 — 1-1~1-3절과 6장에 적었다. 실물로 해 본 적은 없다 |
| 2 | 케이블 길이와 묶는 자리 — 실물로 맞춰 본 뒤 |
| 3 | 배터리 팩의 실제 크기(받침판의 턱은 38 × 70에 틈 0.7로 그렸다) |
| 4 | LED 기판과 삼각형 조각 — 가슴 창 둘레 시험 출력으로 확인 |
| 5 | 끼우는 자리의 틈(0-1-1) — 고관절 덩어리 시험 출력으로 프린터의 치수 오차를 본 뒤 필요하면 보정 |
| 6 | 명령 도구 — 보드의 명령 콘솔(`mobi_console.py`)과 PC 연습(`python -m bench.mobi_tool --sil`)이 생겼다(6장). 실물로 써 본 적은 없다(콘솔은 가짜 라우터 · 시뮬로만). PC 블루투스 길(`--ble`)은 bleak가 있어야 하고 가짜 손님으로만 시험했다. 폰 앱은 보류 중 |
| 7 | 영점 지그(선택) — 다리 열두 관절은 지그를 그렸다(6-3절. 형상 검사: 관절 하나가 2° 틀어지면 지그에 걸리거나 틈이 벌어진다). 실물로 써 본 적은 없다. 걷기 정책은 영점 3° 안이면 되어 지그 없이 손으로 붙들어도 된다(스스로 정한 것 206). 팔 · 목은 손으로 붙든다 |
| 8 | 첫 서보로 정할 것: 서보가 세는 방향(`ccw_positive`), 가운데 값(2047 · 2048), 번호 · 가운데 맞추기가 전원을 꺼도 남는지, 혼이 반듯할 때 부품의 구멍과 맞는지 |
| 9 | 보드로 정할 것: 단자의 핀 순서, 버스 방향 전환 · 켤 때 버스로 나가는 글, 정책 계산 시간(15 ms 안), IMU가 놓인 방향, 꺼져도 남는 값, 켜지는 데 걸리는 시간, 서보 전원이 늦게 들어올 때 다시 찾는지(시뮬에서는 64 ms에 찾고 1.1초 뒤 서기를 받는다 — 6장 12번) — 전체 18항은 `software/firmware/v2/board/README.md` |
| 10 | 걸을 때 전류(어림 4 A)와 보드의 배터리 단자(XH, 3 A급) — 판매처에 묻거나 잰다(`docs/reports/v2_electronics_notes.md` 9-4절) |
| 11 | 넘어질 때 폰을 지키는 동작, 끌 때 천천히 눕는 동작 — 아직 없다(그때까지 추로 시험하고, 끌 때 손으로 받친다) |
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
    Y = _yaml(SERVOS_YAML)
    C = _yaml(FW_CONFIG)
    T = servo_table(cab, Y)
    servo_rows = "\n".join(f"| {r['line']} {r['pos']} | {r['id']} | {r['ko']} | `{r['joint']}` | {r['kp']} | 0x{r['bit']:X} |" for r in T)
    centre_rows = "\n".join(f"| {g} | {line} | `{','.join(str(i) for i in ids)}` | {HOLD[g]} |" for g, line, ids in centre_groups(T))
    dir_rows = "\n".join(f"| {r['id']} | {r['ko']} | {r['try']} | {r['value']} |" for r in sorted(T, key=lambda r: r["id"]))
    B, cmd = C["battery"], C["command"]
    rep_fw = {
        "{{servo_rows}}": servo_rows, "{{centre_rows}}": centre_rows, "{{dir_rows}}": dir_rows, **jig_fills(),
        "{{srv_verified}}": str(Y["verified"]).lower(), "{{ccw}}": str(Y["ccw_positive"]).lower(), "{{centre}}": str(Y["centre_steps"]),
        "{{phone_g}}": f"{P.head.phone_mass:.0f}", "{{fall_deg}}": f"{C['fall']['tilt_deg']:g}", "{{fall_s}}": f"{C['fall']['hold_s']:g}",
        "{{batt_warn}}": f"{B['warn_v']:.1f}", "{{batt_walk}}": f"{B['walk_min_v']:.1f}", "{{batt_cut}}": f"{B['cut_v']:.1f}", "{{batt_hold}}": f"{B['hold_s']:g}",
        "{{temp_c}}": f"{C['temp']['limit_c']:g}", "{{hb_s}}": f"{C['heartbeat_timeout_s']:g}",
        "{{vx_hi}}": f"{cmd['vx'][1]:g}", "{{vx_lo}}": f"{-cmd['vx'][0]:g}", "{{vy}}": f"{cmd['vy'][1]:g}", "{{wz}}": f"{cmd['wz'][1]:g}",
    }
    rep = {
        **rep_fw,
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


def jig_fills() -> dict:
    """다리 영점 지그의 글(cad.v2.jig.MANUAL_TEXT)과 숫자(jig.json — python -m cad.v2.jig가 쓴다)."""
    from cad.v2.jig import MANUAL_TEXT
    J = json.loads((ROOT / "hardware" / "cad" / "v2" / "jig.json").read_text(encoding="utf-8"))
    m, st = J["mass"], J["stack"]
    lo, hi = min(v["jig_robot_deg"] for v in st.values()), max(v["jig_robot_deg"] for v in st.values())
    text = (MANUAL_TEXT.rstrip() + "\n\n"
            f"![다리 영점 지그]({FIG}/jig.png)\n\n"
            f"- 지그의 크기 {m['size'][0]:.0f} × {m['size'][1]:.0f} × {m['size'][2]:.0f} mm · {m['g']:.0f} g · {m['time']}(슬라이서) — 로봇 부품이 아니라 도구다.\n"
            f"- 남는 오차(계산): 지그의 출력 오차 ±0.2 mm에서 오는 몫은 관절마다 {max(v['jig_deg'] for v in st.values()):.1f}° 안, 로봇 부품의 출력 오차까지 치면 {lo:.1f}~{hi:.1f}°"
            "(`hardware/cad/v2/jig.json`의 `stack`) — 걷기 정책이 바라는 3° 안에 넉넉히 든다. 서보 기어의 놀이는 여기에 들어 있지 않다.")
    return {"{{jig_text}}": text, "{{jig_size}}": f"{m['size'][0]:.0f} × {m['size'][1]:.0f} × {m['size'][2]:.0f}", "{{jig_g}}": f"{m['g']:.0f}", "{{jig_time}}": m["time"]}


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


FW = ROOT / "software" / "firmware" / "v2"
SERVOS_YAML = FW / "servos.yaml"            # 관절 → 서보 번호 · 방향 · 범위 · 묶음(펌웨어 헤더 gen/servo_data.h의 원본)
FW_CONFIG = FW / "config.yaml"              # 펌웨어 값(배터리 · 넘어짐 · 명령 범위)
POLICY_H = FW / "gen" / "policy_data.h"     # enum Joint — 펌웨어의 관절 순서(Monitor의 servos missing 비트 자리)

# 관절 각이 느는 쪽 / 주는 쪽(CLAUDE.md '좌표계': y축 +는 아래로 뻗은 끝이 뒤로, x축 +는 끝이 왼쪽(+y)으로, z축 +는 위에서 보아 반시계)
TURN = {"hip_yaw": ("발끝이 왼쪽으로 돈다", "발끝이 오른쪽으로 돈다"), "hip_roll": ("다리가 왼쪽으로", "다리가 오른쪽으로"),
        "hip_pitch": ("다리가 뒤로", "다리가 앞으로"), "knee": ("무릎이 굽는다", "무릎이 뒤로 젖혀진다"),
        "ankle_pitch": ("발끝이 내려간다", "발끝이 올라간다"), "ankle_roll": ("발바닥이 왼쪽을 본다", "발바닥이 오른쪽을 본다"),
        "shoulder_pitch": ("팔이 뒤로", "팔이 앞으로"), "shoulder_roll": ("팔이 왼쪽으로", "팔이 오른쪽으로"),
        "elbow": ("팔꿈치가 뒤로 젖혀진다", "팔꿈치가 굽는다(아래팔이 앞으로)"), "neck_pan": ("고개가 왼쪽으로", "고개가 오른쪽으로"),
        "neck_tilt": ("고개를 숙인다", "고개를 든다")}
HOLD = {"왼다리": "영점 지그에 얹는다(아래). 지그가 없으면: 로봇을 등으로 눕히고 다리를 곧게 — 발끝은 곧게 위로, 발바닥은 세워 둔 책 같은 평평한 면에 댄다",
        "오른다리": "왼다리와 같다",
        "목": "머리가 정면을 보게(숙이거나 들지 않게)",
        "왼팔": "팔을 곧게 펴서 몸통 옆에 붙인다",
        "오른팔": "왼팔과 같다"}


def _yaml(path: Path) -> dict:
    import yaml
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def joint_order(path: Path = POLICY_H) -> list:
    """펌웨어의 관절 순서(gen/policy_data.h의 enum Joint) — servos missing의 비트 j가 이 순서의 j번째 관절이다."""
    import re
    body = re.search(r"enum Joint \{(.*?)\};", path.read_text(encoding="utf-8"), re.S).group(1)
    pairs = sorted((int(i), n.lower()) for n, i in re.findall(r"J_(\w+)\s*=\s*(\d+)", body))
    assert [i for i, _ in pairs] == list(range(len(pairs)))
    return [n for _, n in pairs]


def servo_table(cab: list, Y: dict | None = None) -> list:
    """서보 번호 표(설명서 1-1 · 6장): servos.yaml의 관절마다 번호 · 줄 · 줄 안 순서 · P · Monitor 비트 · 방향 확인 칸. 줄과 순서는 케이블 표(assembly.cables)에서, 줄 · 순서대로."""
    Y = Y or _yaml(SERVOS_YAML)
    ko = assembly_names()
    cad = lambda j: j.replace("shoulder_pitch", "shoulder")             # servos.yaml 이름 → CAD · 케이블 표의 서보 이름
    where, n = {}, Counter()
    for line, _a, b, _d, _L in cab:
        n[line] += 1
        where[b] = (line, n[line])
    order = joint_order()
    pol = 1 if Y["ccw_positive"] else -1
    rows = []
    for r in Y["joints"]:
        j = r["joint"]
        kind = j[2:] if j[:2] in ("l_", "r_") else j
        sign = r["dir"] * pol                                            # 서보 값이 늘 때 관절 각이 느는가(펌웨어와 같은 식)
        lo, hi = r["lo_deg"], r["hi_deg"]
        side = 1 if hi > -lo else -1 if hi < -lo else (-1 if j.startswith("r_") else 1)     # 범위가 넓은 쪽(같으면 바깥 쪽)
        turn = TURN[kind][0 if side > 0 else 1]
        if kind in ("hip_roll", "ankle_roll", "shoulder_roll", "hip_yaw") and j[:2] in ("l_", "r_"):
            outward = (side > 0) == j.startswith("l_")
            turn += "(바깥)" if outward else "(안쪽)"
        line, pos = where[cad(j)]
        rows.append({"joint": j, "id": r["id"], "ko": ko[cad(j)], "line": line, "pos": pos, "kp": Y["groups"][r["group"]]["kp"],
                     "bit": 1 << order.index(j), "try": turn, "value": "커진다" if sign * side > 0 else "작아진다"})
    assert sorted(r["joint"] for r in rows) == sorted(order) and len({r["id"] for r in rows}) == len(rows)
    lines = list(dict.fromkeys(line for line, *_ in cab))
    return sorted(rows, key=lambda r: (lines.index(r["line"]), r["pos"]))


def centre_groups(T: list) -> list:
    """가운데 맞추기를 한 번에 하는 묶음(한 사람이 붙들 수 있는 만큼): [(묶음, 줄, [번호…])] — 다리는 줄째, 상체 줄은 목 · 왼팔 · 오른팔."""
    out = {}
    for r in T:
        j = r["joint"]
        g = r["line"] if "다리" in r["line"] else "목" if j.startswith("neck") else "왼팔" if j.startswith("l_") else "오른팔"
        out.setdefault(g, (r["line"], []))[1].append(r["id"])
    return [(g, line, ids) for g, (line, ids) in out.items()]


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
