# 하드웨어 — 만들기

Mobi의 기구 설계와 조립 자료다. 모든 치수는 저장소 맨 위의 [`params/robot.yaml`](../params/robot.yaml) 한 곳에서 읽는다
(소프트웨어도 같은 파일을 읽는다).

| 폴더 | 내용 |
| --- | --- |
| [`assembly/`](assembly/README.md) | **조립 설명서**(README.md), [BOM](assembly/bom.md), [출력 목록](assembly/print_list.md), 조립 단계 원본(`steps.yaml`), 만능기판 허브 배치(`hub.yaml`), 그림(`img/`) |
| [`exports/`](exports/README.md) | 바로 쓰는 3D 파일 — 출력용 STL(출력 방향)과 조립 위치 STEP. 코드를 돌리지 않고 출력할 때 |
| [`cad/`](cad) | build123d CAD 코드 — `parts/`(부품), `assemblies/`(조립), 단계별 검사·산출물(`stage0` ~ `stage51`), `blueprint`(조립·설계도 페이지) |
| [`refs/`](refs) | 참고 그림 4장(정면·뒷면·옆·위) |
| [`power_board_candidate/`](power_board_candidate/README.md) | 직접 만드는 전원 기판 후보 — 1호기에는 쓰지 않는다(판매판 후보) |

## 자주 쓰는 명령

저장소 맨 위에서 `source env.sh` 뒤에 돌린다.

```bash
python -m cad.vendor fetch       # 제조사 공식 STEP·도면을 vendor/에 받는다(저장소에 넣지 않음)
python -m cad.stage2 --quick     # 부품 CAD·간섭·출력 검사(약 1분) → out/stage2/ (stl/ · step/)
python -m cad.assembly51 check   # 조립 상태 가상 검사(3분) → assembly/check.json
python -m cad.docs51 all         # 조립 설명서·BOM·출력 목록·그림을 다시 만든다(2분)
python -m cad.blueprint          # 조립·설계도 페이지(약 1분) → out/blueprint/
```

형상을 바꾸면 검사와 시뮬레이션 모델도 다시 만들어야 한다 — 순서는 저장소 맨 위 [CLAUDE.md](../CLAUDE.md)의 명령 표에 있다.
