# Mobi — 폰을 얼굴로 쓰는 오픈소스 이족 휴머노이드

Mobi는 **MO**bile-phone **BI**ped(폰을 단 두 발 로봇)에서 딴 이름이다. [English summary](#english-summary)

갤럭시 S23 Ultra를 얼굴로 쓰는 20자유도 이족 휴머노이드(다이나믹셀 20개 — 고관절 롤 XM430-W350 2 · 무릎 XC430-W240 2 · XL430 16, 보드 OpenCR + XIAO ESP32S3)의
기구 CAD, 시뮬레이션 모델, 보행 정책, 펌웨어다. 설계서는 [docs/SPEC.md](docs/SPEC.md)(v1.18)이고, 모든 치수는 [params/robot.yaml](params/robot.yaml) 하나에서만 읽는다.
지금까지는 모두 가상(CAD와 MuJoCo)이고, 출력·구매·조립·보드에 올리기는 아직 하지 않았다. 가상으로 하는 단계는 4-3까지 끝났다(2026-11-26) — 남은 것은 실물(단계 5)과 앱(단계 6)이다.

## 무엇이 어디에

| 폴더 | 무엇 | 먼저 볼 것 |
| --- | --- | --- |
| [`hardware/`](hardware/README.md) | **만들기** — CAD 코드, 조립 설명서·BOM·출력 목록, 출력용 STL·STEP, 참고 그림 | [조립 설명서](hardware/assembly/README.md) · [3D 파일](hardware/exports/README.md) |
| [`software/`](software/README.md) | **움직이기** — 펌웨어, 시뮬레이션·보행 연구·디지털 트윈, BLE 프로토콜, 앱 상수, 시험 도구 | [펌웨어](software/firmware/README.md) |
| [`docs/`](docs/README.md) | **기록** — 설계서, 결정 기록, 단계 보고서 | [설계서](docs/SPEC.md) · [결정 기록](docs/DECISIONS.md) |
| [`params/`](params) | 모든 치수와 설정 — 하드웨어와 소프트웨어가 같이 읽는 한 곳 | [robot.yaml](params/robot.yaml) · [walk.yaml](params/walk.yaml) |
| [`tests/`](tests) | pytest — 치수·형상·시뮬·펌웨어가 서로 맞는지 | |

작업 규칙과 명령 표는 [CLAUDE.md](CLAUDE.md)에 있다.

## 단계

| 단계 | 내용 | 상태 |
| --- | --- | --- |
| 0 준비 | 저장소, params, XL430·폰·더미 폰 모델 | 끝 — [보고서](docs/reports/stage0.md) |
| 1 골격 | 관절 좌표계, 상자 모델, OpenCR 배치 비교, 정적 토크 | 끝 — [보고서](docs/reports/stage1.md) |
| 2 · 2.1 부품 CAD | 브래킷·몸통·팔·다리·발·머리, 간섭·출력 검사, 자기 충돌 | 끝 — [2](docs/reports/stage2.md) · [2.1](docs/reports/stage21.md) |
| 3 ~ 3.7 시뮬 | CAD 질량 모델, 서보 모델, 토크·보행 게이트, 스켈레톤 확정, 넘어짐 반사, 정지턱·가드 | 끝 — [3](docs/reports/stage3.md) · [3.4](docs/reports/stage34.md) · [3.6](docs/reports/stage36_recheck.md) · [3.7](docs/reports/stage37.md) |
| 5-1 설계 마감·조립 설명서(가상) | 나사·인서트·케이블, 전원 허브, 조립 순서 | 끝 — [보고서](docs/reports/stage51.md) · [조립 설명서](hardware/assembly/README.md) |
| 보행 연구 W0–W3 · 관문 G1 | 강화학습 보행, 하드웨어 견주기, 굴림 발판, 마지막 정책 | 끝 — [W2](docs/reports/walk_w2.md) · [W3](docs/reports/walk_w3.md) · [발판](docs/reports/walk_foot_plate.md) · [마지막 정책](docs/reports/walk_final.md) |
| 4-1 펌웨어 SIL(가상) | 펌웨어 코어(C++)를 MuJoCo에 붙임, 실물에 올릴 정책, 안전 동작, 스케치 컴파일 확인 | 끝(가상) — [보고서](docs/reports/stage41.md) |
| 4-3 몸짓·디지털 트윈(가상) | 몸짓 여섯, 시선, 끄기 동작 다듬기, 앱과 같은 명령으로 움직이는 얼굴 달린 시뮬 로봇 | 끝(가상) — [보고서](docs/reports/stage43.md) |
| 5 구매·출력·조립·실물 확인 | 5-1 문서대로. 실물로만 답이 나오는 것은 [software/firmware/README.md](software/firmware/README.md)의 확인 목록 | 사용자 |
| 6 앱 | 안드로이드 앱 | 별도 설계서 |

## 준비

저장소를 받은 폴더에서:

```bash
uv venv .venv --python 3.12 && uv pip install --python .venv/bin/python -r requirements.txt
source env.sh                 # .venv + MUJOCO_GL=egl + 모듈 경로(hardware/ · software/)
python -m cad.vendor fetch    # ROBOTIS 공식 STEP·도면(저장소에 넣지 않음)
```

강화학습 환경(`.venv-rl`), 스케치 컴파일 도구(`vendor/tools/arduino`)는 필요할 때 따로 만든다(CLAUDE.md, software/firmware/README.md).

## 실행(자주 쓰는 것 — 나머지는 CLAUDE.md의 명령 표)

```bash
python -m pytest -q                      # 전체 테스트(약 15분)
python -m pytest -q -m "not slow"        # 빠른 것만
python -m cad.stage2 --quick             # 부품 CAD·간섭·출력 검사(약 1분)
python -m cad.exports                    # 출력용 STL·조립 위치 STEP → hardware/exports/
python -m sim.sil.gen && python -m sim.sil.build    # 펌웨어 생성 헤더 + PC 빌드(out/sil/libfw.so)
python -m bench.phone_tool --sil stand wait:5 walk:0.2 wait:5 stop    # 펌웨어를 물린 시뮬에 폰 명령 보내기
python -m sim.sil.eval robust            # 무작위 1,000회를 펌웨어로
bash software/firmware/build_sketches.sh # 두 보드 스케치 컴파일(도구가 있을 때)
python -m sim.sil.gestures --quick       # 몸짓 여섯을 펌웨어로(감시·토크·균형)
python -m sim.twin.twin demo             # 디지털 트윈 대본 → out/twin/demo.mp4(얼굴이 보이는 영상)
python -m sim.twin.server                # 실시간 트윈 — python -m bench.phone_tool --tcp 127.0.0.1:47600 stand wait:5 gesture:wave:1
python -m sim.twin.page                  # 몸짓·트윈 보고서 페이지 → out/twin_page/(원고 software/web/twin/index.html)
```

## 구조

```
hardware/             만들기
  cad/                build123d 코드 — parts/(부품), assemblies/(조립), 단계별 검사·산출물(stage0~stage51), blueprint(조립·설계도 페이지), exports(3D 파일)
  assembly/           조립 설명서, BOM, 출력 목록, 조립 단계 원본, 만능기판 허브
  exports/            출력용 STL(출력 방향)·조립 위치 STEP — python -m cad.exports
  refs/               참고 그림 4장
  power_board_candidate/  직접 만드는 전원 기판 후보(1호기에는 쓰지 않음)
software/             움직이기
  firmware/           펌웨어 코어(core/, C++) · 생성 헤더(gen/) · 정책(data/) · 스케치(opencr/, ble_bridge/)
  sim/                mjcf/(생성 모델 — 손으로 고치지 않음) · stage3/(서보 모델·게이트·판정) · collision/(자기 충돌 감시)
                      walk/(보행 연구·강화학습) · sil/(펌웨어 SIL) · twin/(디지털 트윈)
  protocol/           BLE 프로토콜(ble.yaml)·몸짓 목록 — 펌웨어 헤더와 앱 상수(app/gen)가 여기서 나온다
  app/                앱 쪽 생성 상수
  bench/              서보 설정 스크립트, 벤치 시험, PC 시험 도구(폰 대신 명령 보내기)
  web/                페이지 원본(조립·설계도, 보행 결과 보고서, 몸짓·트윈 보고서)
docs/                 기록
  SPEC.md             설계서(v1.18). 평소에는 고치지 않는다 — 달라지는 것은 DECISIONS.md와 보고서에 적는다
  DECISIONS.md        사용자 결정과 스스로 정한 것
  reports/            단계 보고서와 그림
params/robot.yaml     모든 치수 + 등급 표(확정·제안·초기값·TBD)     params/walk.yaml  보행 연구·학습 설정
tests/                pytest
vendor/               제조사 STEP·도면, 공개 자료, 도구(내려받음, 커밋 안 함)
out/                  다시 만들면 생기는 산출물(커밋 안 함)
```

## 규칙(요약)

- 치수는 `params/robot.yaml`에서만 읽는다. `hardware/cad/parts`, `hardware/cad/assemblies`에 숫자를 직접 쓰면 테스트가 실패한다.
- 제조사 부품 치수는 공식 STEP·데이터시트에서 가져온다. 모르는 값은 `TBD`로 둔다.
- 단계가 끝나면 보고서를 `docs/reports/`에 남긴다. 문제가 생기면 스스로 정해 계속 가고 `docs/DECISIONS.md`에 적는다(설계서 11장 '스스로 정하기'). 돈이 더 드는 변경, 확정 사양 변경, 저장소 밖의 일(출력·구매·GitHub)은 사용자가 정한다.
- 2026-12-02 전에 쓴 기록 속 경로는 옛 위치다 — 지금 위치는 [docs/README.md](docs/README.md)의 '옛 경로' 표.

## 라이선스

- 코드(파이썬·C++·스케치·셸·자바스크립트·Kotlin·페이지 원본·설정 YAML)는 [MIT](LICENSE).
- 문서·그림·3D 파일(`hardware/exports/`의 STL·STEP)은 [CC BY 4.0](LICENSE-CC-BY-4.0.txt) — 출처(Mobi, 이 저장소 주소)를 밝히면 고쳐 쓰고 다시 배포해도 된다.

## 남의 자료

- 제조사 파일(ROBOTIS 공식 STEP·도면, Seeed·Pololu 자료, GrabCAD 모델)은 저장소에 넣지 않는다 — `python -m cad.vendor fetch`로 받는다([vendor/README.md](vendor/README.md)).
- 보행 연구의 사람 보행 비교에는 Fukuchi, Fukuchi & Duarte (2018), PeerJ 6:e4640, figshare [10.6084/m9.figshare.5722711](https://doi.org/10.6084/m9.figshare.5722711) (CC BY 4.0)를 썼다. 자료는 내려받아 쓰고 저장소에 넣지 않는다.

## English summary

**Mobi (MObile-phone BIped)** is an open-source, 20-DoF biped humanoid that uses a Galaxy S23 Ultra smartphone as its face.
It runs on 20 Dynamixel servos (2 × XM430-W350 hip roll, 2 × XC430-W240 knee, 16 × XL430) with an OpenCR board and a XIAO ESP32S3 BLE bridge.

Everything here is virtual so far: parametric CAD (build123d), MuJoCo simulation and servo models, a walking policy trained with
reinforcement learning, and firmware tested software-in-the-loop. Nothing has been printed, bought, assembled or flashed yet.
The virtual stages are done (through stage 4-3); the physical build (stage 5) and the Android app (stage 6) come next.

| Folder | What is in it |
| --- | --- |
| [`hardware/`](hardware/README.md) | Build it — CAD code, assembly manual, BOM, print list, ready-to-print STL and STEP files |
| [`software/`](software/README.md) | Make it move — firmware, simulation, walking research, digital twin, BLE protocol, bench tools |
| [`docs/`](docs/README.md) | Records — design spec, decision log, stage reports |
| [`params/`](params) | Every dimension and setting, read by both hardware and software |

The documents are written in Korean. Quick start (Python 3.12, [uv](https://docs.astral.sh/uv/)):

```bash
uv venv .venv --python 3.12 && uv pip install --python .venv/bin/python -r requirements.txt
source env.sh                     # venv + module paths (hardware/, software/) + headless MuJoCo
python -m cad.vendor fetch        # official vendor STEP files (not redistributed here)
python -m pytest -q -m "not slow"
```

License: code under the [MIT License](LICENSE); documents, images and 3D files (STL/STEP) under [CC BY 4.0](LICENSE-CC-BY-4.0.txt).
