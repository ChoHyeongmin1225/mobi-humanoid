# 기록

Mobi를 만들며 남긴 설계서, 결정, 단계 보고서다.

| 파일 | 내용 |
| --- | --- |
| [`SPEC.md`](SPEC.md) | 설계서(v1.18). 평소에는 고치지 않는다 — 달라진 것은 결정 기록과 보고서에 적는다 |
| [`DECISIONS.md`](DECISIONS.md) | 사용자 결정과 '스스로 정한 것'(1 ~ 139) |
| [`reports/`](reports) | 단계 보고서와 그림 — 아래 표 |

## 단계 보고서

| 단계 | 내용 | 보고서 |
| --- | --- | --- |
| 0 준비 | 저장소, params, XL430·폰·더미 폰 모델 | [stage0](reports/stage0.md) |
| 1 골격 | 관절 좌표계, 상자 모델, OpenCR 배치 비교, 정적 토크 | [stage1](reports/stage1.md) |
| 2 · 2.1 부품 CAD | 브래킷·몸통·팔·다리·발·머리, 간섭·출력 검사, 자기 충돌 | [2](reports/stage2.md) · [2.1](reports/stage21.md) |
| 3 ~ 3.7 시뮬 | CAD 질량 모델, 서보 모델, 토크·보행 게이트, 스켈레톤 확정, 넘어짐 반사, 정지턱·가드 | [3](reports/stage3.md) · [3.4](reports/stage34.md) · [3.6](reports/stage36_recheck.md) · [3.7](reports/stage37.md) |
| 5-1 설계 마감 | 나사·인서트·케이블, 전원 허브, 조립 순서 | [stage51](reports/stage51.md) · [조립 설명서](../hardware/assembly/README.md) |
| 구매 부품 외곽 | OpenCR·배터리 팩·허브·XIAO·충전 모듈 | [bought_outline](reports/bought_outline.md) |
| 보행 연구 W0 – W3 · G1 | 강화학습 보행, 하드웨어 견주기, 굴림 발판, 마지막 정책 | [W0](reports/walk_w0.md) · [W1](reports/walk_w1.md) · [W2](reports/walk_w2.md) · [W3](reports/walk_w3.md) · [발판](reports/walk_foot_plate.md) · [마지막 정책](reports/walk_final.md) |
| 4-1 펌웨어 SIL | 펌웨어 코어를 MuJoCo에 붙임, 실물에 올릴 정책, 안전 동작 | [stage41](reports/stage41.md) |
| 4-3 몸짓·디지털 트윈 | 몸짓 여섯, 시선, 끄기 동작, 얼굴 달린 시뮬 로봇 | [stage43](reports/stage43.md) |

## 옛 경로

2026-12-02에 저장소를 `hardware/` · `software/` · `docs/`로 나눴다. 그 전에 쓴 기록(설계서·결정 기록·보고서) 속 경로는 옛 위치이고, 고치지 않고 그대로 둔다.

| 옛 경로 | 지금 경로 |
| --- | --- |
| `cad/` | `hardware/cad/` |
| `docs/assembly/` | `hardware/assembly/` |
| `docs/power_board_candidate/` | `hardware/power_board_candidate/` |
| `refs/` | `hardware/refs/` |
| `firmware/` · `sim/` · `protocol/` · `app/` · `bench/` · `web/` | `software/firmware/` · `software/sim/` · … |
| `SPEC.md` | `docs/SPEC.md` |

`params/`, `tests/`, `docs/reports/`, `docs/DECISIONS.md`, `out/`, `vendor/`는 그대로다.
