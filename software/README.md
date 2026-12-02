# 소프트웨어 — 움직이기

Mobi를 움직이는 코드다. 지금까지는 모두 가상(MuJoCo 시뮬레이션과 PC에서 돌리는 펌웨어)이고, 보드에 올려 본 적은 아직 없다.

| 폴더 | 내용 |
| --- | --- |
| [`firmware/`](firmware/README.md) | 펌웨어 — 제어 코어(`core/`, C++), 생성 헤더(`gen/`), 걸음 정책(`data/`), 보드 스케치(`opencr/` — OpenCR, `ble_bridge/` — XIAO ESP32S3) |
| [`sim/`](sim/README.md) | 시뮬레이션(MuJoCo) — 생성 모델(`mjcf/`), 서보 모델·게이트(`stage3/`), 자기 충돌 감시(`collision/`), 보행 연구·강화학습(`walk/`), 펌웨어 SIL(`sil/`), 디지털 트윈(`twin/`) |
| [`protocol/`](protocol/README.md) | 폰 ↔ 보드 BLE 프로토콜(`ble.yaml`)과 몸짓 목록(`gestures.yaml`) — 펌웨어 헤더와 앱 상수가 여기서 나온다 |
| [`app/`](app/README.md) | 안드로이드 앱 쪽 생성 상수(`gen/BleProtocol.kt`). 앱 본체는 아직 없다(단계 6) |
| [`bench/`](bench/README.md) | 실물 시험 도구 — 서보 설정, 벤치 시험(발열·속도·백래시), PC에서 폰 대신 명령 보내기(`phone_tool`) |
| [`web/`](web) | 페이지 원본 — 조립·설계도, 보행 결과 보고서, 몸짓·트윈 보고서(만드는 코드는 `cad.blueprint` · `sim.walk.result_page` · `sim.twin.page`) |

## 자주 쓰는 명령

저장소 맨 위에서 `source env.sh` 뒤에 돌린다.

```bash
python -m sim.sil.gen && python -m sim.sil.build    # 펌웨어 생성 헤더 + PC 빌드(out/sil/libfw.so)
python -m bench.phone_tool --sil stand wait:5 walk:0.2 wait:5 stop    # 펌웨어를 물린 시뮬에 폰 명령 보내기
python -m sim.sil.eval robust                       # 무작위 1,000회를 펌웨어로
bash software/firmware/build_sketches.sh            # 두 보드 스케치 컴파일(도구가 있을 때)
python -m sim.sil.gestures --quick                  # 몸짓 여섯을 펌웨어로(감시·토크·균형)
python -m sim.twin.twin demo                        # 디지털 트윈 대본 → out/twin/demo.mp4
python -m sim.twin.server                           # 실시간 트윈 — python -m bench.phone_tool --tcp 127.0.0.1:47600 stand wait:5 gesture:wave:1
```

강화학습 환경(`.venv-rl`)과 스케치 컴파일 도구(`vendor/tools/arduino`)는 필요할 때 따로 만든다 — [CLAUDE.md](../CLAUDE.md), [firmware/README.md](firmware/README.md).
