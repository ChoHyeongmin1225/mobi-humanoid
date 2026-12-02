# protocol

BLE 프로토콜 정의 `ble.yaml`, 제스처 목록 `gestures.yaml`(SPEC 6장). 펌웨어 C 헤더(`software/firmware/gen/proto_gen.h`)와 앱 Kotlin 상수(`software/app/gen/BleProtocol.kt`)를 `python -m sim.sil.gen`이 여기서 만든다. 몸짓의 동작은 `params/robot.yaml` gestures(단계 4-3)에 있다.
