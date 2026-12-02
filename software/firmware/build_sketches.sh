#!/usr/bin/env bash
# 두 스케치(OpenCR, XIAO ESP32S3 BLE 브리지)를 arduino-cli로 컴파일해 본다 — 올리지는 않는다(올리기는 Arduino IDE나 arduino-cli upload, 단계 5).
#   bash software/firmware/build_sketches.sh [opencr|ble_bridge]
# 도구는 저장소 밖 취급(vendor/tools/arduino, git에 넣지 않는다 — 약 10 GB): arduino-cli + 보드 패키지 OpenCR:OpenCR 1.5.3 · esp32:esp32 4.0.0 + 라이브러리 NimBLE-Arduino 2.5.2.
# 처음 받는 법은 software/firmware/README.md. 결과(크기)는 out/arduino/<스케치>.log와 화면에.
set -eu
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
A="$ROOT/vendor/tools/arduino"
export ARDUINO_DIRECTORIES_DATA="$A/data" ARDUINO_DIRECTORIES_DOWNLOADS="$A/downloads" ARDUINO_DIRECTORIES_USER="$A/user"
CLI="$A/cli/arduino-cli"
[ -x "$CLI" ] || { echo "arduino-cli가 없다: $CLI (software/firmware/README.md의 '컴파일 도구 받기')"; exit 2; }
build() {   # 이름, FQBN
  mkdir -p "$ROOT/out/arduino/$1"
  if "$CLI" compile --fqbn "$2" --build-path "$ROOT/out/arduino/$1" --warnings all "$ROOT/software/firmware/$1" > "$ROOT/out/arduino/$1.log" 2>&1; then
    echo "[$1] 컴파일 됨 ($2)"
    grep -a -i "^Sketch uses\|^Global variables\|bytes" "$ROOT/out/arduino/$1.log" | grep -a -v "^\s*$" | sed 's/\x1b\[[0-9;]*m//g' | head -4
  else
    echo "[$1] 컴파일 실패 — out/arduino/$1.log"
    grep -a -n "error" "$ROOT/out/arduino/$1.log" | sed 's/\x1b\[[0-9;]*m//g' | head -20
    return 1
  fi
}
want="${1:-all}"
rc=0
if [ "$want" = all ] || [ "$want" = opencr ]; then build opencr OpenCR:OpenCR:OpenCR || rc=1; fi
if [ "$want" = all ] || [ "$want" = ble_bridge ]; then build ble_bridge esp32:esp32:XIAO_ESP32S3 || rc=1; fi
exit $rc
