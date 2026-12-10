#!/usr/bin/env bash
# Mobi v2 마이크로컨트롤러 스케치(board/mcu)를 arduino-cli로 컴파일한다 — 올리기는 --upload(보드가 USB로 붙어 있을 때).
#   bash software/firmware/v2/board/build.sh [--dev] [--f16-probe] [--upload PORT]
#     --dev        개발 빌드(-DFW_DEV): 주기마다 '서보 읽기 → 목표 쓰기' 시간을 재고, 기울기 영점 RPC를 연다
#     --f16-probe  가중치를 반정밀도로 둔 시험 사본(f16_probe.py → out/arduino/v2_probe_f16/mcu)을 컴파일한다 — 지금 코어(단정밀도 791 KB)는
#                  스케치 칸 768 KB에 들어가지 않는다(board/README.md '크기'). 시험 사본은 저장소의 코어를 고치지 않는다
#     --upload P   컴파일한 뒤 P(예: /dev/ttyACM0)로 올린다(보드 패키지의 remoteocd — 리눅스 쪽을 거쳐 SWD로 쓴다)
# 코어는 복사하지 않는다: board/mcu/src/core · src/gen은 software/firmware/v2/core · gen으로 가는 링크다(v1 opencr 스케치와 같은 방식).
# 링크가 없으면(압축 파일로 옮긴 경우 등) 이 스크립트가 다시 만든다.
# 도구(저장소 밖, git에 넣지 않는다): vendor/tools/arduino — arduino-cli + 보드 패키지 arduino:zephyr(1.1.0으로 확인) + 라이브러리 Arduino_RouterBridge.
# 처음 받는 법은 board/README.md. 결과는 out/arduino/v2_mcu[_dev]/(빌드)와 out/arduino/v2_mcu[_dev].log.
set -eu
ROOT="$(cd "$(dirname "$0")/../../../.." && pwd)"
A="$ROOT/vendor/tools/arduino"
export ARDUINO_DIRECTORIES_DATA="$A/data" ARDUINO_DIRECTORIES_DOWNLOADS="$A/downloads" ARDUINO_DIRECTORIES_USER="$A/user"
CLI="$A/cli/arduino-cli"
FQBN="arduino:zephyr:unoq"
SK="$ROOT/software/firmware/v2/board/mcu"
dev=0; port=""; probe=0
while [ $# -gt 0 ]; do
  case "$1" in
    --dev) dev=1 ;;
    --f16-probe) probe=1 ;;
    --upload) port="$2"; shift ;;
    *) echo "모르는 인자: $1"; exit 2 ;;
  esac
  shift
done
[ -x "$CLI" ] || { echo "arduino-cli가 없다: $CLI (board/README.md의 '컴파일 도구 받기')"; exit 2; }
for d in core gen; do
  if [ ! -e "$SK/src/$d" ]; then mkdir -p "$SK/src"; ln -s "../../../$d" "$SK/src/$d"; echo "링크를 다시 만들었다: src/$d"; fi
done
name=v2_mcu; defs=""
if [ $dev = 1 ]; then name=v2_mcu_dev; defs="-DFW_DEV"; fi
if [ $probe = 1 ]; then
  SK="$(python3 "$ROOT/software/firmware/v2/board/f16_probe.py")"
  name="${name/v2_mcu/v2_probe_f16}"; defs="$defs -mfp16-format=ieee"
fi
flags=()
if [ -n "$defs" ]; then
  flags=(--build-property "compiler.cpp.extra_flags=$defs" --build-property "compiler.c.extra_flags=$defs")
fi
out="$ROOT/out/arduino/$name"; log="$ROOT/out/arduino/$name.log"
mkdir -p "$out"
if "$CLI" compile --fqbn "$FQBN" --build-path "$out" --warnings all "${flags[@]}" "$SK" > "$log" 2>&1; then
  echo "[$name] 컴파일 됨 ($FQBN)"
  sed 's/\x1b\[[0-9;]*m//g' "$log" | grep -a -i "^Sketch uses\|^Global variables\|bytes\|exceed" | head -6
else
  echo "[$name] 컴파일 실패 — $log"
  sed 's/\x1b\[[0-9;]*m//g' "$log" | grep -a -n -i "error\|exceed\|overflow\|too big\|region" | head -20
  exit 1
fi
if [ -n "$port" ]; then
  "$CLI" upload --fqbn "$FQBN" --input-dir "$out" -p "$port" "$SK"
fi
