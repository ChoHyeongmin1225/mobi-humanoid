#!/bin/bash
# 얼려 둔 코드 사본에서 평가 한 벌(sim.walk.w2 all)을 돌린다 — 저장소의 코드·params를 고치는 동안에도 평가는 같은 코드로 끝까지 간다
# (저장소 CLAUDE.md '긴 실행이 도는 동안에는 params/robot.yaml과 sim/ 코드를 고치지 않는다'를 지키는 방법).
# 사본은 out/rl/_code/<이름>(hardware/cad·assembly, params, software/sim·firmware)에 만들고, 사본마다 out/sim(판정 모델 파일)을 따로 둔다 — 저장소나 다른 사본이
# 같은 이름의 판정 모델 파일을 다르게 쓰는 일을 막는다(판정 모델 파일은 robot.yaml 시각이 더 새로우면 다시 만들어진다). out/rl·out/reports는 저장소 것을 이어 쓴다.
#   bash software/sim/walk/frozen_eval.sh <사본 이름> <꼬리 머리> <일꾼 수> <묶음 이름>=<정규식> ...
#   예: bash software/sim/walk/frozen_eval.sh sole_eval _sole 10 'B5_solea_R3=re:^B5_solea_R3_s[0-9]+$'
#       → out/reports/walk_w2_{sweep,robust,push,stand,turn,bumps,summary}_sole_B5_solea_R3.json
# 이미 있는 사본은 그대로 쓴다(코드를 새로 얼리려면 다른 이름을 준다). 옛 설계로 평가할 것은 그 설계 때 만든 사본에서 돌린다.
set -u
SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
NAME="$1"; PRE="$2"; JOBS="$3"; shift 3
DST=$SRC/out/rl/_code/$NAME
if [ ! -d "$DST" ]; then
  mkdir -p "$DST/hardware" "$DST/software" "$DST/out/sim" && cp -r "$SRC/params" "$DST/" && cp -r "$SRC/hardware/cad" "$SRC/hardware/assembly" "$DST/hardware/" && cp -r "$SRC/software/sim" "$SRC/software/firmware" "$DST/software/" \
    && ln -s "$SRC/out/rl" "$DST/out/rl" && ln -s "$SRC/out/reports" "$DST/out/reports" \
    && date "+%m-%d %H:%M 코드 사본 만듦 $DST ($(cd "$SRC" && git rev-parse --short HEAD), 커밋 안 한 파일 $(cd "$SRC" && git status --short | grep -vc '^??'))"
fi
cd "$DST" && source "$SRC/env.sh" >/dev/null 2>&1 && export PYTHONPATH="$DST/hardware:$DST/software:$DST"
python -m sim.sil.build >/dev/null 2>&1 || true     # 펌웨어 코어(자기 충돌 감시를 물린 평가 WALK_MONITOR=1이 쓴다)를 일꾼들보다 먼저 빌드해 둔다
for item in "$@"; do
  g="${item%%=*}"; m="${item#*=}"
  if [ -f "out/reports/walk_w2_summary${PRE}_${g}.json" ]; then date "+%m-%d %H:%M 이미 평가함 $g"; continue; fi
  date "+%m-%d %H:%M 평가 시작 $g (일꾼 $JOBS)"
  python -m sim.walk.w2 all --match "$m" --tag "${PRE}_${g}" --jobs "$JOBS" > "out/reports/walk_eval${PRE}_${g}.log" 2>&1 || { date "+%m-%d %H:%M 평가 실패 $g"; tail -5 "out/reports/walk_eval${PRE}_${g}.log"; continue; }
  grep "평가 한 벌" "out/reports/walk_eval${PRE}_${g}.log" | tail -1
done
date "+%m-%d %H:%M 끝"
