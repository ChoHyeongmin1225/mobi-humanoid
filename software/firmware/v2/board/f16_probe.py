"""크기 · 시간 시험판(저장소 밖 out/에만 만든다): 걷기 정책의 가중치를 반정밀도(__fp16)로 둔 스케치 사본.

까닭: 보드 패키지 arduino:zephyr의 UNO Q 스케치 칸은 768 KB인데, 단정밀도 가중치만 791 KB라 지금 코어로는 들어가지 않는다
(board/README.md '크기'). 이 사본은 코어를 고치지 않고 out/arduino/v2_probe_f16/mcu에 스케치 · 코어 · 생성 헤더를 복사한 뒤
두 곳만 바꾼다: gen/policy_data.h의 가중치 넷(POL_W0~W3)의 형을 __fp16으로, core/policy.cpp의 dense()를 형 인자를 받게.
나머지(편향 · 정규화 · 계산)는 단정밀도 그대로다. 이것으로 크기가 들어가는지, 실물에서 한 걸음이 몇 ms인지 미리 볼 수 있다.

    python software/firmware/v2/board/f16_probe.py        # → out/arduino/v2_probe_f16/mcu(스케치 폴더) — build.sh --f16-probe가 부른다
"""
from __future__ import annotations

import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
V2 = ROOT / "software/firmware/v2"
OUT = ROOT / "out/arduino/v2_probe_f16/mcu"


def make(out: Path = OUT) -> Path:
    (out / "src").mkdir(parents=True, exist_ok=True)     # 있으면 덮어쓴다(지우지 않는다)
    for f in (V2 / "board/mcu").iterdir():
        if f.is_file():
            shutil.copy2(f, out / f.name)
    for d in ("core", "gen"):
        shutil.copytree(V2 / d, out / "src" / d, dirs_exist_ok=True)
    pd = out / "src/gen/policy_data.h"
    text = pd.read_text(encoding="utf-8")
    for k in range(4):
        old = f"static const float POL_W{k}["
        assert text.count(old) == 1, old
        text = text.replace(old, f"static const __fp16 POL_W{k}[")
    pd.write_text(text, encoding="utf-8")
    pc = out / "src/core/policy.cpp"
    text = pc.read_text(encoding="utf-8")
    for old, new in (("static void dense(const float* W,", "template <typename T>\nstatic void dense(const T* W,"),
                     ("const float* w = W + (size_t)i * n_in;", "const T* w = W + (size_t)i * n_in;")):
        assert text.count(old) == 1, old
        text = text.replace(old, new)
    pc.write_text(text, encoding="utf-8")
    return out


if __name__ == "__main__":
    print(make(Path(sys.argv[1]) if len(sys.argv) > 1 else OUT))
