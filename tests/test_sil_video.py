"""단계 4-1 영상 도구(sim/sil/video.py)의 작은 부분 — 장면 자체는 느려 여기서 돌리지 않는다(python -m sim.sil.video)."""
from __future__ import annotations

import numpy as np

from sim.sil import video
from sim.sil.harness import Sil, SimPlant


class _Sim:
    class d:
        time = 0.0
        qpos = np.zeros(27)


def test_taps_are_off_by_default():
    """영상용 탭은 걸지 않으면 없다 — 평가·시험의 결과를 바꾸지 않는다."""
    assert SimPlant.tap is None and Sil.cycle_tap is None


def test_rec_cut_keeps_last_note_and_rebases_time():
    rec = video.Rec()
    for k in range(0, 3001, 10):                                # 3초, 1 ms 물리 걸음을 10 ms씩 건너뛰어 흉내
        _Sim.d.time = k / 1000.0
        rec.step(_Sim)
        if k == 500:
            rec.note("서 있다")
        if k == 2000:
            rec.note("걷기")
    rows, notes = rec.cut(1.0)
    assert rows[0][0] == 0.0 and abs(rows[-1][0] - 2.0) < 0.04 and len(rows) in (60, 61)       # 30장/초
    assert notes[0] == (0.0, "서 있다") and notes[1][1] == "걷기" and abs(notes[1][0] - 1.0) < 1e-6
    fast, _ = rec.cut(1.0, speed=2)
    assert len(fast) == (len(rows) + 1) // 2


def test_scene_list_matches_pages():
    """페이지 원본이 쓰는 영상 이름이 장면 목록에 있다."""
    import re
    from cad import ROOT
    used = set(re.findall(r"\{\{clip:S41_([a-z_]+)", (ROOT / "software/web/walk_result/index.html").read_text(encoding="utf-8")))
    assert used and used <= set(video.SCENES), used - set(video.SCENES)
