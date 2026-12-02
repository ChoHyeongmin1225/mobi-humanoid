"""디지털 트윈 한 벌: 폰 앱 흉내(sim.twin.app) + 보드(펌웨어 코어, sim.sil) + 몸(MuJoCo) — 대본대로 돌리고 프레임(자세·얼굴·사람 자리)을 남긴다.

    python -m sim.twin.twin demo                      # 넣어 둔 대본(만남) → out/twin/demo.mp4
    python -m sim.twin.twin all                       # 넣어 둔 대본 모두(sim/twin/scripts/*.yaml)
    python -m sim.twin.twin script.yaml --out a.mp4   # 대본 파일
    python -m sim.twin.twin --list

대본 = 시각순 목록(YAML·JSON). 줄마다 t(초)와 다음 가운데 하나:
  mode: stand|sit|off              앱이 건 모드
  do: {…행동 JSON…}                서버가 보낸 행동(정의서 v0: say·face·gaze·gesture·move)
  person: person:1, pos: [x, y, z] 사람(얼굴) 자리를 놓는다. to: [x, y, z], seconds: s 면 그 시간에 걸쳐 옮긴다
  note: 글                         영상 아래 띠에 적을 설명
  stop: 0|1 · button: true(주 전원 버튼) · push: [fx, fy, fz], seconds: s(몸통을 민다 N) · end: true
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from cad import ROOT

OUT = ROOT / "out" / "twin"
SCRIPTS = ROOT / "software" / "sim" / "twin" / "scripts"
FPS = 30


class Twin:
    def __init__(self, persons=None, sil=None, latency_s: float = 0.08):
        from sim.sil.harness import Sil
        from sim.twin.app import App
        self.s = sil or Sil()
        self.app = App(self.s.phone, persons, latency_s=latency_s)
        m = self.s.sim.m
        self.phone_geom = m.geom("phone__0").id
        self.root = m.body("base_link").id
        self.frames, self.notes = [], []          # (시각, qpos, 얼굴, {사람: 자리}), (시각, 글)
        self._next_frame = 0.0
        self._moves = []                          # 사람 옮기기: (이름, 시작 시각, 길이, 출발, 도착)
        self._push = None                         # (끝 시각, 힘)
        self.t = 0.0
        prev = self.s.plant.on_step

        def on_step(sim):
            if prev is not None:
                prev(sim)
            self._physics(sim)
        self.s.plant.on_step = on_step

    # ---- 물리 걸음마다
    def _physics(self, sim):
        t = float(sim.d.time) - self.s.plant.t0
        self.t = t
        d = sim.d
        if self._push is not None:
            if t < self._push[0]:
                d.xfrc_applied[self.root, :3] = self._push[1]
            else:
                d.xfrc_applied[self.root, :3] = 0.0
                self._push = None
        for mv in list(self._moves):
            name, t0, T, a, b = mv
            k = min(1.0, (t - t0) / max(T, 1e-6))
            self.app.persons[name] = a + (0.5 - 0.5 * math.cos(math.pi * k)) * (b - a)
            if k >= 1.0:
                self._moves.remove(mv)
        if t + 1e-9 >= self._next_frame:
            self._next_frame += 1.0 / FPS
            self.frames.append((t, d.qpos.copy(), self.app.face, {k: v.copy() for k, v in self.app.persons.items()}))

    def _cycle(self, s):
        d = s.sim.d
        self.app.tick(self.t, d.geom_xpos[self.phone_geom], d.geom_xmat[self.phone_geom].reshape(3, 3))

    # ---- 굴리기
    def run(self, seconds: float, until=None):
        return self.s.run(seconds, on_cycle=self._cycle, until=until)

    def note(self, text: str):
        self.notes.append((self.t, text))

    def do(self, behavior: dict):
        self.app.behave(behavior, self.t)

    def apply(self, row: dict):
        """대본 한 줄."""
        if "note" in row:
            self.note(str(row["note"]))
        if "mode" in row:
            self.app.set_mode(str(row["mode"]), self.t)
        if "person" in row:
            name = str(row["person"])
            if "to" in row:
                a = self.app.persons.get(name, np.asarray(row["to"], float))
                self._moves.append((name, self.t, float(row.get("seconds", 1.0)), np.asarray(a, float).copy(), np.asarray(row["to"], float)))
            else:
                self.app.persons[name] = np.asarray(row["pos"], float)
        if "do" in row:
            self.do(row["do"])
        if "stop" in row:
            lv = int(row["stop"])
            self.app._send(self.t, lambda: self.s.phone.stop(lv), f"STOP {lv}")
        if "button" in row:
            self.s.board.button = bool(row["button"])
        if "push" in row:
            self._push = (self.t + float(row.get("seconds", 0.1)), np.asarray(row["push"], float))

    def play(self, script: list, tail_s: float = 1.0) -> dict:
        """대본을 시각순으로. → {"seconds", "events", "log", "end"}"""
        rows = sorted((dict(r) for r in script), key=lambda r: float(r["t"]))
        for r in rows:
            wait = float(r["t"]) - self.t
            if wait > 0:
                self.run(wait)
            if r.get("end"):
                break
            self.apply(r)
            if r.get("button") is True:                       # 버튼은 0.2초 눌렀다 뗀다
                self.run(0.2)
                self.s.board.button = False
        self.run(tail_s)
        x = self.s.state()
        return {"seconds": round(self.t, 2), "events": self.s.phone.event_names(), "gestures": self.s.phone.gesture_results(), "log": list(self.app.log),
                "act": x["act"], "fell": bool(self.s.sim.fallen()), "mon_blocked": x["mon_blocked"]}


def load_script(name_or_path) -> list:
    import yaml
    p = Path(name_or_path)
    if not p.exists():
        p = SCRIPTS / f"{name_or_path}.yaml"
    data = yaml.safe_load(p.read_text(encoding="utf-8"))
    return data["script"] if isinstance(data, dict) else data


def script_meta(name_or_path) -> dict:
    import yaml
    p = Path(name_or_path)
    if not p.exists():
        p = SCRIPTS / f"{name_or_path}.yaml"
    data = yaml.safe_load(p.read_text(encoding="utf-8"))
    return {k: v for k, v in data.items() if k != "script"} if isinstance(data, dict) else {}


def make(name_or_path, out: Path | None = None, log=print) -> dict:
    """대본 하나를 돌려 영상(mp4)·표지(jpg)·기록(json)을 쓴다."""
    from sim.twin import render
    meta = script_meta(name_or_path)
    tw = Twin(persons=meta.get("persons"))
    res = tw.play(load_script(name_or_path))
    name = Path(name_or_path).stem
    out = out or OUT / f"{name}.mp4"
    out.parent.mkdir(parents=True, exist_ok=True)
    t0 = float(meta.get("cut_from", 0.0))
    frames = [f for f in tw.frames if f[0] >= t0]
    notes = [(max(0.0, t - t0), x) for t, x in tw.notes]
    cmds = [(max(0.0, t - t0), x) for t, x in tw.app.log]
    info = render.render([(t - t0, q, f, p) for t, q, f, p in frames], out, title=str(meta.get("title", name)), notes=notes, cmds=cmds, poster_at=meta.get("poster_at"),
                         slow=int(meta.get("slow", 1)))
    res.update(info, name=name, title=meta.get("title", name), caption=meta.get("caption", ""))
    out.with_suffix(".json").write_text(json.dumps(res, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    log({k: v for k, v in res.items() if k != "log"})
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("script", nargs="?", default="demo")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--jobs", type=int, default=4)
    a = ap.parse_args()
    if a.list:
        for p in sorted(SCRIPTS.glob("*.yaml")):
            print(p.stem, "—", script_meta(p).get("title", ""))
    elif a.script == "all":                                   # 넣어 둔 대본을 모두(대본마다 따로 프로세스 — 펌웨어 한 벌은 프로세스에 하나)
        import subprocess
        import sys
        names = [p.stem for p in sorted(SCRIPTS.glob("*.yaml"))]
        procs = []
        for n in names:
            procs.append((n, subprocess.Popen([sys.executable, "-m", "sim.twin.twin", n], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)))
            if len(procs) >= a.jobs:
                n0, p0 = procs.pop(0)
                print(n0, p0.communicate()[0].strip()[-300:], flush=True)
        for n0, p0 in procs:
            print(n0, p0.communicate()[0].strip()[-300:], flush=True)
    else:
        make(a.script, a.out)
