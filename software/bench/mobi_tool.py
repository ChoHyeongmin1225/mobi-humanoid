"""Mobi v2 PC 명령 도구 — 보드의 명령 콘솔(software/firmware/v2/board/linux/mobi_console.py)과 같은 명령 · 같은 줄을 PC에서.

    python -m bench.mobi_tool --sil stand wait:5 walk:0.1 wait:4 stop wait:2 off      # 시뮬로 첫 전원 차례를 연습(하드웨어 없이)
    python -m bench.mobi_tool --sil --power-at 3 stand wait:3 stand wait:5 off        # 서보 전원이 3초 뒤에 들어온다(USB-C로 보드를 먼저 켠 순서) — 첫 stand는 거절된다
    python -m bench.mobi_tool --sil --gif out/v2/mobi_tool.gif stand wait:5 walk:0.1 wait:4 stop wait:2 off   # 움짤로도
    python -m bench.mobi_tool --sil                                                     # 대화(명령을 치고 Enter — 시뮬은 벽시계에 맞춰 간다)
    python -m bench.mobi_tool --ble [Mobi-XXXX | 주소] stand wait:5 walk:0.1 wait:3 off  # PC 블루투스로 폰 대신(bleak 필요 — 실물로 해 본 적 없음)

길 셋(명령 말과 찍는 줄은 하나 — mobi_console.Session):
- 보드(첫 시험의 주된 길): 보드에서 `python3 mobi_console.py …` — 이 도구가 아니다(board/README.md).
- --sil: 펌웨어 코어 전체 + 가짜 서보 버스 + CPU 물리(sim.v2.fw.harness.Sil). 시간은 흉내 낸 시간이다. 켤 때 몸통을 붙든 채로 두고,
  정책이 맡으면(서기 자세에 닿은 뒤) 손을 놓는다(설명서 6장 18 · 19번과 같게). 쓰러진 뒤 다시 세우는 것은 흉내 내지 않는다.
- --ble: 폰이 하는 일(GATT — ble.yaml)을 bleak로. 얇은 층(BleLink)이고 가짜 손님으로만 시험했다. 보드의 다리는 처음 본딩한 기기만 받는다 —
  PC가 먼저 본딩하면 폰은 `bridge.py --unbond` 뒤에야 붙는다.
"""
from __future__ import annotations

import argparse
import asyncio
import queue
import re
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BOARD_LINUX = ROOT / "software" / "firmware" / "v2" / "board" / "linux"
if str(BOARD_LINUX) not in sys.path:
    sys.path.insert(0, str(BOARD_LINUX))

import mobi_console as MC  # noqa: E402
import mobi_proto as P  # noqa: E402


# ---------------------------------------------------------------- 시뮬 길
class SilLink:
    """sim.v2.fw.harness.Sil을 코어와의 길로: Sil이 부르는 tick · feed · out(가짜 폰 자리)을 이 객체가 맡는다."""

    def __init__(self, sil=None, log=print, power_at: float | None = None, pace: bool = False, record: bool = False, **sil_kw):
        from sim.v2.fw.harness import Sil
        if power_at is not None:
            sil_kw.setdefault("unpowered", "all")
        self.s = sil or Sil(**sil_kw)
        self.log = log
        self.power_at = power_at
        self.pace = pace
        self.record = record
        self.unwrap = P.Unwrap()
        self.session = None
        self.out = bytearray()
        self.frames, self.labels = [], []
        self.label = ""
        self.wall0 = time.monotonic()
        self.s.phone = self
        self.s.on_cycle = self._cycle

    # Sil이 부르는 것(가짜 폰 자리)
    def tick(self, t: float):
        if self.session is not None:
            self.session.tick(t)

    def feed(self, data: bytes, t: float):
        for fr in self.unwrap.feed(data):
            if self.session is not None:
                self.session.on_frame(fr, t)

    def _stamp(self) -> str:
        return self.session.stamp(self.s.t) if self.session is not None else f"[{self.s.t:7.2f}]"

    def _cycle(self, s):
        if self.power_at is not None and s.t >= self.power_at:
            s.power(True)
            self.log(f"{self._stamp()} [시뮬] 서보 전원을 넣는다(스위치)")
            self.power_at = None
        d = s.dev()
        if s.held is not None and d["act"] == "POLICY":
            s.release()
            self.log(f"{self._stamp()} [시뮬] 정책이 맡았다 — 붙든 손을 놓는다")
        if self.record:
            self.frames.append(s.plant.d.qpos.copy())
            self.labels.append(f"{self.label}   [{d['mode']}{', held' if s.held is not None else ''}]".strip())

    # 길
    def now(self) -> float:
        return self.s.t

    def send_frame(self, fr: bytes):
        self.out += P.wrap(fr)

    def spin(self, session, seconds: float):
        self.session = session
        if not self.pace:
            self.s.run(seconds)
            return
        t_end = self.s.t + seconds
        while self.s.t < t_end - 1e-9:                     # 대화: 벽시계보다 앞서지 않게
            self.s.run(min(0.05, t_end - self.s.t))
            ahead = self.s.t - (time.monotonic() - self.wall0)
            if ahead > 0:
                time.sleep(ahead)

    def close(self):
        pass

    def gif(self, path, size=(380, 470), fps: float = 12.5):
        """찍어 둔 자세로 움짤(sim.v2.demo의 그림 — 실제 CAD 모양). 글자는 영어(그림 글꼴에 한글이 없다)."""
        import numpy as np

        from sim.v2 import demo
        R = {"frames": np.array(self.frames), "labels": self.labels, "hz": float(self.s.spec["policy_hz"]), "body": self.s.spec["body"],
             "spec": self.s.spec}
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        return demo.render(R, Path(path), size=size, fps=fps)


# ---------------------------------------------------------------- PC 블루투스 길(폰 대신) — 실물로 해 본 적 없다
class BleLink:
    """폰 앱이 할 일(ble.yaml GATT)을 PC에서: cmd 특성에 프레임을 쓰고(Write Without Response), state(Notify) · event(Indicate)를 받고, info를 읽는다.
    bleak(asyncio)를 뒤 스레드의 고리에서 돌리는 얇은 층이다. client_factory · scanner를 주면 그것을 쓴다(시험의 가짜 손님).
    **실물로 해 본 적 없다** — 이 PC에 bleak가 없고 로봇도 없다. 특성 값은 틀 없는 프레임 [ver][type][seq][payload](bridge.py와 같다)."""

    ADDRESS = re.compile(r"^([0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}$")

    def __init__(self, target: str | None = None, client_factory=None, scanner=None, timeout: float = 10.0, pair: bool = False, log=print):
        self.target, self.factory, self.scanner = target, client_factory, scanner
        self.timeout, self.pair, self.log = timeout, pair, log
        self.q = queue.Queue()
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self.loop.run_forever, daemon=True)
        self.client = None

    def _run(self, coro, timeout=None):
        return asyncio.run_coroutine_threadsafe(coro, self.loop).result(timeout or self.timeout + 5.0)

    def _on_value(self, _sender, data):
        self.q.put(bytes(data))

    async def _connect(self):
        if self.factory is None:
            try:
                import bleak
            except ImportError:
                raise MC.LinkError("bleak가 없다 — PC 블루투스 길은 `pip install bleak`(이 저장소의 환경에는 넣지 않았다)") from None
            self.factory, self.scanner = bleak.BleakClient, self.scanner or bleak.BleakScanner
        dev = self.target
        if dev is None or not self.ADDRESS.match(dev):
            want = dev or P.GATT["name_prefix"] + "-"
            dev = await self.scanner.find_device_by_filter(
                lambda d, ad: (d.name or getattr(ad, "local_name", None) or "").startswith(want), timeout=self.timeout)
            if dev is None:
                raise MC.LinkError(f"'{want}'로 시작하는 기기를 찾지 못했다(보드의 bridge.py가 광고하는가)")
        self.client = c = self.factory(dev)
        await c.connect()
        if self.pair:
            await c.pair()
        await c.start_notify(P.GATT["state"], self._on_value)
        await c.start_notify(P.GATT["event"], self._on_value)
        info = await c.read_gatt_char(P.GATT["info"])
        if info:
            self.q.put(bytes(info))

    def open(self):
        self.thread.start()
        self._run(self._connect())
        self.log(f"블루투스로 이었다: {self.target or P.GATT['name_prefix']}")
        return self

    def now(self) -> float:
        return time.monotonic()

    def send_frame(self, fr: bytes):
        self._run(self.client.write_gatt_char(P.GATT["cmd"], bytes(fr), response=False), timeout=2.0)

    def spin(self, session, seconds: float):
        t_end = self.now() + seconds
        while True:
            session.tick(self.now())
            left = t_end - self.now()
            if left <= 0:
                return
            try:
                fr = self.q.get(timeout=min(0.02, left))
            except queue.Empty:
                continue
            session.on_frame(fr, self.now())

    def close(self):
        try:
            if self.client is not None:
                self._run(self.client.disconnect(), timeout=3.0)
        except Exception:
            pass
        self.loop.call_soon_threadsafe(self.loop.stop)
        self.thread.join(2.0)


# ---------------------------------------------------------------- 실행
def run(argv=None, log=MC.safe_log, stdin=None) -> dict:
    """명령 줄 그대로 돌린다 → {'code', 'session', 'link'}(시험이 본다)."""
    ap = argparse.ArgumentParser(description="Mobi v2 PC 명령 도구(보드 콘솔과 같은 명령 — 시뮬 · PC 블루투스)", epilog=MC.HELP)
    ap.add_argument("words", nargs="*", help="대본(없으면 대화)")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--sil", action="store_true", help="시뮬(펌웨어 코어 + 가짜 서보 버스 + CPU 물리)")
    g.add_argument("--ble", nargs="?", const="", metavar="이름|주소", help="PC 블루투스로 폰 대신(bleak 필요, 실물로 해 본 적 없음)")
    ap.add_argument("--power-at", type=float, help="--sil: 서보 전원을 시뮬을 켠 뒤 이 초에 넣는다(그때까지 서보 없이 — USB-C로 보드만 먼저 켠 순서)")
    ap.add_argument("--volts", type=float, help="--sil: 배터리 전압(V)")
    ap.add_argument("--gif", help="--sil: 움짤로 남긴다(예: out/v2/mobi_tool.gif)")
    ap.add_argument("--pair", action="store_true", help="--ble: 이은 뒤 짝짓기를 청한다")
    a = ap.parse_args(argv)
    try:
        for w in a.words:
            MC.parse(w)
    except MC.CommandError as e:
        log(str(e))
        return {"code": 2, "session": None, "link": None}
    if a.sil:
        kw = {"volts": a.volts} if a.volts else {}
        link = SilLink(log=log, power_at=a.power_at, pace=not a.words, record=bool(a.gif), **kw)
        log("[시뮬] 펌웨어 코어 + 가짜 서보 버스 + CPU 물리 — 몸통을 붙든 채 켠다" + (f", 서보 전원은 {a.power_at:g}초에" if a.power_at is not None else ""))
    else:
        try:
            link = BleLink(a.ble or None, pair=a.pair, log=log).open()
        except MC.LinkError as e:
            log(str(e))
            return {"code": 1, "session": None, "link": None}
    session = MC.Session(link.send_frame, log)
    session.start(link.now())
    if isinstance(link, SilLink):                         # 움짤 글자: 마지막 명령
        send = session.command

        def labelled(name, args):
            if name != "wait":
                link.label = name + ("" if not args else " " + " ".join(f"{x:g}" if isinstance(x, float) else str(x) for x in args))
            return send(name, args)
        session.command = labelled
    code = 0
    try:
        if a.words:
            MC.run_words(session, link, a.words, log)
        else:
            MC.interactive(session, link, stdin, log)
    except KeyboardInterrupt:
        log(f"{session.stamp(link.now())} 멈춘다(Ctrl-C)")
        code = 130
    except MC.LinkError as e:
        log(f"{session.stamp(link.now())} {e}")
        code = 1
    finally:
        MC.finish(session, link, log)
        link.close()
    if a.sil and a.gif and link.frames:
        p = link.gif(a.gif)
        log(f"움짤: {p}")
    return {"code": code, "session": session, "link": link}


def main(argv=None) -> int:
    return run(argv)["code"]


if __name__ == "__main__":
    sys.exit(main())
