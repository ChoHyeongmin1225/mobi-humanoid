"""실시간 디지털 트윈 — 앱이나 PC 시험 도구가 붙어 시뮬 로봇을 움직인다(SPEC 11장 4-3: '앱(또는 PC 시험 도구) 명령으로 디지털 트윈이 움직인다').

    python -m sim.twin.server                         # 127.0.0.1의 세 포트를 연다(아래). Ctrl-C로 끝낸다
    python -m bench.phone_tool --tcp 127.0.0.1:47600 stand wait:5 gesture:wave:1 wait:6 walk:0.2 wait:5 stop wait:3
    printf '%s\\n' '{"do": {"say": "안녕", "gesture": {"name": "wave", "side": "right"}}}' | nc 127.0.0.1 47601

| 포트(기본) | 무엇 | 누가 쓰나 |
| 47600 프레임 | XIAO ↔ OpenCR UART와 같은 바이트([AA][55][길이][프레임][CRC]) — 실물 OpenCR의 USB 시리얼에 흐르는 것과 같다 | PC 시험 도구(bench.phone_tool --tcp), 단계 6 앱(BLE 쓰기 대신 이 소켓에 같은 프레임) |
| 47601 행동 JSON | 줄마다 JSON 하나: {"do": {…정의서 v0 행동…}} 또는 {"mode": "stand"} · {"person": "person:1", "pos": [x, y, z]} 등(sim.twin.twin 대본의 한 줄에서 t만 뺀 것) | 서버(SWM) 흉내 — 트윈 안의 폰 앱 흉내가 얼굴과 프레임으로 바꾼다 |
| 47602 보기 | 브라우저로 http://127.0.0.1:47602 — 지금 장면(얼굴 포함)과 상태 | 사람 |

프레임 포트에 누가 붙어 있는 동안에는 트윈 안의 폰 앱 흉내가 하트비트·명령을 보내지 않는다(폰은 하나). 보드가 보낸 STATE·EVENT는 붙은 쪽에 그대로 간다.
시뮬은 실제 시간에 맞춰 흐른다(--speed로 바꾼다). 다른 PC에서 보려면 ssh -L로 포트를 넘긴다(기본은 이 PC 안에서만 열린다).
"""
from __future__ import annotations

import argparse
import json
import selectors
import socket
import sys
import time

FRAME_PORT, JSON_PORT, VIEW_PORT = 47600, 47601, 47602
PAGE = (b"<!doctype html><meta charset=utf-8><title>Mobi twin</title><style>body{margin:0;background:#f4f4f2;font:14px system-ui;color:#222}"
        b"main{max-width:680px;margin:0 auto;padding:12px}img{width:100%;border-radius:8px;display:block}pre{white-space:pre-wrap;background:#fff;padding:8px;border-radius:8px}</style>"
        b"<main><img src=/stream><pre id=s></pre></main><script>setInterval(async()=>{try{const r=await fetch('/state');document.getElementById('s').textContent=JSON.stringify(await r.json(),null,1)}catch(e){}},500)</script>")


class Server:
    def __init__(self, host="127.0.0.1", frame_port=FRAME_PORT, json_port=JSON_PORT, view_port=VIEW_PORT, speed=1.0, persons=None, view=True, log=print):
        from sim.sil.harness import Phone
        from sim.twin.twin import Twin
        self.log = log
        self.tw = Twin(persons=persons or {"person:1": [1.2, 0.0, 0.62]})
        self.speed = float(speed)
        self.sel = selectors.DefaultSelector()
        self.listen, self.ports = {}, {}
        for kind, port in (("frame", frame_port), ("json", json_port), ("view", view_port)):
            if port is None or (kind == "view" and not view):
                continue
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind((host, int(port)))
            s.listen(4)
            s.setblocking(False)
            self.sel.register(s, selectors.EVENT_READ, ("listen", kind))
            self.listen[kind], self.ports[kind] = s, s.getsockname()[1]
        self.frame_clients, self.json_clients, self.streams = [], {}, []
        self.closing = []                         # 보낼 것을 다 보내면 닫을 소켓(HTTP 응답)
        self.out = {}                             # 소켓마다 아직 못 보낸 바이트(기다리지 않는 소켓은 한 번에 다 못 보낼 수 있다)
        self.tap = bytearray()                    # 보드가 보낸 바이트(프레임 포트에 붙은 쪽으로 넘길 것)
        phone, tap = self.tw.s.phone, self.tap
        orig = phone._parse

        def parse(t):                             # 트윈 안의 폰이 읽어 가기 전에 한 벌 떠 둔다
            if phone.board.link_out:
                self._scan(bytes(phone.board.link_out))
                tap.extend(phone.board.link_out)
            orig(t)
        phone._parse = parse
        self._scanbuf = bytearray()
        self._info = b""                          # 보드가 마지막으로 보낸 INFO 프레임 — BLE 브리지가 info 특성 값으로 들고 있다가 읽으면 주는 것처럼, 새로 붙은 쪽에 먼저 보낸다
        self._ext_seq = 0
        self.view = None
        self._want_view = bool(view)
        self._next_jpeg = 0.0
        self._jpeg = b""

    def _scan(self, data: bytes):
        """보드가 보낸 바이트에서 INFO 프레임을 찾아 둔다."""
        from sim.sil.harness import MSG
        b = self._scanbuf
        b += data
        while True:
            i = b.find(b"\xaa\x55")
            if i < 0:
                del b[:max(0, len(b) - 1)]
                return
            if len(b) < i + 3:
                return
            n = b[i + 2]
            if len(b) < i + 5 + n:
                return
            if n >= 4 and b[i + 4] == MSG["INFO"]:
                self._info = bytes(b[i:i + 5 + n])
            del b[:i + 5 + n]

    # ---- 연결
    def _accept(self, lsock, kind):
        c, addr = lsock.accept()
        c.setblocking(False)
        if kind == "frame":
            self.frame_clients.append(c)
            self.tw.s.phone.alive = False          # 폰은 하나: 밖에서 붙은 쪽이 폰이다
            self.tw.app.queue.clear()
            self.tw.app.gaze = self.tw.app.move = None
            self.tap.clear()
            if self._info:
                self.tap.extend(self._info)
            self.log(f"프레임 포트에 붙음: {addr}")
        elif kind == "json":
            self.json_clients[c] = bytearray()
        self.sel.register(c, selectors.EVENT_READ, ("client", kind))

    def _send(self, c, kind, data: bytes) -> bool:
        """보낼 것을 줄에 세우고 보낼 수 있는 만큼 보낸다. 받는 쪽이 너무 밀리면(2 MB) 끊는다. → 줄이 비었는가"""
        buf = self.out.setdefault(c, bytearray())
        buf += data
        try:
            n = c.send(bytes(buf))
            del buf[:n]
        except (BlockingIOError, InterruptedError):
            pass
        except OSError:
            self._drop(c, kind)
            return False
        if len(buf) > 2_000_000:
            self._drop(c, kind)
            return False
        return not buf

    def _drop(self, c, kind):
        try:
            self.sel.unregister(c)
        except Exception:
            pass
        c.close()
        self.out.pop(c, None)
        if kind == "frame" and c in self.frame_clients:
            self.frame_clients.remove(c)
            if not self.frame_clients:
                self.tw.s.phone.alive = True       # 다시 트윈 안의 폰 앱 흉내가 맡는다 — 보드는 오래된 seq를 버리므로 붙어 있던 쪽의 번호 다음부터 쓴다
                self.tw.s.phone.seq = max(self.tw.s.phone.seq, self._ext_seq)
                self.log("프레임 포트가 비었다 — 트윈 안의 폰이 다시 맡는다")
        self.json_clients.pop(c, None)
        if c in self.streams:
            self.streams.remove(c)

    def _read(self, c, kind):
        try:
            data = c.recv(65536)
        except (BlockingIOError, InterruptedError):
            return
        except OSError:
            data = b""
        if not data:
            self._drop(c, kind)
            return
        if kind == "frame":
            self.tw.s.board.link_in += data
            i = data.rfind(b"\xaa\x55")
            if i >= 0 and len(data) >= i + 7:      # 붙은 쪽이 마지막으로 쓴 seq(떨어진 뒤 트윈 안의 폰이 그 다음 번호부터 이어 쓴다)
                self._ext_seq = data[i + 5] | (data[i + 6] << 8)
        elif kind == "json":
            buf = self.json_clients[c]
            buf += data
            while b"\n" in buf:
                line, _, rest = bytes(buf).partition(b"\n")
                buf[:] = rest
                if line.strip():
                    self._json_line(c, line)
        elif kind == "view":
            self._http(c, data)

    def _json_line(self, c, line: bytes):
        try:
            row = json.loads(line.decode("utf-8"))
            if not isinstance(row, dict):
                raise ValueError("줄마다 JSON 사전 하나")
            if not ({"do", "mode", "person", "note", "stop", "button", "push"} & set(row)):
                row = {"do": row}                  # 행동 JSON을 그대로 보낸 것으로 본다
            self.tw.apply(row)
            reply = {"ok": True, "t": round(self.tw.t, 2)}
        except Exception as e:
            reply = {"ok": False, "error": str(e)[:200]}
        self._send(c, "json", (json.dumps(reply, ensure_ascii=False) + "\n").encode("utf-8"))

    def state(self) -> dict:
        x = self.tw.s.state()
        st = self.tw.s.phone.states[-1] if self.tw.s.phone.states else {}
        f = self.tw.app.face
        return {"t": round(self.tw.t, 2), "act": x["act"], "mode": st.get("mode"), "flags": st.get("flags"), "gesture": x["gesture"], "battery_v": round(x["battery_v"], 2),
                "neck": [st.get("neck_pan"), st.get("neck_tilt")], "tilt_deg": [round(st.get("roll", 0.0), 1), round(st.get("pitch", 0.0), 1)], "mon_blocked": x["mon_blocked"],
                "face": {"emotion": f.emotion, "eye": [round(f.eye[0], 2), round(f.eye[1], 2)], "talking": f.talking}, "frame_clients": len(self.frame_clients),
                "events": self.tw.s.phone.event_names()[-6:], "sent": [x_ for _t, x_ in self.tw.app.log[-4:]]}

    def _http(self, c, data: bytes):
        path = data.split(b" ", 2)[1] if data.startswith(b"GET ") and data.count(b" ") >= 2 else b"/"
        if path.startswith(b"/stream"):
            if self._send(c, "view", b"HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=f\r\nCache-Control: no-store\r\n\r\n") or c in self.out:
                self.streams.append(c)
            return
        body, ctype = (json.dumps(self.state(), ensure_ascii=False).encode("utf-8"), b"application/json") if path.startswith(b"/state") else (PAGE, b"text/html; charset=utf-8")
        head = b"HTTP/1.1 200 OK\r\nContent-Type: " + ctype + b"\r\nContent-Length: " + str(len(body)).encode() + b"\r\nConnection: close\r\n\r\n"
        if self._send(c, "view", head + body):
            self._drop(c, "view")
        elif c in self.out:
            self.closing.append(c)                # 다 보낸 뒤에 닫는다

    # ---- 돌리기
    def pump(self):
        """소켓 일 한 바퀴(기다리지 않는다)."""
        for key, _ev in self.sel.select(timeout=0):
            what, kind = key.data
            if what == "listen":
                self._accept(key.fileobj, kind)
            else:
                self._read(key.fileobj, kind)
        for c in [c_ for c_, b in list(self.out.items()) if b]:          # 밀린 것부터
            self._send(c, "frame" if c in self.frame_clients else "json" if c in self.json_clients else "view", b"")
        for c in list(self.closing):
            if c not in self.out or not self.out[c]:
                self.closing.remove(c)
                self._drop(c, "view")
        if self.tap:
            data = bytes(self.tap)
            self.tap.clear()
            for c in list(self.frame_clients):
                self._send(c, "frame", data)
        if self.streams and time.monotonic() >= self._next_jpeg:
            self._next_jpeg = time.monotonic() + 1.0 / 15.0
            if self.view is None and self._want_view:
                from sim.twin.render import LiveView
                self.view = LiveView()
            if self.view is not None:
                jpg = self.view.jpeg(self.tw.s.sim.d.qpos, self.tw.app.face, self.tw.app.persons)
                part = b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n"
                for c in list(self.streams):
                    if not self.out.get(c):       # 앞 그림을 아직 못 보낸 쪽에는 이번 그림을 건너뛴다
                        self._send(c, "view", part)

    def serve(self, seconds=None):
        """실제 시간에 맞춰 시뮬을 굴리며 소켓을 돈다. seconds가 지나면 끝낸다(없으면 Ctrl-C까지)."""
        t0 = time.monotonic()
        sim0 = self.tw.t
        try:
            while seconds is None or time.monotonic() - t0 < seconds:
                want = sim0 + (time.monotonic() - t0) * self.speed
                behind = want - self.tw.t
                if behind > 0.5:                   # 밀렸다 — 따라잡으려 들지 않고 시계를 다시 맞춘다
                    t0, sim0 = time.monotonic(), self.tw.t
                elif behind > 0:
                    self.tw.run(min(0.02, behind))
                else:
                    time.sleep(0.002)
                self.pump()
        except KeyboardInterrupt:
            pass
        finally:
            self.close()

    def close(self):
        for c in list(self.frame_clients) + list(self.json_clients) + list(self.streams) + list(self.listen.values()):
            try:
                self.sel.unregister(c)
            except Exception:
                pass
            c.close()


def main(argv=None):
    ap = argparse.ArgumentParser(description="실시간 디지털 트윈")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--frame-port", type=int, default=FRAME_PORT)
    ap.add_argument("--json-port", type=int, default=JSON_PORT)
    ap.add_argument("--view-port", type=int, default=VIEW_PORT)
    ap.add_argument("--no-view", action="store_true")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--seconds", type=float)
    a = ap.parse_args(argv)
    sv = Server(a.host, a.frame_port, a.json_port, a.view_port, a.speed, view=not a.no_view)
    print(json.dumps({"ready": True, "ports": sv.ports}), flush=True)
    sv.serve(a.seconds)
    return 0


if __name__ == "__main__":
    sys.exit(main())
