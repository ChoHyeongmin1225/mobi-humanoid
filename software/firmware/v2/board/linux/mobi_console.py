#!/usr/bin/env python3
"""Mobi v2 — 명령 콘솔: 폰 없이 보드(UNO Q 리눅스 쪽)의 셸에서 서기 · 걷기 · 끄기를 보내고, 상태를 읽기 쉬운 말로 찍는다.

블루투스 · 폰 앱 없이 BLE 다리(bridge.py)와 같은 길(arduino-router 소켓 → RPC 'mobi_rx' · 'mobi_tx')로 마이크로컨트롤러의 펌웨어 코어와 이야기한다.
같은 폴더의 bridge.py(라우터 손님 · 명령 줄 잠금)와 mobi_proto.py(생성된 규약)만 쓴다 — 저장소 없이 이 세 파일을 보드에 복사해 돈다.

    python3 mobi_console.py                                              # 대화: 명령을 치고 Enter. 빈 줄 = 걷기 멈춤, Ctrl-C · Ctrl-D = 끝
    python3 mobi_console.py stand wait:5 walk:0.1 wait:3 stop wait:2 off  # 대본: 차례로 보내고 끝(마지막이 sit · off면 그 모드가 될 때까지 본다)

명령(v1 bench/phone_tool과 같은 말):
    stand · sit · off                 모드 바꾸기(서기 · 앉기 · 끄기)
    walk[:vx[:vy[:wz]]]               걷기 모드 + 속도(앞 · 옆 m/s, 돌기 rad/s — 빠진 것은 0). 걷는 동안 걷기 명령을 10 Hz로 다시 보낸다
    cmd:vx[:vy[:wz]]                  속도만 바꾼다(모드는 그대로)
    gaze:pan:tilt[:speed]             목(도, °/s — 0이면 기본)
    gesture:이름[:side[:speed]]       몸짓(wave · point · hug · bow · nod · talk) — v2 펌웨어는 아직 받지 않는다('받지 않음'으로 답한다)
    stop                              걷기를 멈추고 선다(속도 0 + STOP)
    wait:초                           기다린다(그동안 상태를 찍는다)
    help · quit                       (대화에서만)
저절로 보내는 것: 살아 있음(HEARTBEAT) 5 Hz, 걷는 동안 걷기 명령 10 Hz. 시작할 때 0.6초는 듣기만 한다(앞서 이어져 있던 것이 끊기게 — 그 뒤 INFO가 오면 '이어짐').
찍는 것: 상태(STATE)를 1초에 한 줄 + 모드나 표시가 바뀔 때 바로(줄 앞 '*'), 사건(EVENT)은 올 때마다 말로. 답하지 않는 서보는 0.3초 동안 모아 한 줄로.
    [  5.75] *걷기 · 배터리 7.40 V · 롤 -0.2° 피치 -0.6° · 목 +0° +1° · 걷는 중 · 연결 · 가장 뜨거운 서보 15번(왼 고관절 요) 35 °C
    [  9.10] 사건: 서보 12번(오른 무릎) 답 없음
끝낼 때(Ctrl-C · 터미널이 닫힘 · Ctrl-D · 대본 끝): 걷기 0 + STOP을 보내고 살아 있음을 멈춘다 → 코어는 0.5초 뒤 '연결 끊김'으로 걷기를 멈추고
선 채로 남는다(힘은 켜진 채 — 힘을 빼려면 off를 먼저 보낸다).
BLE 다리와는 같이 돌지 않는다: 둘 다 명령 줄 잠금(bridge.link_lock)을 잡는다. 다리가 서비스로 돌고 있으면 `sudo systemctl stop mobi-bridge` 뒤에 켠다.
라우터 소켓(/var/run/arduino-router.sock, root:arduino-router 0660)에 권한이 없으면 sudo로 돌린다.
"""
from __future__ import annotations

import argparse
import os
import select
import signal
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import bridge  # noqa: E402  (같은 폴더 — 라우터 손님 · 잠금)
import mobi_proto as P  # noqa: E402  (같은 폴더 — 생성된 규약)

HEARTBEAT_S = 0.2       # 살아 있음 5 Hz(코어는 0.5초 끊기면 걷기를 멈추고 선다)
WALK_S = 0.1            # 걷는 동안 걷기 명령 10 Hz(코어는 0.5초 끊기면 속도 0)
STATE_S = 1.0           # 상태 한 줄 간격
QUIET_S = 0.6           # 시작할 때 듣기만 하는 시간(코어의 살아 있음 끊김 0.5초보다 길게 — 앞 연결의 순번을 잊게)
LINK_WAIT_S = 3.0       # 그 뒤 '이어짐'(INFO)을 기다리는 시간
SETTLE_S = 10.0         # 대본 끝이 sit · off면 그 모드가 될 때까지 보는 시간
GROUP_S = 0.3           # 답하지 않는 서보의 사건을 모으는 시간(마지막 것에서 이만큼 새 것이 없으면 한 줄로)

MODE_KO = {"OFF": "끄기", "SIT": "앉기", "STAND": "서기", "WALK": "걷기"}
FLAG_KO = (("FALLEN", "넘어짐"), ("WALKING", "걷는 중"), ("BATT_LOW", "배터리 낮음"), ("HOT", "서보 뜨거움"), ("SERVO_ERROR", "서보 오류"),
           ("GESTURE", "몸짓 중"), ("PHONE", "연결"))
FALL_KO = {0: "앞으로", 1: "뒤로", 2: "옆으로"}
ERR_KO = {"voltage": "전압", "angle": "각도", "overheat": "과열", "overcurrent": "과전류", "overload": "과부하"}
RESULT_KO = {"DONE": "끝까지 함", "REFUSED": "받지 않음", "ABORTED": "그만둠"}
WORDS = ("stand", "sit", "off", "walk", "cmd", "gaze", "gesture", "stop", "wait")
HELP = ("명령: stand · sit · off · walk[:vx[:vy[:wz]]] · cmd:vx[:vy[:wz]] · gaze:pan:tilt[:speed] · gesture:이름 · stop · wait:초 · help · quit"
        " — 빈 줄 = 걷기 멈춤, Ctrl-C = 끝")


class CommandError(ValueError):
    """명령 낱말이 틀렸다(무엇이 틀렸는지 말로)."""


class LinkError(RuntimeError):
    """코어와 이을 수 없다 · 끊겼다."""


# ---------------------------------------------------------------- 명령 말
def parse(word: str) -> tuple:
    """명령 한 낱말 → (이름, 인자 목록). 숫자는 float, 몸짓 이름은 글자. 틀리면 CommandError."""
    name, *a = word.strip().split(":")
    name = name.lower()
    if name not in WORDS:
        raise CommandError(f"모르는 명령 '{word}' — {HELP}")
    if name == "gesture":
        if not a or not a[0]:
            raise CommandError("gesture:이름[:side[:speed]] — 이름은 " + " · ".join(P.GESTURES))
        if a[0] not in P.GESTURES and not a[0].isdigit():
            raise CommandError(f"모르는 몸짓 '{a[0]}' — " + " · ".join(P.GESTURES))
        try:
            rest = [int(x) for x in a[1:3]]
        except ValueError:
            raise CommandError(f"'{word}': side · speed는 정수") from None
        return name, [a[0]] + rest
    try:
        f = [float(x) for x in a]
    except ValueError:
        raise CommandError(f"'{word}': ':' 뒤는 숫자여야 한다") from None
    lim = {"stand": (0, 0), "sit": (0, 0), "off": (0, 0), "stop": (0, 0), "walk": (0, 3), "cmd": (1, 3), "gaze": (2, 3), "wait": (0, 1)}[name]
    if not lim[0] <= len(f) <= lim[1]:
        need = {"cmd": "cmd:vx[:vy[:wz]]", "gaze": "gaze:pan:tilt[:speed]", "walk": "walk[:vx[:vy[:wz]]]", "wait": "wait:초"}.get(name, name)
        raise CommandError(f"'{word}': 숫자 개수가 맞지 않는다 — {need}")
    if name == "wait" and f and f[0] < 0:
        raise CommandError(f"'{word}': 기다리는 시간은 0 이상")
    return name, f


# ---------------------------------------------------------------- 말로 풀기
def servo_name(sid: int) -> str:
    j = P.SERVOS.get(sid)
    return f"서보 {sid}번({j[1]})" if j else f"서보 {sid}번"


def describe_state(m: dict) -> str:
    """STATE → 한 줄: 모드 · 배터리 · 롤 · 피치 · 목 · 표시 · 가장 뜨거운 서보."""
    mode = P.MODE_NAME.get(m["mode"], str(m["mode"]))
    flags = [ko for k, ko in FLAG_KO if m["flags"] & P.FLAGS[k]]
    batt = f"배터리 {m['batt_mv'] / 1000:.2f} V" if m["batt_mv"] else "배터리 —(아직 못 읽음)"
    s = (f"{MODE_KO.get(mode, mode)} · {batt} · 롤 {m['roll']:+.1f}° 피치 {m['pitch']:+.1f}° · 목 {m['neck_pan']:+.0f}° {m['neck_tilt']:+.0f}° · "
         + (" · ".join(flags) if flags else "표시 없음"))
    if m["max_temp"]:
        s += f" · 가장 뜨거운 {servo_name(m['max_temp_id'])} {m['max_temp']} °C"
    return s


def describe_event(m: dict) -> str:
    """EVENT → 말."""
    name, a = P.EVENT_NAME.get(m["code"]), m["arg"]
    if name == "FALLEN":
        return f"넘어짐({FALL_KO.get(a, a)}) — 모든 서보의 힘을 뺐다. 다시 서려면 off 뒤에 붙들고 stand"
    if name == "BATT_LOW":
        return f"배터리 낮음 {a / 1000:.2f} V"
    if name == "BATT_CUT":
        return f"배터리 바닥 {a / 1000:.2f} V — 앉은 뒤 힘을 뺀다(다시 서지 않는다)"
    if name == "HOT":
        return f"{servo_name(a)} 뜨거움 — 걷기를 멈추고 선다"
    if name == "SERVO_ERROR":
        sid, bits = a & 0xFF, a >> 8
        if bits == 0xFF:
            return f"{servo_name(sid)} 답 없음"
        what = [ERR_KO.get(n, n) for b, n in sorted(P.SERVO_ERR_BITS.items()) if bits & b] or [f"0x{bits:02x}"]
        return f"{servo_name(sid)} 오류: " + " · ".join(what)
    if name == "GESTURE_DONE":
        gid, res = a & 0xFF, P.GESTURE_RESULTS.get(a >> 8, str(a >> 8))
        g = next((k for k, v in P.GESTURES.items() if v == gid), str(gid))
        return f"몸짓 {g}: {RESULT_KO.get(res, res)}"
    if name == "RECONNECTED":
        return "다시 이어짐"
    if name == "PHONE_OUT":
        return "폰 빠짐"
    return f"사건 {name or m['code']} arg {a}"


# ---------------------------------------------------------------- 한 연결의 상태
class Session:
    """명령을 프레임으로 보내고(send_frame — 틀 없는 프레임 [ver][type][seq][payload]), 받은 프레임을 말로 찍는다.
    시계는 부르는 쪽이 준다(tick · on_frame의 now — 보드는 벽시계, 시뮬은 흉내 낸 시간)."""

    def __init__(self, send_frame, log=print):
        self.send_frame, self.log = send_frame, log
        self.seq = 0
        self.walk = None              # 다시 보낼 걷기 명령(vx, vy, wz) — None이면 보내지 않는다
        self.t0 = self.hb_from = None
        self.next_hb = self.next_walk = 0.0
        self.hb_sent = None           # 첫 살아 있음을 보낸 때
        self.state = self.info = None
        self.linked = False
        self.closing = False
        self.want = None              # 마지막으로 보낸 모드
        self.t_print = -1e9
        self.key = None
        self.lost, self.lost_t = [], 0.0
        self.now = 0.0
        self.t_mode = -1e9            # 모드 명령(stand · sit · walk)을 보낸 때 — 바로 뒤의 '답 없음'은 그 명령을 받지 않은 까닭
        self.states, self.events = [], []   # 받은 것(시험 · 기록용): (t, 메시지)

    def start(self, now: float):
        self.t0 = now
        self.hb_from = now + QUIET_S

    def stamp(self, now: float) -> str:
        return f"[{now - self.t0:7.2f}]"

    def send(self, name: str, **values):
        self.seq = (self.seq + 1) & 0xFFFF
        self.send_frame(P.frame(name, self.seq, **values))

    # 시계가 갈 때마다
    def tick(self, now: float):
        self.now = now
        if self.closing:
            return
        if now >= self.hb_from and now >= self.next_hb:
            self.send("HEARTBEAT")
            self.next_hb = now + HEARTBEAT_S
            if self.hb_sent is None:
                self.hb_sent = now
        if self.walk is not None and now >= self.next_walk:
            self.send("WALK", vx=self.walk[0], vy=self.walk[1], wz=self.walk[2])
            self.next_walk = now + WALK_S
        if self.lost and now - self.lost_t >= GROUP_S:
            self.flush_lost(now)

    def flush_lost(self, now: float):
        ids = sorted(set(self.lost))
        self.lost = []
        why = " — 그래서 모드 명령을 받지 않았다(서보 20개가 모두 답해야 힘을 넣는다)" if self.lost_t - self.t_mode < 0.5 else ""
        if len(ids) == 1:
            self.log(f"{self.stamp(now)} 사건: {servo_name(ids[0])} 답 없음{why}")
        else:
            self.log(f"{self.stamp(now)} 사건: 서보 {len(ids)}개 답 없음 — " + ", ".join(str(i) for i in ids) + "번"
                     + (" 등(사건은 16개까지만 쌓인다)" if len(ids) >= 16 else "") + why)

    # 받은 프레임
    def on_frame(self, fr: bytes, now: float):
        try:
            m = P.parse(fr)
        except ValueError:
            return
        if m["name"] == "INFO":
            self.info = m
            if self.hb_sent is not None:
                self.linked = True
            note = "" if m["proto"] == P.VERSION else f" — 규약 판이 다르다(콘솔 {P.VERSION})"
            what = "이어짐" if self.hb_sent is not None else "보드 정보"
            self.log(f"{self.stamp(now)} {what}: 펌웨어 {m['fw_major']}.{m['fw_minor']} · 규약 {m['proto']} · 관절 {m['joints']}{note}")
        elif m["name"] == "STATE":
            self.state = m
            self.states.append((now, m))
            if self.hb_sent is not None and now - self.hb_sent > 0.1 and m["flags"] & P.FLAGS["PHONE"]:
                self.linked = True        # INFO를 못 받는 길(BLE)에서는 '연결' 표시로
            key = (m["mode"], m["flags"])
            if key != self.key or now - self.t_print >= STATE_S - 1e-6:
                changed = self.key is not None and key != self.key
                diff = ""
                if changed and key[1] != self.key[1]:
                    on = [ko for k, ko in FLAG_KO if key[1] & ~self.key[1] & P.FLAGS[k]]
                    off = [ko for k, ko in FLAG_KO if self.key[1] & ~key[1] & P.FLAGS[k]]
                    diff = "   (" + " ".join(["+" + x for x in on] + ["−" + x for x in off]) + ")"
                self.log(f"{self.stamp(now)} {'*' if changed else ' '}{describe_state(m)}{diff}")
                self.key, self.t_print = key, now
        elif m["name"] == "EVENT":
            self.events.append((now, m))
            if P.EVENT_NAME.get(m["code"]) == "SERVO_ERROR" and m["arg"] >> 8 == 0xFF:
                self.lost_t = now
                self.lost.append(m["arg"] & 0xFF)
                return
            self.log(f"{self.stamp(now)} 사건: {describe_event(m)}")

    # 명령
    def command(self, name: str, args: list) -> float:
        """parse의 결과 하나를 보낸다 → 기다릴 초(wait만 0보다 크다)."""
        if name == "wait":
            return args[0] if args else 1.0
        if name in ("stand", "sit", "walk"):
            self.t_mode = self.now
        if name in ("stand", "sit", "off"):
            self.walk = None
            self.want = name.upper()
            self.send("SET_MODE", mode=P.MODES[self.want])
        elif name in ("walk", "cmd"):
            v = (list(args) + [0.0, 0.0, 0.0])[:3]
            if name == "walk":
                self.want = "WALK"
                self.send("SET_MODE", mode=P.MODES["WALK"])
            self.walk = tuple(v)
            self.next_walk = -1e9                         # 다음 tick에 바로
        elif name == "gaze":
            self.send("GAZE", pan=args[0], tilt=args[1], speed=int(args[2]) if len(args) > 2 else 0)
        elif name == "gesture":
            g = P.GESTURES.get(args[0], None)
            self.send("GESTURE", id=int(args[0]) if g is None else g, side=args[1] if len(args) > 1 else 0, speed=args[2] if len(args) > 2 else 0)
        elif name == "stop":
            self.stop()
        return 0.0

    def stop(self):
        """걷기를 멈추고 선다: 속도 0 + STOP(다시 보내기도 멈춘다)."""
        self.walk = None
        if self.want == "WALK":
            self.want = "STAND"
        self.send("WALK", vx=0.0, vy=0.0, wz=0.0)
        self.send("STOP", level=0)

    def close(self):
        """끝: 멈춤을 보내고 살아 있음 · 걷기 명령을 멈춘다(코어가 0.5초 뒤 '연결 끊김'으로 선다)."""
        if self.closing:
            return
        try:
            self.stop()
        finally:
            self.closing = True


# ---------------------------------------------------------------- 차례
def wait_link(session: Session, link):
    """앞 연결이 끊기도록 듣기만 하다가(QUIET_S) 살아 있음을 보내 '이어짐'을 기다린다."""
    t_end = link.now() + QUIET_S + LINK_WAIT_S
    while not session.linked:
        if link.now() >= t_end:
            raise LinkError("마이크로컨트롤러가 답하지 않는다(INFO가 오지 않는다) — 스케치가 돌고 있는지 Monitor(nc 127.0.0.1 7500)로 본다")
        link.spin(session, 0.05)


def run_words(session: Session, link, words, log=print):
    """대본: 낱말을 차례로. 끝이 sit · off면 그 모드가 될 때까지(SETTLE_S) 본다."""
    cmds = [parse(w) for w in words]                     # 틀린 낱말이 있으면 보내기 전에 멈춘다
    wait_link(session, link)
    for w, (name, args) in zip(words, cmds):
        log(f"{session.stamp(link.now())} > {w}")
        link.spin(session, max(session.command(name, args), 0.05))
    if session.want in ("SIT", "OFF"):
        t_end = link.now() + SETTLE_S
        target = P.MODES[session.want]
        while link.now() < t_end and not (session.state and session.state["mode"] == target):
            link.spin(session, 0.1)


def interactive(session: Session, link, stdin=None, log=print):
    """대화: 한 줄에 명령 하나. 빈 줄 = 걷기 멈춤, quit · Ctrl-D = 끝. 입력은 파일 번호에서 바로 읽는다(파이썬의 줄 버퍼에 남은 줄을 select가 못 보게 되지 않게)."""
    fd = (stdin or sys.stdin).fileno()
    wait_link(session, link)
    log(HELP)
    buf = b""
    while True:
        link.spin(session, 0.05)
        r, _w, _x = select.select([fd], [], [], 0)
        if not r:
            continue
        chunk = os.read(fd, 4096)
        if not chunk:                                    # Ctrl-D · 입력이 닫혔다
            log(f"{session.stamp(link.now())} 입력이 닫혔다 — 끝")
            return
        buf += chunk
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            if not one_line(session, link, raw.decode("utf-8", "replace").strip(), log):
                return


def one_line(session: Session, link, word: str, log=print) -> bool:
    """대화의 한 줄을 처리한다 → 계속하면 True(quit이면 False)."""
    if not word:
        log(f"{session.stamp(link.now())} > (빈 줄) 걷기 멈춤")
        session.stop()
        return True
    if word.lower() in ("quit", "exit", "q"):
        return False
    if word.lower() in ("help", "?"):
        log(HELP)
        return True
    try:
        name, args = parse(word)
    except CommandError as e:
        log(f"{session.stamp(link.now())} {e}")
        return True
    log(f"{session.stamp(link.now())} > {word}")
    wait = session.command(name, args)
    if wait > 0:
        link.spin(session, wait)
    return True


def finish(session: Session, link, log=print):
    """끝낼 때 늘: 멈춤을 보내고(보낼 수 있으면) 살아 있음을 멈춘다."""
    try:
        session.close()
        link.spin(session, 0.1)
    except Exception as e:                                # 연결이 이미 끊겼어도 — 코어는 살아 있음 끊김으로 선다
        log(f"멈춤을 보내지 못했다: {e}")
    st = session.state
    if st is not None and st["mode"] == P.MODES["OFF"]:
        log("끝: 멈춤을 보내고 살아 있음을 멈췄다 — 로봇은 힘이 빠진 채(끄기)다")
    else:
        log("끝: 걷기 0 · 멈춤을 보내고 살아 있음을 멈췄다 — 0.5초 뒤 코어가 '연결 끊김'으로 걷기를 멈추고 선 채로 남는다"
            "(힘은 켜진 채 — 빼려면 콘솔을 다시 켜 off)")


# ---------------------------------------------------------------- 라우터 길(보드)
class RouterLink:
    """arduino-router 소켓으로 코어와 바이트를 주고받는다(BLE 다리와 같은 길 — 'mobi_rx'로 보내고 'mobi_tx'를 맡아 받는다)."""

    def __init__(self, sock_path: str = bridge.ROUTER_SOCK, log=print):
        self.log = log
        self.unwrap = P.Unwrap()
        self.session = None
        self.lock = None
        self.router = bridge.Router(self._bytes, sock_path, log=log)

    def open(self):
        self.lock = bridge.link_lock()
        if self.lock is None:
            raise LinkError("BLE 다리(bridge.py)나 다른 콘솔이 이미 돌고 있다 — 서비스면 `sudo systemctl stop mobi-bridge` 뒤에 다시")
        if not self.router.connect():
            raise LinkError(f"라우터 소켓({self.router.path})에 붙지 못했다 — arduino-router가 도는가, 권한이 없으면 sudo로")
        t_end = time.monotonic() + 0.3                    # '$/register'의 답(오류면 다른 손님이 'mobi_tx'를 맡고 있다)
        while time.monotonic() < t_end and not self.router.errors:
            r, _w, _x = select.select([self.router.sock], [], [], 0.05)
            if r and not self.router.handle_input():
                raise LinkError("라우터 연결이 끊겼다")
        if self.router.errors:
            raise LinkError(f"라우터가 'mobi_tx'를 주지 않는다({self.router.errors[0]}) — 다른 프로그램이 맡고 있다(BLE 다리?)")
        return self

    def now(self) -> float:
        return time.monotonic()

    def send_frame(self, fr: bytes):
        if not self.router.send_bytes(P.wrap(fr)):
            raise LinkError("라우터 연결이 끊겼다")

    def _bytes(self, b: bytes):
        for fr in self.unwrap.feed(b):
            if self.session is not None:
                self.session.on_frame(fr, self.now())

    def spin(self, session: Session, seconds: float):
        self.session = session
        t_end = self.now() + seconds
        while True:
            session.tick(self.now())
            left = t_end - self.now()
            if left <= 0:
                return
            r, _w, _x = select.select([self.router.sock], [], [], min(0.02, left))
            if r and not self.router.handle_input():
                raise LinkError("라우터 연결이 끊겼다")

    def close(self):
        self.router.close()
        if self.lock is not None:
            self.lock.close()
            self.lock = None


# ---------------------------------------------------------------- 실행
def _hangup(_sig, _frame):
    raise KeyboardInterrupt


def safe_log(*a):
    """터미널이 닫혀도(SIGHUP 뒤) 멈춤은 보내야 하니 찍기의 오류는 삼킨다."""
    try:
        print(*a, flush=True)
    except (OSError, ValueError):
        pass


def main(argv=None, link=None, log=safe_log, stdin=None) -> int:
    ap = argparse.ArgumentParser(description="Mobi v2 명령 콘솔(보드의 셸에서 — 폰 없이)", epilog=HELP)
    ap.add_argument("words", nargs="*", help="대본(없으면 대화)")
    ap.add_argument("--sock", default=bridge.ROUTER_SOCK, help="arduino-router 유닉스 소켓")
    a = ap.parse_args(argv)
    try:
        for w in a.words:
            parse(w)
    except CommandError as e:
        log(str(e))
        return 2
    for sig in (signal.SIGHUP, signal.SIGTERM):          # 터미널이 닫히거나 끝내라는 신호 — Ctrl-C처럼 멈춤을 보내고 끝낸다
        signal.signal(sig, _hangup)
    try:
        link = link or RouterLink(a.sock, log=log).open()
    except LinkError as e:
        log(str(e))
        return 1
    session = Session(link.send_frame, log)
    session.start(link.now())
    code = 0
    try:
        if a.words:
            run_words(session, link, a.words, log)
        else:
            interactive(session, link, stdin, log)
    except KeyboardInterrupt:
        log(f"{session.stamp(link.now())} 멈춘다(Ctrl-C · 신호)")
        code = 130
    except LinkError as e:
        log(f"{session.stamp(link.now())} {e}")
        code = 1
    finally:
        finish(session, link, log)
        link.close()
    return code


if __name__ == "__main__":
    sys.exit(main())
