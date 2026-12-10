"""v2 명령 도구(스스로 정한 것 197 ①): 보드의 명령 콘솔(software/firmware/v2/board/linux/mobi_console.py)과 PC 명령 도구(bench.mobi_tool).

- 보드에 복사하는 규약 모듈(mobi_proto.py)은 생성물이다 — ble.yaml 등에서 다시 만든 것과 같고, 가짜 폰(sim.v2.fw.phone)과 같은 바이트를 낸다.
- 보드에 복사하는 세 파일은 저장소 없이(표준 모듈만) 돈다.
- 명령 말 · 상태와 사건의 말 · 끝낼 때 멈춤.
- 보드 콘솔을 가짜 라우터(유닉스 소켓, MessagePack — test_v2_fw_board.py와 같은 꼴)에 붙여 대본 · 대화 · Ctrl-C · 터미널 닫힘 · 잠금 · 라우터 거절을 본다(실제 프로세스).
- --sil: 펌웨어 코어 전체 + 가짜 서보 버스 + CPU 물리에 같은 명령 — 첫 전원 차례 연습(서기 → 앞으로 걷기 → 끄기), 서보 전원이 늦게 들어오는 순서.
- PC 블루투스 길(BleLink)은 가짜 bleak 손님으로만 — 실물로 해 본 적 없다.
"""
from __future__ import annotations

import importlib.util
import os
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
import types
from pathlib import Path

import pytest

from sim.v2.fw import gen
from sim.v2.fw import phone as PH

ROOT = Path(__file__).resolve().parents[1]
LINUX = ROOT / "software/firmware/v2/board/linux"
BOARD_FILES = ("bridge.py", "mobi_proto.py", "mobi_console.py")

from bench import mobi_tool  # noqa: E402  (board/linux를 모듈 경로에 넣는다)
import mobi_console as MC  # noqa: E402
import mobi_proto as P  # noqa: E402


def _bridge():
    spec = importlib.util.spec_from_file_location("mobi_bridge_t", LINUX / "bridge.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


B = _bridge()


# ------------------------------------------------------------ 생성된 규약 모듈

def test_pyproto_is_current():
    """board/linux/mobi_proto.py는 ble.yaml · gestures.yaml · servos.yaml · hd1910.yaml에서 다시 만든 것과 글자 하나까지 같다 — `python -m sim.v2.fw.gen`."""
    assert gen.pyproto_source() == gen.PY_OUT.read_text(encoding="utf-8"), "mobi_proto.py가 낡았다 — python -m sim.v2.fw.gen"
    assert gen.pyproto_source() == gen.pyproto_source()


def test_pyproto_matches_fake_phone():
    """모든 메시지: 같은 값 → 가짜 폰과 같은 payload · 선 위 바이트, 되읽기도 같다. 틀 벗기기는 조각나 온 흐름 · 잡음에서도 같다."""
    rng = __import__("random").Random(3)
    wires = []
    for name, m in PH.S["messages"].items():
        for _ in range(5):
            vals = {}
            for n, t, cnt, _at in m["fields"]:
                k = PH.SCALE.get(name, {}).get(n, (1, ""))[0]
                lo, hi = {"u8": (0, 255), "i8": (-128, 127), "u16": (0, 65535), "i16": (-32768, 32767)}[t]
                draw = lambda: rng.randint(lo, hi) * k if k == 1 else round(rng.uniform(lo, hi) * k, 4)
                vals[n] = [draw() for _ in range(cnt)] if cnt > 1 else draw()
            assert P.encode(name, **vals) == PH.encode(name, **vals), name
            assert P.decode(name, P.encode(name, **vals)) == PH.decode(name, PH.encode(name, **vals)), name
            seq = rng.randint(0, 65535)
            fr = P.frame(name, seq, **vals)
            w = PH.wire(PH.MSG[name], seq, PH.encode(name, **vals))
            assert P.wrap(fr) == w
            wires.append(w)
    assert P.encode("WALK", vx=99.0)[:2] == PH.encode("WALK", vx=99.0)[:2] == (32767).to_bytes(2, "little")   # 넘치면 끝 값
    u = P.Unwrap()
    stream = b"\x00\xAA\x13\xAA\x55\xFF" + b"".join(wires)
    got = []
    for k in range(0, len(stream), 7):
        got += u.feed(stream[k:k + 7])
    assert [P.wrap(f) for f in got] == wires
    st = P.parse(P.frame("STATE", 9, mode=2, flags=0x12, batt_mv=7400, roll=-1.25, pitch=3.5))
    assert st["name"] == "STATE" and st["seq"] == 9 and st["mode"] == 2 and st["roll"] == pytest.approx(-1.25) and st["pitch"] == pytest.approx(3.5)
    assert P.GATT["cmd"] == PH.Y["gatt"]["cmd"] and P.GESTURE_HASH == PH.S["gesture_hash"] and P.SERVOS[18] == ("l_knee", "왼 무릎")


def _board_copy(tmp_path) -> Path:
    d = tmp_path / "mobi"
    d.mkdir()
    for f in BOARD_FILES:
        shutil.copy(LINUX / f, d / f)
    return d


def test_board_files_are_self_contained(tmp_path):
    """보드에 복사하는 세 파일만 있는 폴더에서, 저장소 · site-packages 없이(python -I) 읽히고 도움말이 나온다."""
    d = _board_copy(tmp_path)
    code = ("import sys; sys.path.insert(0, sys.argv[1]); import mobi_console, mobi_proto, bridge; "
            "bad = [m.__name__ for m in list(sys.modules.values()) if (getattr(m, '__file__', None) or '').find('site-packages') >= 0 "
            "or (getattr(m, '__file__', None) or '').startswith(sys.argv[2])]; print('BAD', bad)")
    r = subprocess.run([sys.executable, "-I", "-c", code, str(d), str(ROOT)], capture_output=True, text=True, cwd=tmp_path)
    assert r.returncode == 0, r.stderr
    assert r.stdout.strip() == "BAD []", r.stdout
    r = subprocess.run([sys.executable, "-I", str(d / "mobi_console.py"), "--help"], capture_output=True, text=True, cwd=tmp_path)
    assert r.returncode == 0 and "명령 콘솔" in r.stdout, r.stderr
    r = subprocess.run([sys.executable, "-I", str(d / "mobi_console.py"), "jump"], capture_output=True, text=True, cwd=tmp_path)
    assert r.returncode == 2 and "모르는 명령" in r.stdout


# ------------------------------------------------------------ 명령 말 · 찍는 말

def test_parse_words():
    assert MC.parse("stand") == ("stand", []) and MC.parse("OFF") == ("off", [])
    assert MC.parse("walk") == ("walk", []) and MC.parse("walk:0.1") == ("walk", [0.1]) and MC.parse("walk:0.1:0:-0.5") == ("walk", [0.1, 0.0, -0.5])
    assert MC.parse("cmd:0.2:0.05") == ("cmd", [0.2, 0.05]) and MC.parse("gaze:30:-10:90") == ("gaze", [30.0, -10.0, 90.0])
    assert MC.parse("wait:2.5") == ("wait", [2.5]) and MC.parse("stop") == ("stop", []) and MC.parse("gesture:wave:1") == ("gesture", ["wave", 1])
    for bad in ("jump", "walk:fast", "walk:1:2:3:4", "cmd", "gaze:10", "wait:-1", "stand:1", "gesture:dance", "gesture"):
        with pytest.raises(MC.CommandError):
            MC.parse(bad)


def test_state_and_event_words():
    st = P.parse(P.frame("STATE", 1, mode=P.MODES["WALK"], flags=P.FLAGS["WALKING"] | P.FLAGS["PHONE"] | P.FLAGS["BATT_LOW"], batt_mv=6650,
                         roll=1.234, pitch=-12.5, neck_pan=30, neck_tilt=-5, max_temp=58, max_temp_id=12))
    s = MC.describe_state(st)
    assert s.startswith("걷기 · 배터리 6.65 V · 롤 +1.2° 피치 -12.5° · 목 +30° -5°") and "걷는 중" in s and "배터리 낮음" in s and "연결" in s
    assert "가장 뜨거운 서보 12번(오른 무릎) 58 °C" in s
    st = P.parse(P.frame("STATE", 2, mode=0, flags=P.FLAGS["SERVO_ERROR"]))
    assert MC.describe_state(st) == "끄기 · 배터리 —(아직 못 읽음) · 롤 +0.0° 피치 +0.0° · 목 +0° +0° · 서보 오류"
    ev = lambda name, arg: MC.describe_event(P.parse(P.frame("EVENT", 1, code=P.EVENTS[name], arg=arg)))
    assert ev("FALLEN", 1).startswith("넘어짐(뒤로)")
    assert ev("SERVO_ERROR", 18 | 0xFF00) == "서보 18번(왼 무릎) 답 없음"
    assert ev("SERVO_ERROR", 12 | (0x24 << 8)) == "서보 12번(오른 무릎) 오류: 과열 · 과부하"
    assert ev("BATT_LOW", 6320) == "배터리 낮음 6.32 V" and ev("BATT_CUT", 5900).startswith("배터리 바닥 5.90 V")
    assert ev("HOT", 9).startswith("서보 9번(오른 고관절 요) 뜨거움")
    assert ev("GESTURE_DONE", P.GESTURES["wave"] | (1 << 8)) == "몸짓 wave: 받지 않음" and ev("RECONNECTED", 0) == "다시 이어짐"


class FakeMcu:
    """코어 흉내(규약만): 첫 살아 있음에 INFO, 모드 명령을 상태에 그대로, STOP이면 걷기 → 서기. 받은 프레임을 (시각, 메시지)로 모은다."""

    def __init__(self, reply):
        self.reply, self.got, self.mode, self.linked, self.seq = reply, [], 0, False, 0

    def send(self, name, **v):
        self.seq += 1
        self.reply(P.frame(name, self.seq, **v))

    def frame(self, fr, t):
        m = P.parse(fr)
        self.got.append((t, m))
        if m["name"] == "HEARTBEAT" and not self.linked:
            self.linked = True
            self.send("INFO", proto=P.VERSION, fw_major=2, fw_minor=0, joints=20)
        elif m["name"] == "SET_MODE":
            self.mode = m["mode"]
        elif m["name"] == "STOP" and self.mode == P.MODES["WALK"]:
            self.mode = P.MODES["STAND"]

    def state(self):
        self.send("STATE", mode=self.mode, flags=P.FLAGS["PHONE"] if self.linked else 0, batt_mv=7400)

    def names(self, since=0.0):
        return [m["name"] for t, m in self.got if t >= since]


class FakeLink:
    """흉내 낸 시계의 길(시험용): 보낸 프레임을 FakeMcu에, 40 ms마다 STATE."""

    def __init__(self):
        self.t = 0.0
        self.inbox = []
        self.mcu = FakeMcu(self.inbox.append)

    def now(self):
        return self.t

    def send_frame(self, fr):
        self.mcu.frame(fr, self.t)

    def spin(self, session, seconds):
        t_end = self.t + seconds
        while self.t < t_end - 1e-9:
            session.tick(self.t)
            if round(self.t * 100) % 4 == 0:
                self.mcu.state()
            while self.inbox:
                session.on_frame(self.inbox.pop(0), self.t)
            self.t = round(self.t + 0.01, 6)


def test_session_heartbeat_walk_resend_and_safe_stop():
    """0.6초 듣기만 → 살아 있음 5 Hz → INFO로 '이어짐'. walk는 걷기 명령을 10 Hz로 다시 보내고, 끝(finish)에는 걷기 0 + STOP을 보낸 뒤 아무것도 보내지 않는다."""
    lines = []
    link = FakeLink()
    s = MC.Session(link.send_frame, lines.append)
    s.start(link.now())
    MC.run_words(s, link, ["walk:0.1", "wait:1"], lines.append)
    mcu = link.mcu
    t_hb = [t for t, m in mcu.got if m["name"] == "HEARTBEAT"]
    assert t_hb[0] >= MC.QUIET_S - 1e-9 and len(t_hb) >= 5 and max(b - a for a, b in zip(t_hb, t_hb[1:])) <= 0.21
    walks = [(t, m) for t, m in mcu.got if m["name"] == "WALK"]
    assert len(walks) >= 9 and all(m["vx"] == pytest.approx(0.1) for _t, m in walks)
    assert any("이어짐: 펌웨어 2.0" in l for l in lines) and any("걷기 · 배터리 7.40 V" in l for l in lines)
    n = len(mcu.got)
    MC.finish(s, link, lines.append)
    tail = [m for _t, m in mcu.got[n:]]
    assert [m["name"] for m in tail] == ["WALK", "STOP"] and tail[0]["vx"] == 0.0
    assert "0.5초 뒤 코어가 '연결 끊김'으로" in lines[-1]
    link.spin(s, 1.0)                                           # 끝낸 뒤에는 살아 있음도 걷기 명령도 없다
    assert len(mcu.got) == n + 2


def test_lost_servo_events_are_grouped():
    """답하지 않는 서보의 사건(켤 때 서보 전원이 없으면 16개)은 한 줄로 모으고, 모드 명령 바로 뒤면 그래서 받지 않았다고 말한다."""
    lines = []
    link = FakeLink()
    s = MC.Session(link.send_frame, lines.append)
    s.start(0.0)
    link.spin(s, 1.0)
    s.command("stand", [])
    for k, sid in enumerate((15, 16, 17, 18)):
        link.t += 0.02
        s.on_frame(P.frame("EVENT", 100 + k, code=P.EVENTS["SERVO_ERROR"], arg=sid | 0xFF00), link.t)
    link.spin(s, 0.5)
    got = [l for l in lines if "답 없음" in l]
    assert len(got) == 1 and "서보 4개 답 없음 — 15, 16, 17, 18번" in got[0] and "받지 않았다" in got[0]


# ------------------------------------------------------------ 보드 콘솔 + 가짜 라우터(실제 프로세스)

class FakeRouter:
    """arduino-router 흉내: 유닉스 소켓, MessagePack-RPC. '$/register'에 답하고(refuse면 오류), 'mobi_rx'의 프레임을 FakeMcu에 넣고
    그 답과 40 ms마다의 STATE를 'mobi_tx' 알림으로 돌려준다."""

    def __init__(self, path, refuse=False):
        self.path, self.refuse = str(path), refuse
        self.srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.srv.bind(self.path)
        self.srv.listen(1)
        self.srv.settimeout(10.0)
        self.c = None
        self.t0 = time.monotonic()
        self.unwrap = P.Unwrap()
        self.mcu = FakeMcu(self._tx)
        self.registered = None
        self.done = threading.Event()
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _tx(self, fr):
        try:
            self.c.sendall(B.mp_pack([2, "mobi_tx", [P.wrap(fr)]]))
        except OSError:
            pass

    def _run(self):
        try:
            self.c, _ = self.srv.accept()
        except OSError:
            self.done.set()
            return
        self.c.settimeout(0.04)
        buf = b""
        while True:
            try:
                chunk = self.c.recv(4096)
                if not chunk:
                    break
                buf += chunk
            except socket.timeout:
                pass
            except OSError:
                break
            while True:
                try:
                    msg, n = B.mp_unpack(buf)
                except B.NeedMore:
                    break
                buf = buf[n:]
                if msg[0] == 0 and msg[2] == "$/register":
                    self.registered = msg[3]
                    self.c.sendall(B.mp_pack([1, msg[1], [1, "route already exists: mobi_tx"] if self.refuse else None, None if self.refuse else True]))
                elif msg[0] == 2 and msg[1] == "mobi_rx":
                    for fr in self.unwrap.feed(msg[2][0]):
                        self.mcu.frame(fr, time.monotonic() - self.t0)
            if self.registered and not self.refuse:
                self.mcu.state()
        self.done.set()

    def close(self):
        for s in (self.c, self.srv):
            try:
                s and s.close()
            except OSError:
                pass


@pytest.fixture
def board(tmp_path):
    d = _board_copy(tmp_path)
    env = dict(os.environ, MOBI_LINK_LOCK=f"mobi-test-{os.getpid()}-{time.monotonic_ns()}", PYTHONUNBUFFERED="1")
    routers = []

    def start(*words, refuse=False, stdin=None):
        r = FakeRouter(tmp_path / f"router{len(routers)}.sock", refuse=refuse)
        routers.append(r)
        p = subprocess.Popen([sys.executable, "-I", str(d / "mobi_console.py"), "--sock", r.path, *words], cwd=tmp_path, env=env, text=True,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.PIPE if stdin else subprocess.DEVNULL)
        return r, p

    yield types.SimpleNamespace(start=start, env=env, dir=d)
    for r in routers:
        r.close()


def _wait(cond, timeout):
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        if cond():
            return True
        time.sleep(0.02)
    return False


def test_board_console_script(board):
    """대본: 이어진 뒤 stand → walk:0.1(10 Hz로 다시 보냄) → 끝에 걷기 0 + STOP. 상태 줄은 말로, 살아 있음은 5 Hz."""
    r, p = board.start("stand", "wait:0.5", "walk:0.1", "wait:1")
    out, _ = p.communicate(timeout=15)
    assert p.returncode == 0, out
    names = r.mcu.names()
    assert r.registered == ["mobi_tx"]
    assert names.index("SET_MODE") > names.index("HEARTBEAT")
    modes = [m["mode"] for _t, m in r.mcu.got if m["name"] == "SET_MODE"]
    assert modes == [P.MODES["STAND"], P.MODES["WALK"]]
    walks = [m for _t, m in r.mcu.got if m["name"] == "WALK"]
    assert len(walks) >= 9 and walks[-1]["vx"] == 0.0 and all(w["vx"] == pytest.approx(0.1) for w in walks[:-1])
    assert names[-2:] == ["WALK", "STOP"]
    hb = [t for t, m in r.mcu.got if m["name"] == "HEARTBEAT"]
    assert 4.0 < (len(hb) - 1) / (hb[-1] - hb[0]) < 6.0
    assert "이어짐: 펌웨어 2.0 · 규약 1 · 관절 20" in out and "> walk:0.1" in out and "*걷기 · 배터리 7.40 V" in out and "끝:" in out


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGHUP])
def test_board_console_interrupt_sends_stop(board, sig):
    """걷는 중 Ctrl-C(SIGINT) · 터미널이 닫힘(SIGHUP): 걷기 0 + STOP을 보내고 끝난다. 그 뒤 살아 있음이 멎는다(코어가 0.5초 뒤 선다)."""
    r, p = board.start("walk:0.15", "wait:30")
    assert _wait(lambda: r.mcu.names().count("WALK") >= 5, 8.0), r.mcu.names()
    p.send_signal(sig)
    out, _ = p.communicate(timeout=5)
    assert p.returncode == 130, out
    tail = [m for _t, m in r.mcu.got][-2:]
    assert [m["name"] for m in tail] == ["WALK", "STOP"] and tail[0]["vx"] == 0.0
    n = len(r.mcu.got)
    time.sleep(0.5)
    assert len(r.mcu.got) == n
    assert "멈춘다" in out


def test_board_console_interactive(board):
    """대화: 'walk:0.1' Enter → 걷기, 빈 줄 → 걷기 0 + STOP(다시 보내기 멈춤), 틀린 말은 알려 주고 계속, 입력이 닫히면(Ctrl-D) 끝."""
    r, p = board.start(stdin=True)
    assert _wait(lambda: r.mcu.linked, 5.0)
    p.stdin.write("walk:0.1\n")
    p.stdin.flush()
    assert _wait(lambda: r.mcu.names().count("WALK") >= 3, 3.0)
    p.stdin.write("jump\n\n")
    p.stdin.flush()
    assert _wait(lambda: "STOP" in r.mcu.names(), 3.0)
    t_stop = max(t for t, m in r.mcu.got if m["name"] == "STOP")
    time.sleep(0.4)
    assert [m["vx"] for t, m in r.mcu.got if m["name"] == "WALK" and t > t_stop + 0.05] == []   # 빈 줄 뒤에는 걷기 명령을 다시 보내지 않는다
    p.stdin.close()
    out = p.stdout.read()
    p.wait(timeout=5)
    assert p.returncode == 0, out
    assert "모르는 명령 'jump'" in out and "(빈 줄) 걷기 멈춤" in out and "입력이 닫혔다" in out


def test_board_console_refuses_second_sender(board):
    """BLE 다리(또는 다른 콘솔)가 명령 줄 잠금을 쥐고 있으면 콘솔은 시작하지 않는다. 라우터가 'mobi_tx'를 주지 않아도(다른 손님) 시작하지 않는다."""
    env_lock = board.env["MOBI_LINK_LOCK"]
    held = B.link_lock(b"\0" + env_lock.encode())
    assert held is not None and B.link_lock(b"\0" + env_lock.encode()) is None
    r, p = board.start("stand")
    out, _ = p.communicate(timeout=10)
    held.close()
    assert p.returncode == 1 and "이미 돌고 있다" in out and r.mcu.got == []
    r, p = board.start("stand", refuse=True)
    out, _ = p.communicate(timeout=10)
    assert p.returncode == 1 and "mobi_tx" in out and r.mcu.got == []
    r = subprocess.run([sys.executable, "-I", str(board.dir / "bridge.py"), "--no-ble", "--sock", "/nonexistent"], env=board.env,
                       capture_output=True, text=True, timeout=10)
    assert r.returncode == 1                                    # 잠금이 비어 있으면 다리는 잠금을 잡고(라우터가 없어) 끝난다
    held = B.link_lock(b"\0" + env_lock.encode())
    r = subprocess.run([sys.executable, "-I", str(board.dir / "bridge.py"), "--no-ble", "--sock", "/nonexistent"], env=board.env,
                       capture_output=True, text=True, timeout=10)
    held.close()
    assert r.returncode == 2 and "이미 돌고 있다" in r.stdout


# ------------------------------------------------------------ 시뮬 연습(--sil)

def _states(res):
    return [(t, P.MODE_NAME[m["mode"]]) for t, m in res["session"].states]


def test_sil_rehearsal_stand_walk_off():
    """설명서 6장의 차례를 시뮬로: stand → (붙든 채 일어서고 정책이 맡으면 손을 놓음) → walk:0.1 앞으로 → stop → off(앉은 뒤 힘 빼기).
    같은 말이 찍히고, 로봇은 넘어지지 않고 앞으로 간다."""
    lines = []
    res = mobi_tool.run(["--sil", "stand", "wait:5", "walk:0.1", "wait:4", "stop", "wait:2", "off"], log=lines.append)
    assert res["code"] == 0
    s = res["link"].s
    modes = list(dict.fromkeys(m for _t, m in _states(res)))
    assert modes == ["OFF", "STAND", "WALK", "SIT"] or modes == ["OFF", "STAND", "WALK", "STAND", "SIT", "OFF"], modes
    assert _states(res)[-1][1] == "OFF" and s.dev()["torque_on"] == 0
    walk_t = [t for t, m in _states(res) if m == "WALK"]
    assert walk_t[-1] - walk_t[0] > 3.5
    assert s.pos()[0] > 0.2                                     # 앞으로(0.1 m/s × 4초)
    assert not any(m["code"] == P.EVENTS["FALLEN"] for _t, m in res["session"].events)
    text = "\n".join(lines)
    for want in ("이어짐: 펌웨어 2.0", "> stand", "[시뮬] 정책이 맡았다 — 붙든 손을 놓는다", "*걷기 · 배터리 7.40 V", "걷는 중", "*앉기", "*끄기", "힘이 빠진 채"):
        assert want in text, want
    print("\n" + "\n".join(lines[:4] + ["  …"] + [l for l in lines if l.startswith("[") and "*" in l][:6]))


def test_sil_rehearsal_late_servo_power():
    """USB-C로 보드가 먼저 켜진 채 서보 전원이 3초에 들어오는 순서: 첫 stand는 '답 없음'으로 거절, 전원 뒤 stand는 선다."""
    lines = []
    res = mobi_tool.run(["--sil", "--power-at", "3", "stand", "wait:3", "stand", "wait:6"], log=lines.append)
    assert res["code"] == 0
    text = "\n".join(lines)
    assert "서보 16개 답 없음" in text and "받지 않았다" in text and "[시뮬] 서보 전원을 넣는다" in text and "(−서보 오류)" in text
    st = _states(res)
    assert "STAND" in [m for t, m in st if t > 3.5] and res["link"].s.dev()["act"] == "POLICY"


@pytest.mark.slow
def test_sil_gif(tmp_path):
    """--gif: 찍어 둔 자세로 움짤(sim.v2.demo의 그림)."""
    pytest.importorskip("mujoco")
    out = tmp_path / "t.gif"
    res = mobi_tool.run(["--sil", "--gif", str(out), "stand", "wait:5"], log=lambda *a: None)
    assert res["code"] == 0 and out.exists() and out.stat().st_size > 10_000


# ------------------------------------------------------------ PC 블루투스 길(가짜 bleak 손님 — 실물로 해 본 적 없다)

class FakeBleClient:
    """bleak.BleakClient의 쓰는 부분만: 보드의 다리처럼 cmd 쓰기를 받고 state(Notify) · event(Indicate)로 답한다."""
    last = None

    def __init__(self, dev):
        FakeBleClient.last = self
        self.dev, self.cbs, self.writes, self.mode, self.connected, self.seq = dev, {}, [], 0, False, 0

    async def connect(self):
        self.connected = True

    async def pair(self):
        self.paired = True

    async def start_notify(self, uuid, cb):
        self.cbs[uuid] = cb

    async def read_gatt_char(self, uuid):
        assert uuid == P.GATT["info"]
        return bytearray(P.frame("INFO", 7, proto=1, fw_major=2, fw_minor=0, joints=20))   # 지난 연결 때의 값일 수 있다

    async def write_gatt_char(self, uuid, data, response=True):
        assert uuid == P.GATT["cmd"] and response is False
        self.writes.append(bytes(data))
        m = P.parse(bytes(data))
        if m["name"] == "SET_MODE":
            self.mode = m["mode"]
        self.seq += 1
        self.cbs[P.GATT["state"]](None, bytearray(P.frame("STATE", self.seq, mode=self.mode, flags=P.FLAGS["PHONE"], batt_mv=7400)))

    async def disconnect(self):
        self.connected = False


class FakeScanner:
    @staticmethod
    async def find_device_by_filter(f, timeout=10.0):
        dev, ad = types.SimpleNamespace(name="Mobi-EE0F", address="AA:BB:CC:DD:EE:0F"), types.SimpleNamespace(local_name=None)
        return dev if f(dev, ad) else None


def test_ble_link_with_fake_client():
    """BleLink: 이름으로 찾아 잇고, 틀 없는 프레임을 cmd에 '응답 없이' 쓰고, state 알림을 같은 Session으로 푼다. 끝에 걷기 0 + STOP, 연결을 끊는다."""
    lines = []
    link = mobi_tool.BleLink(None, client_factory=FakeBleClient, scanner=FakeScanner, log=lines.append).open()
    s = MC.Session(link.send_frame, lines.append)
    s.start(link.now())
    MC.run_words(s, link, ["stand", "wait:0.3"], lines.append)
    MC.finish(s, link, lines.append)
    link.close()
    c = FakeBleClient.last
    names = [P.parse(w)["name"] for w in c.writes]
    assert all(w[0] == P.VERSION and w[:2] != P.SYNC for w in c.writes)
    assert names[0] == "HEARTBEAT" and "SET_MODE" in names and names[-2:] == ["WALK", "STOP"] and not c.connected
    assert any("*서기" in l for l in lines)
    with pytest.raises(MC.LinkError):
        missing = mobi_tool.BleLink("Robot-", client_factory=FakeBleClient, scanner=FakeScanner, log=lines.append)
        try:
            missing.open()
        finally:
            missing.close()


def test_ble_without_bleak_says_so():
    if importlib.util.find_spec("bleak") is not None:
        pytest.skip("bleak가 있다 — 실제로 찾으러 간다")
    lines = []
    assert mobi_tool.run(["--ble", "stand"], log=lines.append)["code"] == 1 and "bleak" in lines[-1]
