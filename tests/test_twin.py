"""단계 4-3 디지털 트윈(sim/twin): 화면 얼굴, 폰 앱 흉내(행동 JSON → 얼굴 + BLE 명령, 눈이 먼저), 대본 실행, 얼굴이 보이는 그림, 실시간 서버."""
import json
import math
import socket
import subprocess
import sys
import time

import numpy as np
import pytest

from sim.twin import face as fc
from sim.twin.app import App


# ---------------------------------------------------------------- 얼굴
def _ink(img):
    return (img[..., 2].astype(int) > 150) & (img[..., 0].astype(int) < 200)        # 얼굴 선의 색(하늘색)


def test_face_drawing_follows_gaze_blink_emotion_and_speech():
    base = fc.draw(fc.Face())
    assert base.shape == (fc.H, fc.W, 3) and base.dtype == np.uint8
    cx = lambda im: float(np.nonzero(_ink(im))[1].mean())
    cy = lambda im: float(np.nonzero(_ink(im[: int(0.7 * fc.H)]))[0].mean())      # 눈만(입 빼고)
    right, left, up = fc.draw(fc.Face(eye=(1.0, 0.0))), fc.draw(fc.Face(eye=(-1.0, 0.0))), fc.draw(fc.Face(eye=(0.0, 1.0)))
    assert cx(right) - cx(base) > 25 and cx(base) - cx(left) > 25 and cy(base) - cy(up) > 12          # 눈이 보는 쪽으로 간다(화면 오른쪽 = 로봇의 왼쪽)
    assert _ink(fc.draw(fc.Face(blink=1.0))).sum() < 0.3 * _ink(base).sum()                           # 깜박이면 눈이 납작해진다
    imgs = {e: fc.draw(fc.Face(e, 0.9)) for e in fc.EMOTIONS}
    for a in fc.EMOTIONS:
        for b in fc.EMOTIONS:
            if a < b:
                assert (imgs[a] != imgs[b]).any(axis=2).mean() > 0.004, (a, b)                         # 표정마다 다르게 그려진다
    assert _ink(fc.draw(fc.Face(mouth=0.9))[int(0.7 * fc.H):]).sum() > 3 * _ink(base[int(0.7 * fc.H):]).sum()      # 말할 때 입이 벌어진다
    assert fc.draw(fc.Face("없는 표정")).tolist() == base.tolist()                                    # 모르는 표정은 보통 얼굴
    assert fc.say_seconds("안녕! 만나서 반가워") == pytest.approx(9 / 5.5, abs=0.01)
    assert max(fc.mouth_for("안녕하세요", 0.01 * k) for k in range(90)) > 0.3 and fc.mouth_for("안녕하세요", 5.0) == 0.0
    assert sum(fc.blink_amount(0.01 * k) > 0.5 for k in range(2000)) in range(20, 80)                  # 20초에 네댓 번, 한 번에 0.08초쯤


# ---------------------------------------------------------------- 폰 앱 흉내(시뮬 없이)
class FakePhone:
    """명령을 적어 두기만 하는 폰 쪽 통신(sim.sil.harness.Phone의 꼴)."""

    def __init__(self):
        self.calls, self.events = [], []
        self.states = [{"mode": 2, "flags": 2, "neck_pan": 0.0, "neck_tilt": 0.0}]

    def __getattr__(self, name):
        if name in ("gaze", "gesture", "set_mode", "walk", "stop"):
            return lambda *a: self.calls.append((name, *a))
        raise AttributeError(name)


def _rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def test_eyes_go_first_and_the_head_follows():
    """SPEC 6장 gaze: 대상이 45° 왼쪽에 나타나면 화면 속 눈이 바로 그쪽 끝으로 가고(고개는 아직 정면), GAZE로 목 각도를 보낸다. 고개가 돌아가면 눈은 가운데로 돌아온다."""
    ph = FakePhone()
    app = App(ph, {"person:1": [1.0, 1.0, 0.45]}, latency_s=0.08)
    head = np.array([0.0, 0.0, 0.45])
    app.behave({"gaze": {"target": "person:1"}}, 0.0)
    t = 0.0
    for _ in range(4):                                         # 카메라 프레임 넷(0.13초) — 보드에는 아직 명령이 닿기 전후
        app.tick(t, head, np.eye(3))
        t += 1.0 / 30.0
    assert app.face.eye[0] > 0.9 and abs(app.face.eye[1]) < 0.1            # 눈은 이미 왼쪽(화면 오른쪽) 끝
    assert ph.calls == [("gaze", pytest.approx(45.0, abs=0.01), pytest.approx(0.0, abs=0.01), 0)]      # 지연(0.08초) 뒤에 한 번 보냈다
    for k in range(1, 31):                                     # 고개가 180°/s로 돌아간다 — 보드가 알려 주는 목 각도와 '카메라'가 보는 방향이 같이 바뀐다
        pan = min(45.0, 6.0 * k)
        ph.states.append({"mode": 2, "flags": 2, "neck_pan": pan, "neck_tilt": 0.0})
        app.tick(t, head, _rot_z(pan))
        t += 1.0 / 30.0
    assert abs(app.face.eye[0]) < 0.05                                      # 고개가 대상을 보면 눈은 가운데
    assert len(ph.calls) == 1                                               # 같은 목표를 다시 보내지 않는다
    app.persons["person:1"] = np.array([1.0, -1.0, 0.45])                   # 대상이 오른쪽으로 옮겨 갔다
    for _ in range(4):
        app.tick(t, head, _rot_z(45.0))
        t += 1.0 / 30.0
    assert app.face.eye[0] < -0.9 and ph.calls[-1][:2] == ("gaze", pytest.approx(-45.0, abs=0.01))


def test_behavior_json_becomes_face_and_ble_commands():
    ph = FakePhone()
    app = App(ph, {"person:1": [1.5, 0.0, 0.45]}, latency_s=0.05)
    head = np.array([0.0, 0.0, 0.45])
    b = {"say": "안녕! 오늘 기분 어때?", "face": {"emotion": "joy", "intensity": 0.7}, "gaze": {"target": "person:1"},
         "gesture": {"name": "wave", "side": "right"}, "move": {"type": "approach", "target": "person:1"}}       # 정의서 v0의 예 그대로
    app.behave(b, 0.0)
    mouths, talking, t = [], [], 0.0
    for _ in range(60):
        app.tick(t, head, np.eye(3))
        mouths.append(app.face.mouth)
        talking.append(app.face.talking)
        t += 1.0 / 30.0
    assert app.face.emotion == "joy" and app.face.intensity == pytest.approx(0.7) and max(mouths) > 0.3
    assert talking[0] and talking[45] and not talking[-1]                                 # 글 길이(열 글자 ÷ 초당 5.5)만큼 말한다
    names = [c[0] for c in ph.calls]
    assert ("gesture", "wave", 1, 0) in ph.calls and "gaze" in names                      # side right → 1
    assert ("set_mode", "WALK") in ph.calls and any(c[0] == "walk" and c[1] > 0.15 and abs(c[3]) < 0.05 for c in ph.calls)      # 대상이 정면: 곧게 걷는다
    assert not any(c == ("gesture", "talk", 0, 0) for c in ph.calls)                      # gesture가 있으면 말하는 몸짓을 넣지 않는다
    for _ in range(60):                                                                    # 대상에게 0.4 m까지 왔다
        app.tick(t, np.array([1.1, 0.0, 0.45]), np.eye(3))
        t += 1.0 / 30.0
    assert ph.calls[-2:] == [("walk", 0.0), ("stop", 0)] and app.move is None
    ph.calls.clear()
    app.behave({"say": "말하는 동안에는 작은 몸짓을 넣는다"}, t)
    for _ in range(12):
        app.tick(t, head, np.eye(3))
        t += 1.0 / 30.0
    assert ph.calls == [("gesture", "talk", 0, 0)]
    app.behave({"gesture": {"name": "point", "side": "left", "speed": 150}, "move": {"type": "stop"}, "face": {"emotion": "모름"}}, t)
    for _ in range(12):
        app.tick(t, head, np.eye(3))
        t += 1.0 / 30.0
    assert ph.calls[-1] == ("gesture", "point", 2, 150) and app.face.emotion == "neutral"


def test_shipped_scripts_are_well_formed():
    """넣어 둔 대본(sim/twin/scripts): 줄마다 t와 아는 칸만, 몸짓·표정 이름이 목록에 있고, 끝(end)이 있다."""
    from sim.sil.harness import GESTURE
    from sim.twin import twin
    names = sorted(p.stem for p in twin.SCRIPTS.glob("*.yaml"))
    assert {"demo", "gaze_eyes", "shutdown", "fall_bow"} <= set(names) and {f"gesture_{g}" for g in GESTURE} <= set(names)
    for n in names:
        meta, rows = twin.script_meta(n), twin.load_script(n)
        assert meta.get("title") and meta.get("caption"), n
        assert rows[-1].get("end") and all("t" in r for r in rows), n
        assert [r["t"] for r in rows] == sorted(r["t"] for r in rows), n
        for r in rows:
            assert not set(r) - {"t", "mode", "do", "person", "pos", "to", "seconds", "note", "stop", "button", "push", "end"}, (n, r)
            b = r.get("do") or {}
            assert not set(b) - {"say", "face", "gaze", "gesture", "move"}, (n, r)          # 정의서 v0의 키만
            if "gesture" in b:
                assert b["gesture"]["name"] in GESTURE and b["gesture"].get("side", "both") in ("both", "right", "left"), (n, r)
            if "face" in b:
                assert b["face"]["emotion"] in fc.EMOTIONS, (n, r)


# ---------------------------------------------------------------- 트윈(펌웨어 + 시뮬)
@pytest.mark.slow
def test_twin_runs_a_script_from_behavior_json_to_robot_motion():
    from sim.twin.twin import FPS, Twin
    tw = Twin(persons={"person:1": [1.2, -0.6, 0.6]})
    res = tw.play([{"t": 0.3, "mode": "stand"},
                   {"t": 5.0, "do": {"gaze": {"target": "person:1"}, "face": {"emotion": "joy", "intensity": 0.8}}},
                   {"t": 6.5, "do": {"gesture": {"name": "wave", "side": "left"}, "say": "안녕"}},
                   {"t": 6.5, "note": "손 흔들기"},
                   {"t": 13.0, "end": True}])
    assert res["act"] == "HOLD" and not res["fell"] and res["mon_blocked"] == 0
    assert [g[1:] for g in res["gestures"]] == [(1, "done")]
    assert any("GAZE" in x for _t, x in res["log"]) and any("GESTURE wave side 2" in x for _t, x in res["log"])
    assert len(tw.frames) == pytest.approx(FPS * res["seconds"], abs=3) and tw.notes == [(pytest.approx(6.5, abs=0.02), "손 흔들기")]
    st = tw.s.phone.states[-1]
    want = math.degrees(math.atan2(-0.6, 1.2))
    assert st["neck_pan"] == pytest.approx(want, abs=3.0) and st["neck_tilt"] < -3.0            # 사람(오른쪽 앞, 머리보다 조금 위)을 본다
    faces = [f for _t, _q, f, _p in tw.frames]
    assert faces[-1].emotion == "joy" and any(f.talking for f in faces) and any(f.blink > 0.5 for f in faces)
    k0 = next(i for i, (t, *_r) in enumerate(tw.frames) if t >= 5.0)
    lead = [f.eye[0] for f in faces[k0:k0 + 6]]
    assert min(lead) < -0.5                                                                      # 고개가 돌기 전에(0.2초 안에) 눈이 먼저 오른쪽으로
    assert abs(faces[-1].eye[0]) < 0.15                                                          # 고개가 따라간 뒤에는 가운데


@pytest.mark.slow
def test_face_is_drawn_on_the_phone_screen_of_the_visual_model():
    import mujoco
    from sim.twin import render
    from sim.walk import w2
    m = mujoco.MjModel.from_xml_path(str(w2.judge_xml(w2.base_name())))
    q = m.qpos0.copy()
    q[2] = 0.30
    cam = {"azimuth": 180.0, "elevation": 0.0, "distance": 0.30}
    open_ = render.still(q, fc.Face("joy", 0.9), camera=cam, size=(480, 360))
    shut = render.still(q, fc.Face("neutral", 0.5, blink=1.0), camera=cam, size=(480, 360))
    a, b = _ink(open_), _ink(shut)
    assert a.sum() > 1500 and b.sum() < 0.6 * a.sum()                        # 화면에 얼굴 선이 보이고, 눈을 감으면 줄어든다
    ys, xs = np.nonzero(a)
    assert 0.25 < xs.mean() / 480 < 0.75 and ys.mean() / 360 < 0.6           # 화면(머리) 자리에


@pytest.mark.slow
def test_live_server_is_driven_by_the_pc_phone_tool_and_by_behavior_json():
    """실시간 트윈: PC 시험 도구가 프레임 포트로 붙어(실물의 USB 시리얼과 같은 바이트) 서기·몸짓·시선을 시키고, 행동 JSON 포트가 폰 앱 흉내를 거쳐 움직인다."""
    from bench import phone_tool
    import urllib.request
    p = subprocess.Popen([sys.executable, "-m", "sim.twin.server", "--frame-port", "0", "--json-port", "0", "--view-port", "0", "--seconds", "40"], stdout=subprocess.PIPE, text=True)
    try:
        ports = json.loads(p.stdout.readline())["ports"]
        state = lambda: json.loads(urllib.request.urlopen(f"http://127.0.0.1:{ports['view']}/state", timeout=5).read())
        lines = []
        out = phone_tool.run(["stand", "wait:4.5", "gesture:nod", "wait:1.6", "gaze:30:-10", "wait:1.2"], tcp=f"127.0.0.1:{ports['frame']}", log=lines.append)
        assert out["info"]["joints"] == 20 and out["states"][-1]["mode"] == 2
        assert [(e["name"], e["arg"]) for e in out["events"] if e["name"] == "GESTURE_DONE"] == [("GESTURE_DONE", 5)]
        assert out["states"][-1]["neck_pan"] == pytest.approx(30.0, abs=1.5) and out["states"][-1]["neck_tilt"] == pytest.approx(-10.0, abs=1.5)
        assert any(s_["flags"] & (1 << 5) for s_ in out["states"])               # '제스처 중' 표시가 보였다
        time.sleep(1.0)                                                          # 프레임 포트가 비면 트윈 안의 폰 앱 흉내가 다시 맡는다
        assert state()["frame_clients"] == 0 and state()["act"] == "HOLD"
        c = socket.create_connection(("127.0.0.1", ports["json"]), timeout=5)
        c.sendall((json.dumps({"gesture": {"name": "wave", "side": "right"}, "face": {"emotion": "joy"}}) + "\n").encode())      # 행동 JSON 그대로
        assert json.loads(c.recv(200))["ok"]
        c.sendall(b"not json\n")
        assert not json.loads(c.recv(300))["ok"]
        time.sleep(1.5)
        st = state()
        assert st["gesture"] == 1 and st["face"]["emotion"] == "joy" and st["mon_blocked"] == 0
        time.sleep(5.0)
        st = state()
        assert st["gesture"] == 0 and st["events"][-1] == "GESTURE_DONE" and any("GESTURE wave side 1" in x for x in st["sent"]) and st["act"] == "HOLD"
        c.close()
    finally:
        p.terminate()
        p.wait(timeout=10)


# ---------------------------------------------------------------- 보고서 페이지
def test_report_page_fills_every_slot_from_the_stage_summary():
    """몸짓·트윈 보고서 페이지(sim.twin.page): 원고의 자리가 모두 채워지고, 숫자가 단계 요약에서 오고, 쓰는 그림·영상 대본이 저장소에 있다."""
    from sim.twin import page
    from sim.twin.twin import SCRIPTS
    S = page.summary()
    html_, clips, imgs = page.fill()
    assert "{{" not in html_                                                                             # 남은 자리 없음
    assert f'{sum(p["samples"] for p in S["gestures"]["paths"]):,}' in html_ and f'{S["gesture_falls"]["total"]["n"]}번 밀어' in html_
    assert len(clips) == len(set(clips)) == 10 and all((SCRIPTS / f"{c}.yaml").exists() for c in clips)
    assert imgs and all((page.FIG / f).exists() for f in imgs)
    data = json.loads(html_.split('<script type="application/json" id="data">')[1].split("</script>")[0])["profile"]
    old, new, goal = data["old"], data["new"], data["goal"]
    assert len(old) == len(new) == len(data["t"]) and goal == S["gaze"]["profile"]["old"]["firmware_float32_example_deg"]
    assert new[-1] == goal and max(new) <= goal + 1e-3 and data["settle_s"] < 0.3                       # 새 식: 지나치지 않고 멎는다
    assert abs((data["hi"] - data["lo"]) - S["gaze"]["profile"]["old"]["ripple_deg"]) < 1e-3 and data["period_s"] == 0.16   # 옛 식: 요약에 적힌 폭으로 오간다
    with pytest.raises(AssertionError):                                                                 # 원고가 모르는 숫자를 쓰면 멈춘다
        page.fill("<p>{{n:no_such_number}}</p>")
