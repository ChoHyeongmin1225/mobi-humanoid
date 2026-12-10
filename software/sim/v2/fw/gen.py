"""v2 펌웨어 코어가 쓰는 생성 헤더(software/firmware/v2/gen/)를 뽑는다.

    python -m sim.v2.fw.gen                          # 둘 다 쓴다
    render(path)                                     # 정책 헤더를 다른 자리에(시험이 임시 폴더에 만들어 저장소의 헤더와 대조)
    render_proto(path)                               # 프로토콜 헤더를 다른 자리에
    render_config(path)                              # 설정 헤더를 다른 자리에

- policy_data.h: software/sim/v2/policy/policy.{npz,json}(내보낸 정책)에서
- config_data.h: software/firmware/v2/config.yaml(주기 · 안전 · 자세 이동 · 시선 · IMU 값 — CFG_*)
- proto_gen.h: software/protocol/ble.yaml · gestures.yaml(폰과의 규약)에서 — v1 헤더(software/firmware/gen/proto_gen.h)와 같은 상수에
  칸마다의 자리(OFS_<메시지>_<칸>)를 더했다. 읽는 법은 phone.spec() 하나(가짜 폰과 같은 해석)
- board/linux/mobi_proto.py: 같은 규약을 보드의 리눅스 쪽 파이썬(표준 모듈만 — 저장소 없이 복사해 돈다)으로. 명령 콘솔(mobi_console.py)과
  PC 명령 도구(bench.mobi_tool)가 쓴다. 칸마다의 크기(m/s · ° 등)는 phone.SCALE, 서보 번호 → 관절은 servos.yaml, 서보 ERR 비트는 hd1910.yaml

헤더에 넣는 것: 크기 · 관절 열거(policy.json `joints` 순서) · 다리(행동) · 팔과 목(몸짓) 관절의 색인 · 서기 자세 · 행동 배율 ·
정규화 값(평균, 1 / (표준편차 + eps)) · 층마다의 가중치(행 우선, [출력][입력]) · 치우침 · 실행 이름 · 체크포인트 · npz의 sha256.
가중치 넷은 IEEE 반정밀도 비트(uint16_t — 가장 가까운 짝수로 반올림)로 넣는다: 단정밀도면 784 KB라 UNO Q의 스케치 칸(768 KB)에 들어가지 않는다
(2026-12-10 결정 — 정책은 마이크로컨트롤러에 둔다). 치우침 · 정규화 · 서기 자세는 단정밀도 그대로. 기준은 policy_net.Policy(weights="float16").
같은 정책 파일이면 글자 하나까지 같은 헤더가 나온다(시각 같은 것을 넣지 않는다). 헤더는 저장소에 넣는다 — 보드 빌드가 파이썬 없이 되게.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

from sim.v2.fw import phone
from sim.v2.fw.build import GEN, ROOT

POLICY = ROOT / "software" / "sim" / "v2" / "policy"
OUT = GEN / "policy_data.h"
PROTO_OUT = GEN / "proto_gen.h"
HEAD = "// 생성 파일 — 손으로 고치지 않는다. `python -m sim.v2.fw.gen`이 다시 만든다(tests/test_v2_fw_policy.py가 대조).\n"
PROTO_HEAD = "// 생성 파일 — 손으로 고치지 않는다. `python -m sim.v2.fw.gen`이 다시 만든다(tests/test_v2_fw_proto.py가 대조).\n"
# core/policy.cpp가 아는 관측 순서(policy.json `obs`)
OBS = [["base_ang_vel", 3], ["projected_gravity", 3], ["joint_pos", 20], ["joint_vel", 20], ["actions", 12], ["command", 3], ["gesture", 8]]


def ff(x) -> str:
    """float32 값의 C 글자(끝에 f) — 9자리면 float32로 되읽을 때 같은 값이 된다."""
    s = f"{float(np.float32(x)):.9g}"
    if not any(c in s for c in ".en"):
        s += ".0"
    return s + "f"


def half_bits(W) -> np.ndarray:
    """float32 → IEEE 반정밀도 비트(numpy의 반올림 = 가장 가까운 값, 같으면 짝수). 넘치면 멈춘다(무한대가 되지 않게)."""
    W = np.asarray(W, np.float32)
    h = W.astype(np.float16)
    assert np.isfinite(h).all(), "반정밀도 범위(65504)를 넘는 가중치가 있다"
    return h.view(np.uint16)


def arr(name: str, values, dims: str, ctype: str = "float", per_line: int = 8) -> str:
    flat = np.asarray(values).reshape(-1)
    if ctype == "half":                                     # 반정밀도 비트를 16진수로(uint16_t)
        ctype, per_line = "uint16_t", 12
        items = [f"0x{int(x):04x}" for x in half_bits(flat)]
    else:
        items = [ff(x) if ctype == "float" else str(int(x)) for x in flat]
    lines = [", ".join(items[i:i + per_line]) for i in range(0, len(items), per_line)]
    return f"static const {ctype} {name}{dims} = {{\n  " + ",\n  ".join(lines) + "\n};\n"


def policy_header(folder=POLICY) -> str:
    folder = Path(folder)
    S = json.loads((folder / "policy.json").read_text(encoding="utf-8"))
    raw = (folder / "policy.npz").read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    z = np.load(folder / "policy.npz")
    assert [list(o) for o in S["obs"]] == OBS, "관측 구성이 core/policy.cpp가 아는 것과 다르다"
    assert S["activation"] == "elu" and S["layers"] == 4, "층 구성이 core/policy.cpp가 아는 것과 다르다"
    J, A, G = S["joints"], S["action_joints"], S["gesture_joints"]
    W = [z[f"W{i}"].astype(np.float32) for i in range(4)]
    b = [z[f"b{i}"].astype(np.float32) for i in range(4)]
    n_obs, h0, h1, h2, n_act = W[0].shape[1], W[0].shape[0], W[1].shape[0], W[2].shape[0], W[3].shape[0]
    assert [h0, h1, h2] == list(S["hidden"]) and n_obs == sum(n for _k, n in OBS) and n_act == len(A)
    assert W[1].shape == (h1, h0) and W[2].shape == (h2, h1) and W[3].shape == (n_act, h2)
    assert all(b[i].shape == (W[i].shape[0],) for i in range(4))
    assert len(J) == 20 and len(G) == 8 and set(A) | set(G) == set(J)
    mean = z["mean"].astype(np.float32)
    inv = np.float32(1.0) / (z["std"].astype(np.float32) + np.float32(S["eps"]))       # 기준 구현(policy_net)과 같은 float32 계산
    default = np.asarray(S["default_pose"], np.float32)
    macs = sum(int(w.size) for w in W)
    err = [np.abs(half_bits(w).view(np.float16).astype(np.float32) - w) for w in W]       # 반올림 오차
    err_abs = max(float(e.max()) for e in err)
    big = np.concatenate([w.reshape(-1) for w in W])
    nz = np.abs(big) >= np.float32(2.0 ** -14)                                          # 정규 수 범위(그 아래는 절대 오차 ≤ 2^-25)
    err_rel = float((np.concatenate([e.reshape(-1) for e in err])[nz] / np.abs(big[nz])).max())
    enum = [f"J_{j.upper()}" for j in J]
    out = [HEAD,
           f"// 정책: {S['run']} / {S['ckpt']} (몸 {S['body']} · 조건 {S['profile']})\n",
           f"// policy.npz sha256 {sha}\n",
           f"// 가중치 W0~W3은 IEEE 반정밀도(uint16_t 비트, 가장 가까운 짝수로 반올림) — 가장 큰 반올림 오차 {err_abs:.3g}(절대) · {err_rel:.3g}(상대).\n",
           "// 치우침 · 정규화 · 서기 자세는 단정밀도. 기준 구현은 sim.v2.policy_net.Policy(weights=\"float16\")\n",
           "#pragma once\n#include <stdint.h>\n\n",
           f'#define POL_RUN "{S["run"]}"\n#define POL_CKPT "{S["ckpt"]}"\n#define POL_NPZ_SHA256 "{sha}"\n',
           f"#define POL_NPZ_HASH 0x{sha[:8]}u          // sha256의 앞 32비트(상태 보고에 싣는 값)\n\n",
           "// 크기: 관측 → 512 → 256 → 128 → 행동(ELU). 관측 순서는 policy.json `obs`\n",
           f"#define POL_NOBS {n_obs}\n#define POL_H0 {h0}\n#define POL_H1 {h1}\n#define POL_H2 {h2}\n#define POL_HMAX {max(h0, h1, h2)}\n",
           f"#define POL_NJ {len(J)}                 // 관절 수(policy.json `joints`)\n",
           f"#define POL_NA {n_act}                 // 행동 = 다리 관절 수(`action_joints`)\n",
           f"#define POL_NG {len(G)}                  // 몸짓 = 팔 · 목 관절 수(`gesture_joints`)\n",
           f"#define POL_MACS {macs}             // 한 번 돌 때의 곱셈-덧셈(가중치 수)\n",
           f"#define POL_HZ {int(S['policy_hz'])}\n#define POL_ACTION_SCALE {ff(S['action_scale'])}   // 목표 각 = 서기 자세 + 배율 × 행동(rad)\n\n",
           "namespace fw2 {\n\n",
           "// 관절 색인(policy.json `joints` 순서)\nenum Joint {\n" + "".join(f"  {e} = {i},\n" for i, e in enumerate(enum)) + "};\n",
           "static const int NJ = POL_NJ, NA = POL_NA, NG = POL_NG;\n\n",
           "static const char* const JOINT_NAME[POL_NJ] = {\n  " + ",\n  ".join(f'"{j}"' for j in J) + "\n};\n",
           "// 행동 i가 움직이는 관절 · 몸짓 i의 관절\n",
           "static const uint8_t POL_ACT_J[POL_NA] = {\n  " + ", ".join(enum[J.index(j)] for j in A) + "\n};\n",
           "static const uint8_t POL_GES_J[POL_NG] = {\n  " + ", ".join(enum[J.index(j)] for j in G) + "\n};\n",
           "// 서기 자세(rad, 관절 순서)\n", arr("POL_DEFAULT", default, "[POL_NJ]"),
           "\n// 정규화: (관측 − 평균) × 1 / (표준편차 + eps)\n",
           arr("POL_MEAN", mean, "[POL_NOBS]"), arr("POL_INV_STD", inv, "[POL_NOBS]"),
           "\n// 층: y = W x + b (W는 [출력][입력], 행 우선). W는 IEEE 반정밀도 비트(uint16_t — core/policy.cpp가 곱할 때 float로 푼다),\n",
           f"// b는 단정밀도. 반올림 오차: 가장 큰 절대 오차 {err_abs:.3g}, 상대 오차 {err_rel:.3g}(정규 수 — 2^-11 이하)\n",
           "#define POL_W_HALF 1\n"]
    dims = [("POL_H0", "POL_NOBS"), ("POL_H1", "POL_H0"), ("POL_H2", "POL_H1"), ("POL_NA", "POL_H2")]
    for i, (o, n) in enumerate(dims):
        out.append(arr(f"POL_W{i}", W[i], f"[{o}][{n}]", ctype="half"))
        out.append(arr(f"POL_B{i}", b[i], f"[{o}]"))
    out.append("\n}  // namespace fw2\n")
    return "".join(out)


def render(path=OUT, folder=POLICY) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(policy_header(folder).encode("utf-8"))
    return path


def proto_header(ble=phone.BLE, gestures=phone.GESTURES) -> str:
    S = phone.spec(ble, gestures)
    Y = S["Y"]
    out = [PROTO_HEAD, "#pragma once\n#include <stdint.h>\n", "// 폰 ↔ 보드 프로토콜(protocol/ble.yaml·gestures.yaml)\n",
           f"#define PROTO_VERSION {int(Y['version'])}\n#define PROTO_UART_BAUD {int(Y['uart']['baud'])}u\n#define PROTO_SYNC0 0x{int(Y['uart']['sync'][0]):02X}\n"
           f"#define PROTO_SYNC1 0x{int(Y['uart']['sync'][1]):02X}\n#define PROTO_MAX_FRAME {int(Y['uart']['max_frame'])}\n#define PROTO_GESTURE_HASH 0x{S['gesture_hash']:04X}\n"]
    for name, m in S["messages"].items():
        out.append(f"#define MSG_{name} 0x{m['type']:02X}\n#define MSG_{name}_SIZE {m['size']}\n")
    out += [f"#define MODE_{k} {v}\n" for k, v in Y["modes"].items()]
    out += [f"#define FLAG_{k} (1u << {v})\n" for k, v in Y["flags"].items()]
    out += [f"#define EVENT_{k} {v}\n" for k, v in Y["events"].items()]
    out += [f"#define GESTURE_{k.upper()} {v['id']}\n" for k, v in S["gestures"].items()]
    out += [f"#define GESTURE_RESULT_{k} {int(v)}\n" for k, v in Y["gesture_results"].items()]
    for k in ("service", "cmd", "state", "event", "info"):
        out.append(f'#define BLE_UUID_{k.upper()} "{Y["gatt"][k]}"\n')
    out.append(f"#define BLE_MTU {int(Y['gatt']['mtu'])}\n#define BLE_NAME_PREFIX \"{Y['gatt']['name_prefix']}\"\n")
    # v2에서 더한 것: payload 안 칸의 자리(바이트) · 배열 칸의 개수
    out.append("// payload 안 칸의 자리(바이트, 리틀 엔디언) — v2에서 더함\n")
    for name, m in S["messages"].items():
        for n, t, cnt, at in m["fields"]:
            out.append(f"#define OFS_{name}_{n.upper()} {at}          // {t}{f' x {cnt}' if cnt > 1 else ''}\n")
            if cnt > 1:
                out.append(f"#define MSG_{name}_{n.upper()}_N {cnt}\n")
    return "".join(out)


def render_proto(path=PROTO_OUT) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(proto_header().encode("utf-8"))
    return path


PY_OUT = ROOT / "software" / "firmware" / "v2" / "board" / "linux" / "mobi_proto.py"
SERVOS_YAML = ROOT / "software" / "firmware" / "v2" / "servos.yaml"
HD1910_YAML = ROOT / "software" / "firmware" / "v2" / "hd1910.yaml"
JOINT_KO = {"hip_yaw": "고관절 요", "hip_roll": "고관절 롤", "hip_pitch": "고관절 피치", "knee": "무릎", "ankle_pitch": "발목 피치", "ankle_roll": "발목 롤",
            "shoulder_pitch": "어깨 피치", "shoulder_roll": "어깨 롤", "elbow": "팔꿈치"}
PY_CODE = '''

def crc16(data, crc=0):
    """CRC-16(다항식 0x8005, 처음 값 0, 반사 없음) — 코어 proto_crc16과 같은 식."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ CRC_POLY) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def wrap(frame):
    """프레임 [ver][type][seq][payload] → 선 위의 모양 [AA 55][len][프레임][crc16 LE]."""
    return SYNC + bytes([len(frame)]) + bytes(frame) + struct.pack("<H", crc16(frame))


def _raw(scale, v):
    """폰 쪽 값 → 선 위 정수(0에서 먼 쪽으로 반올림 — 펌웨어의 lroundf와 같게), 형의 범위로 자른다는 것은 encode에서."""
    if scale is None:
        return int(v)
    x = v / scale
    return int(math.copysign(math.floor(abs(x) + 0.5), x))


def encode(name, **values):
    """메시지 payload: 칸 값(폰 쪽 단위 — m/s · rad/s · 도 · mV · °C) → 바이트. 빠진 칸은 0, 넘치는 값은 형의 끝 값."""
    out = b""
    for n, t, cnt, scale in MESSAGES[name][2]:
        v = values.get(n, [0] * cnt if cnt > 1 else 0)
        vs = list(v) if cnt > 1 else [v]
        if len(vs) != cnt:
            raise ValueError("%s.%s: %d개여야 한다" % (name, n, cnt))
        lo, hi = LIMITS[t]
        out += struct.pack("<" + t * cnt, *(min(max(_raw(scale, x), lo), hi) for x in vs))
    return out


def decode(name, payload):
    """payload → 칸 값(폰 쪽 단위). 모자라면 ValueError."""
    at, out = 0, {}
    for n, t, cnt, scale in MESSAGES[name][2]:
        k = struct.calcsize("<" + t * cnt)
        if len(payload) < at + k:
            raise ValueError("%s: payload가 짧다" % name)
        vs = struct.unpack_from("<" + t * cnt, payload, at)
        at += k
        vs = [x * scale for x in vs] if scale is not None else list(vs)
        out[n] = vs if cnt > 1 else vs[0]
    return out


def frame(name, seq, **values):
    """메시지 하나 → 프레임 [ver][type][seq u16][payload](선 위 틀은 wrap)."""
    return struct.pack("<BBH", VERSION, MESSAGES[name][0], seq & 0xFFFF) + encode(name, **values)


def parse(fr):
    """프레임 → {'name', 'seq', 칸…}. 모르는 번호면 name이 숫자 글자, 칸 대신 'payload'."""
    name = MSG_NAME.get(fr[1])
    m = {"name": name or str(fr[1]), "seq": fr[2] | (fr[3] << 8)}
    m.update(decode(name, fr[4:]) if name else {"payload": bytes(fr[4:])})
    return m


class Unwrap:
    """바이트 흐름에서 온전한 프레임을 꺼낸다(깨진 틀은 동기 바이트 하나만 버리고 다시 찾는다 — 코어 Link::poll과 같은 규칙)."""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                keep = 1 if self.buf[-1:] == SYNC[:1] else 0
                del self.buf[:len(self.buf) - keep]
                return out
            del self.buf[:i]
            if len(self.buf) < 3:
                return out
            n = self.buf[2]
            if n < 4 or n > MAX_FRAME:
                del self.buf[:1]
                self.bad += 1
                continue
            if len(self.buf) < 5 + n:
                return out
            fr = bytes(self.buf[3:3 + n])
            if fr[0] == VERSION and crc16(fr) == self.buf[3 + n] | (self.buf[4 + n] << 8):
                out.append(fr)
                del self.buf[:5 + n]
            else:
                del self.buf[:1]
                self.bad += 1
'''


def pyproto_source(ble=phone.BLE, gestures=phone.GESTURES, servos=SERVOS_YAML, hd1910=HD1910_YAML) -> str:
    """보드에 복사하는 한 파일짜리 규약 모듈(표준 모듈만). 값은 모두 yaml에서 — 같은 yaml이면 글자 하나까지 같다."""
    import pprint

    import yaml
    S = phone.spec(ble, gestures)
    Y = S["Y"]
    fmt = {"u8": "B", "i8": "b", "u16": "H", "i16": "h"}
    msgs = {}
    for name, m in S["messages"].items():
        fl = tuple((n, fmt[t], cnt, phone.SCALE.get(name, {}).get(n, (None,))[0]) for n, t, cnt, _at in m["fields"])
        msgs[name] = (m["type"], m["dir"], fl)
    sv = yaml.safe_load(Path(servos).read_text(encoding="utf-8"))
    hd = yaml.safe_load(Path(hd1910).read_text(encoding="utf-8"))

    def ko(j):
        side, rest = (j[:2], j[2:]) if j[:2] in ("l_", "r_") else ("", j)
        if not side:
            return {"neck_pan": "목 팬", "neck_tilt": "목 틸트"}[j]
        return ("왼 " if side == "l_" else "오른 ") + JOINT_KO[rest]

    servo_ids = {int(r["id"]): (r["joint"], ko(r["joint"])) for r in sorted(sv["joints"], key=lambda r: int(r["id"]))}
    err_bits = {int(v): k for k, v in hd["protocol"]["status_error_bits"].items()}
    pf = lambda v: pprint.pformat(v, width=150, sort_dicts=False)
    head = ('"""생성 파일 — 손으로 고치지 않는다. `python -m sim.v2.fw.gen`이 software/protocol/ble.yaml · gestures.yaml,\n'
            "software/firmware/v2/servos.yaml · hd1910.yaml에서 다시 만든다(tests/test_v2_mobi_tool.py가 대조).\n\n"
            "Mobi v2 폰 ↔ 보드 규약을 파이썬 표준 모듈만으로 — 보드(UNO Q 리눅스 쪽)에 복사해 저장소 없이 쓴다(mobi_console.py).\n"
            "프레임 [ver u8][type u8][seq u16][payload], 선 위에서는 [0xAA][0x55][len u8][프레임][crc16 u16](리틀 엔디언).\n"
            "칸 값의 단위는 폰 쪽(m/s · rad/s · 도 · mV · °C) — sim.v2.fw.phone(가짜 폰)과 같은 해석이다.\n\"\"\"\n")
    body = [
        "import math\nimport struct\n\n",
        f"VERSION = {int(Y['version'])}\n",
        f"SYNC = {bytes(int(b) for b in Y['uart']['sync'])!r}\n",
        f"MAX_FRAME = {int(Y['uart']['max_frame'])}\n",
        f"CRC_POLY = 0x{int(Y['uart']['crc']['poly']):04X}\n",
        f"GESTURE_HASH = 0x{S['gesture_hash']:04X}\n",
        "GATT = " + pf({k: Y["gatt"][k] for k in ("service", "cmd", "state", "event", "info", "name_prefix", "mtu")}) + "\n",
        "# 이름: (번호, 방향, ((칸, struct 형, 개수, 선 위 1이 뜻하는 크기 — None이면 그대로), …))\n",
        "MESSAGES = " + pf(msgs) + "\n",
        "MSG_NAME = {v[0]: k for k, v in MESSAGES.items()}\n",
        "LIMITS = {'B': (0, 255), 'b': (-128, 127), 'H': (0, 65535), 'h': (-32768, 32767)}\n",
        "MODES = " + pf({k: int(v) for k, v in Y["modes"].items()}) + "\n",
        "MODE_NAME = {v: k for k, v in MODES.items()}\n",
        "FLAGS = " + pf({k: 1 << int(v) for k, v in Y["flags"].items()}) + "   # 비트 값\n",
        "EVENTS = " + pf({k: int(v) for k, v in Y["events"].items()}) + "\n",
        "EVENT_NAME = {v: k for k, v in EVENTS.items()}\n",
        "GESTURES = " + pf({k: int(v["id"]) for k, v in S["gestures"].items()}) + "\n",
        "GESTURE_RESULTS = " + pf({int(v): k for k, v in Y["gesture_results"].items()}) + "\n",
        "# 서보 번호 → (관절, 한국어 이름) — servos.yaml\n",
        "SERVOS = " + pf(servo_ids) + "\n",
        "# 서보 답의 ERR 비트 → 이름 — hd1910.yaml protocol.status_error_bits(실물 확인 전)\n",
        "SERVO_ERR_BITS = " + pf(err_bits) + "\n",
    ]
    return head + "".join(body) + PY_CODE


def render_pyproto(path=PY_OUT) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(pyproto_source().encode("utf-8"))
    return path


CONFIG = ROOT / "software" / "firmware" / "v2" / "config.yaml"
CONFIG_OUT = GEN / "config_data.h"
CONFIG_HEAD = "// 생성 파일 — 손으로 고치지 않는다. `python -m sim.v2.fw.gen`이 software/firmware/v2/config.yaml에서 다시 만든다(tests/test_v2_fw_robot.py가 대조).\n"


def config_header(path=CONFIG) -> str:
    """config.yaml → CFG_* 상수. 시간은 µs 정수(주기 · 시간 한도)나 초(float), 각은 rad(°로 적은 값은 바꿔 넣는다)."""
    import math

    import yaml
    Y = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    hz = int(Y["cycle_hz"])
    us = lambda s: f"{int(round(float(s) * 1e6))}u"
    C, B, T, F, M, P, G, I = (Y[k] for k in ("command", "battery", "temp", "fall", "motion", "sit_pose", "gaze", "imu"))
    mount = np.asarray(I["mount"], float)
    assert mount.shape == (3, 3)
    rows = [
        ("CFG_CYCLE_HZ", str(hz), "제어 주기(Hz)"),
        ("CFG_CYCLE_US", f"{1000000 // hz}u", "한 주기(µs)"),
        ("CFG_DT", ff(1.0 / hz), "한 주기(s)"),
        ("CFG_STATE_DIV", str(int(Y["state_div"])), "STATE 프레임: 이만큼의 주기마다"),
        ("CFG_HEALTH_DIV", str(int(Y["health_div"])), "전압 · 온도: 이만큼의 주기마다 서보 하나"),
        ("CFG_SEARCH_DIV", str(int(Y["servo_search"]["every_cycles"])), "빠진 서보 다시 찾기: 이만큼의 주기마다(힘을 넣지 않은 동안만)"),
        ("CFG_SEARCH_BUDGET_US", us(1e-3 * float(Y["servo_search"]["budget_ms"])), "다시 찾기 한 번에 쓰는 버스 시간의 한도"),
        ("CFG_HEARTBEAT_TIMEOUT_US", us(Y["heartbeat_timeout_s"]), "살아 있음 끊김"),
        ("CFG_WALK_TIMEOUT_US", us(Y["walk_timeout_s"]), "WALK 명령 끊김"),
        ("CFG_CMD_VX_MIN", ff(C["vx"][0]), "걷기 명령 한계(m/s · rad/s)"), ("CFG_CMD_VX_MAX", ff(C["vx"][1]), ""),
        ("CFG_CMD_VY_MIN", ff(C["vy"][0]), ""), ("CFG_CMD_VY_MAX", ff(C["vy"][1]), ""),
        ("CFG_CMD_WZ_MIN", ff(C["wz"][0]), ""), ("CFG_CMD_WZ_MAX", ff(C["wz"][1]), ""),
        ("CFG_LEG_P", str(int(Y["gains"]["leg_p"])), "서보 P: 다리(정책이 맡을 때)"),
        ("CFG_ARM_P", str(int(Y["gains"]["arm_p"])), "서보 P: 팔과 목"),
        ("CFG_MOVE_P", str(int(Y["gains"]["move_p"])), "서보 P: 자세를 옮길 때의 다리(일어서기 · 앉기)"),
        ("CFG_D", str(int(Y["gains"]["d"])), "서보 D"),
        ("CFG_BATT_WARN_V", ff(B["warn_v"]), "배터리(V)"), ("CFG_BATT_WALK_MIN_V", ff(B["walk_min_v"]), ""),
        ("CFG_BATT_CUT_V", ff(B["cut_v"]), ""), ("CFG_BATT_HOLD_S", ff(B["hold_s"]), "이만큼 이어서 낮아야 한다(s)"),
        ("CFG_TEMP_LIMIT_C", str(int(T["limit_c"])), "서보 온도(°C)"), ("CFG_TEMP_CLEAR_C", str(int(T["clear_c"])), ""),
        ("CFG_FALL_TILT", ff(math.radians(F["tilt_deg"])), f"넘어짐: 몸통 기울기(rad = {F['tilt_deg']}°)"),
        ("CFG_FALL_HOLD_S", ff(F["hold_s"]), "넘어짐: 이만큼 이어지면(s)"),
        ("CFG_RISE_S", ff(M["rise_s"]), "자세 이동(s)"), ("CFG_SIT_S", ff(M["sit_s"]), ""), ("CFG_SETTLE_S", ff(M["settle_s"]), ""),
        ("CFG_STOP_S", ff(M["stop_s"]), "걷다가 앉을 때 먼저 명령 0으로 서 있는 시간(s)"),
        ("CFG_SIT_HIP_PITCH", ff(P["hip_pitch"]), "앉은 자세(rad)"), ("CFG_SIT_KNEE", ff(P["knee"]), ""), ("CFG_SIT_ANKLE_PITCH", ff(P["ankle_pitch"]), ""),
        ("CFG_BAL_KP", ff(Y["balance"]["kp"]), "자세 이동 · 앉기 동안의 발목 균형 되먹임(rad/rad)"), ("CFG_BAL_KD", ff(Y["balance"]["kd"]), "rad/(rad/s)"),
        ("CFG_BAL_MAX", ff(Y["balance"]["max"]), "더하는 발목 각의 한도(rad)"),
        ("CFG_GAZE_V", ff(math.radians(G["speed_dps"])), "시선 속도 상한(rad/s)"), ("CFG_GAZE_A", ff(math.radians(G["accel_dps2"])), "시선 가속도(rad/s²)"),
        ("CFG_IMU_TAU", ff(I["att_tau_s"]), "자세 필터"), ("CFG_IMU_GATE", ff(I["accel_gate"]), ""),
        ("CFG_GYRO_ZERO_S", ff(I["gyro_zero_s"]), "켤 때 자이로 영점(s)"),
        ("CFG_SIM_POLICY_MS", ff(Y["sim"]["policy_ms"]), "PC 시험에서만: 정책 계산 시간(ms)"),
    ]
    out = [CONFIG_HEAD, "#pragma once\n#include <stdint.h>\n\n"]
    for name, val, note in rows:
        val = f"({val})" if val.startswith("-") else val
        out.append(f"#define {name} {val}" + (f"   // {note}" if note else "") + "\n")
    out.append("\nnamespace fw2 {\n\n// IMU 보드 → 몸통 회전(행 우선)\n" + arr("CFG_IMU_MOUNT", mount, "[9]", per_line=9) + "\n}  // namespace fw2\n")
    return "".join(out)


def render_config(path=CONFIG_OUT, src=CONFIG) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(config_header(src).encode("utf-8"))
    return path


if __name__ == "__main__":
    for p in (render(), render_proto(), render_config(), render_pyproto()):
        print(f"{p.relative_to(ROOT)}: {p.stat().st_size / 1000:.1f} kB")
