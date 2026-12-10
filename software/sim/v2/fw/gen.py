"""v2 펌웨어 코어가 쓰는 생성 헤더(software/firmware/v2/gen/)를 뽑는다.

    python -m sim.v2.fw.gen                          # 둘 다 쓴다
    render(path)                                     # 정책 헤더를 다른 자리에(시험이 임시 폴더에 만들어 저장소의 헤더와 대조)
    render_proto(path)                               # 프로토콜 헤더를 다른 자리에

- policy_data.h: software/sim/v2/policy/policy.{npz,json}(내보낸 정책)에서
- proto_gen.h: software/protocol/ble.yaml · gestures.yaml(폰과의 규약)에서 — v1 헤더(software/firmware/gen/proto_gen.h)와 같은 상수에
  칸마다의 자리(OFS_<메시지>_<칸>)를 더했다. 읽는 법은 phone.spec() 하나(가짜 폰과 같은 해석)

헤더에 넣는 것: 크기 · 관절 열거(policy.json `joints` 순서) · 다리(행동) · 팔과 목(몸짓) 관절의 색인 · 서기 자세 · 행동 배율 ·
정규화 값(평균, 1 / (표준편차 + eps)) · 층마다의 가중치(행 우선, [출력][입력]) · 치우침 · 실행 이름 · 체크포인트 · npz의 sha256.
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


def arr(name: str, values, dims: str, ctype: str = "float", per_line: int = 8) -> str:
    flat = np.asarray(values).reshape(-1)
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
    enum = [f"J_{j.upper()}" for j in J]
    out = [HEAD,
           f"// 정책: {S['run']} / {S['ckpt']} (몸 {S['body']} · 조건 {S['profile']})\n",
           f"// policy.npz sha256 {sha}\n",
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
           "\n// 층: y = W x + b (W는 [출력][입력], 행 우선)\n"]
    dims = [("POL_H0", "POL_NOBS"), ("POL_H1", "POL_H0"), ("POL_H2", "POL_H1"), ("POL_NA", "POL_H2")]
    for i, (o, n) in enumerate(dims):
        out.append(arr(f"POL_W{i}", W[i], f"[{o}][{n}]"))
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


if __name__ == "__main__":
    for p in (render(), render_proto()):
        print(f"{p.relative_to(ROOT)}: {p.stat().st_size / 1000:.1f} kB")
