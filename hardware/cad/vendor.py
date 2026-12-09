"""제조사 공식 파일 받기·확인. 저장소에는 넣지 않는다(.gitignore) — 라이선스가 ROBOTIS 쪽이다.

    python -m cad.vendor fetch    # 없는 파일만 받고 sha256을 확인
    python -m cad.vendor check    # 있는 파일의 sha256만 확인

ROBOTIS 다운로드 페이지(download.php?no=…)는 자바스크립트로 Dropbox 주소로 넘긴다. 그래서 받을 때는
그 Dropbox 주소(direct)를 쓰고, 출처로는 ROBOTIS 페이지(page)를 적는다. 2026-11-10에 받은 파일 기준.
"""
from __future__ import annotations

import hashlib
import sys
import urllib.request
from pathlib import Path

from cad import ROOT

FILES = {
    "vendor/robotis/XL430-W250.step": {
        "page": "https://www.robotis.com/service/download.php?no=773",
        "direct": "https://www.dropbox.com/s/wpy20ym8g1wvgbx/XL-430_new.stp?dl=1",
        "sha256": "5eeefe74bed670f70e993e103beab1d25e7bf2b9b297a7923066d96db550f2a1",
        "what": "XL430-W250 (New) STEP — e-manual Drawings 표, 파일 안 이름 DC11_A01_DUMMY_ASM(Creo, 2021-12-22)",
    },
    "vendor/robotis/XL430-W250_drawing.pdf": {
        "page": "https://www.robotis.com/service/download.php?no=772",
        "direct": "https://www.dropbox.com/s/j4uzfinaxd2vjws/XL-430_new.pdf?dl=1",
        "sha256": "17df547295dcb57c3b994d659b40fe6cdd8a947c0cb18f0ccf6f61c5c8549fe3",
        "what": "XL430-W250 (New) 도면 PDF(2018-03-24, FOR REFERENCE ONLY)",
    },
    "vendor/robotis/XL430_XC430_inertia.pdf": {
        "page": "https://www.robotis.com/service/download.php?no=2134",
        "direct": "https://www.dropbox.com/s/25riyh4t1lpjoz0/XL430%2CXC430%20Moment%20of%20Inertia.pdf?dl=1",
        "sha256": "b129bab31658f3c7018fb37b7b74240e1e0bf82ddec6475bab521500c9935c86",
        "what": "XL430·XC430 관성 모멘트(참고용, 2023-02) — 단계 3 시뮬에서 쓴다",
    },
    "vendor/robotis/XM430-W350.step": {
        "page": "https://www.robotis.com/service/download.php?no=158",
        "direct": "https://www.dropbox.com/scl/fi/5h3gp05sd9kjgtma5nuw1/XM_H-430_idler.stp?rlkey=09db2f2uz3b9lkacbp31tsu6r&dl=1",
        "sha256": "7ff4e39475245d5c1fc4f703e9241fca1a09d57aed920274498dbe2cd5e31e22",
        "what": "XM430/XH430 (idler) STEP — e-manual XM430-W350 Drawings 표, 파일 안 이름 XM_H-430_IDLER_ASM",
    },
    "vendor/robotis/XM430-W350_drawing.pdf": {
        "page": "https://www.robotis.com/service/download.php?no=157",
        "direct": "https://www.dropbox.com/s/ytwcjx54iti4j4b/XM%2CH-430_idler.pdf?dl=1",
        "sha256": "dc51987999be9a3e7605b60b9fdc4d832d9dd905c1c5a4b9be7980e7f1da4e7e",
        "what": "XM430/XH430 (HINGE) 도면 PDF(2019-03-19, FOR REFERENCE ONLY)",
    },
    "vendor/robotis/XC430-W240_drawing.pdf": {
        "page": "https://www.robotis.com/service/download.php?no=1690",
        "direct": "https://www.dropbox.com/s/bd23u2maheybedu/XC-430_idle.pdf?dl=1",
        "sha256": "39f75738db28983d7a93accdd4e49f02e84e8ce87c4ec326a1b96f6ecafba5b4",
        "what": "XC430 도면 PDF(2019-03-07, FOR REFERENCE ONLY) — e-manual XC430-W240 Drawings 표. 단계 5-1에서 받아 무릎 브래킷을 대조(SPEC 12장 14)",
    },
    "vendor/robotis/XC430-W240.step": {
        "page": "https://www.robotis.com/service/download.php?no=1691",
        "direct": "https://www.dropbox.com/s/ydalxr003c145lb/XC-430_idle.stp?dl=1",
        "sha256": "0d25036cde54063ffdbd9a0644be8dc6e047de46d2aa8e9c0a2dfbd5453a3499",
        "what": "XC430 (idler) STEP — 파일 안 이름 DC11_B01_DUMMY_ASM(Creo, 2019-03-08). 몸체·혼·아이들러·황동 인서트가 따로 든 솔리드 32개",
    },
    "vendor/pololu/big-pushbutton-power-switch-with-reverse-voltage-protection.step": {
        "page": "https://www.pololu.com/product/2813/resources",
        "direct": "https://www.pololu.com/file/0J1405/big-pushbutton-power-switch-with-reverse-voltage-protection.step",
        "sha256": "89dceed662b33acde2cf32cef641e73ba3a7763c03d66824b471639f7bcb5de8",
        "what": "Pololu Big Pushbutton Power Switch with Reverse Voltage Protection(#2812·#2813 공용) STEP — 한 덩어리 20.32 × 25.4 × 3.96(2026-11-13 받음, SPEC v1.17)",
    },
    "vendor/pololu/big-pushbutton-power-switch-with-reverse-voltage-protection-dimension-diagram.pdf": {
        "page": "https://www.pololu.com/product/2813/resources",
        "direct": "https://www.pololu.com/file/0J1102/big-pushbutton-power-switch-with-reverse-voltage-protection-dimension-diagram.pdf",
        "sha256": "40a8f0a8a0b1ef78497fe441352f1bbb7e2d274ef684e305ee52a1b743516482",
        "what": "같은 모듈 치수 도면(2016-01-12, 기판 psw03b): 20.3 × 25.4, 기판 1.57, 부품 2.4·버튼 1.9, 큰 구멍 Ø2.18 4개·작은 구멍 Ø1.02 16개",
    },
    "vendor/pololu/big-pushbutton-power-switch-block-diagram.pdf": {
        "page": "https://www.pololu.com/product/2813/resources",
        "direct": "https://www.pololu.com/file/0J1070/big-pushbutton-power-switch-block-diagram.pdf",
        "sha256": "86b9f5c30cc57d70d358d30f07c51c5f6ffb982e51061bc94fcb0b81386978ac",
        "what": "같은 모듈 블록 다이어그램과 ON·OFF·CTRL 입력 구조(OFF: 10 kΩ 직렬 + 10 kΩ을 GND로, 트랜지스터 베이스)",
    },
    "vendor/robotis/OpenCR_REVH.step": {
        "page": "https://github.com/ROBOTIS-GIT/OpenCR-Hardware/tree/4c56093c5a/Layout",
        "direct": "https://raw.githubusercontent.com/ROBOTIS-GIT/OpenCR-Hardware/4c56093c5a/Layout/OpenCR_REVH.step",
        "sha256": "1fdbbb882216cc011a3cd038fc56abe5525135bec9c77a5e5ff5066c85e7b484",
        "what": "OpenCR 1.0 REV H 부품 포함 STEP(ROBOTIS-GIT/OpenCR-Hardware, 커밋 4c56093c5a, 2020-05-20)",
    },
    "vendor/seeed/seeed-studio-xiao-esp32s3-3d_model.zip": {
        "page": "https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/",
        "direct": "https://files.seeedstudio.com/wiki/SeeedStudio-XIAO-ESP32S3/res/seeed-studio-xiao-esp32s3-3d_model.zip",
        "sha256": "0d552ed2cc7359ea132601f4f7fe2c9d816e2dfe4f58f6463e83f84a901d3650",
        "what": "Seeed XIAO ESP32S3 공식 3D 모델 묶음(zip 안 'XIAO-ESP32S3 v2.step', 2023-05-27) — params torso_parts.xiao를 잰 파일"
                "(2026-11-14 받음, python -m cad.bought measure가 다시 견준다)",
    },
    "vendor/feetech/HD-1910-C001.step": {
        "page": "https://ftservo.github.io/ftservo-wiki/en/products/models/hd-1910-c001/main/",
        "direct": "https://ftservo.github.io/ftservo-wiki/en/products/models/hd-1910-c001/images/HD-1910-C001-20260902.stp",
        "sha256": "80f956c93e65bd091f49888c4178dc5c4fbf3049cea2a1449085f5e68088c5a2",
        "what": "FEETECH HD-1910-C001 STEP(FEETECH 위키, 20260902) — 파일 안 이름은 HL-2915-C002-20260409_ASM이지만 치수는 HD-1910 도면과 같다"
                "(몸체 20 × 34 × 23, 혼까지 29). v2 서보(2026-12-09 받음) — cad.v2.hd1910의 겉모양을 견주는 파일",
    },
}
# 로그인해야 받을 수 있어 fetch가 받지 못하는 파일(사용자가 받아 준 것). 있으면 sha256을 확인하고, 없어도 check는 실패로 치지 않는다 — 잰 값은 params에 있다
MANUAL = {
    "vendor/grabcad/ip2369-charging-module-1/3D_PCB1_2025-12-28.step": {
        "page": "https://grabcad.com/library/ip2369-charging-module-1",
        "sha256": "e3a6c9fc5e5c92f0bd9357d8f5e5aa1a4b6b9672e1b4a51ca91272fc9dee8cd5",
        "what": "IP2369 충전 모듈 모델(GrabCAD 이용자가 EasyEDA Pro로 그려 내보낸 STEP, 2025-12-28) — 묶음 ip2369-charging-module-1.snapshot.3.zip 안의 파일. "
                "params torso_parts.charger.model을 잰 파일(2026-11-14 사용자가 받아 줌). 제조사 자료가 아니다",
    },
}
USER_AGENT = "Mozilla/5.0 (X11; Linux x86_64)"            # 프로젝트 이름을 바깥 요청에 넣지 않는다


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def check() -> bool:
    ok = True
    for rel, meta in FILES.items():
        p = ROOT / rel
        if not p.exists():
            print(f"없음  {rel}")
            ok = False
            continue
        good = sha256(p) == meta["sha256"]
        ok &= good
        print(f"{'맞음' if good else '다름'}  {rel}")
    for rel, meta in MANUAL.items():
        p = ROOT / rel
        if not p.exists():
            print(f"없음(손으로 받기)  {rel} ← {meta['page']}")
            continue
        good = sha256(p) == meta["sha256"]
        ok &= good
        print(f"{'맞음' if good else '다름'}  {rel}")
    return ok


def fetch() -> bool:
    for rel, meta in FILES.items():
        p = ROOT / rel
        if p.exists():
            continue
        p.parent.mkdir(parents=True, exist_ok=True)
        print(f"받는 중 {rel} ← {meta['page']}")
        req = urllib.request.Request(meta["direct"], headers={"User-Agent": USER_AGENT})
        with urllib.request.urlopen(req, timeout=60) as r, open(p, "wb") as f:
            f.write(r.read())
    return check()


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "check"
    ok = {"fetch": fetch, "check": check}[cmd]()
    sys.exit(0 if ok else 1)
