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
    "vendor/robotis/OpenCR_REVH.step": {
        "page": "https://github.com/ROBOTIS-GIT/OpenCR-Hardware/tree/4c56093c5a/Layout",
        "direct": "https://raw.githubusercontent.com/ROBOTIS-GIT/OpenCR-Hardware/4c56093c5a/Layout/OpenCR_REVH.step",
        "sha256": "1fdbbb882216cc011a3cd038fc56abe5525135bec9c77a5e5ff5066c85e7b484",
        "what": "OpenCR 1.0 REV H 부품 포함 STEP(ROBOTIS-GIT/OpenCR-Hardware, 커밋 4c56093c5a, 2020-05-20)",
    },
}
USER_AGENT = "Mozilla/5.0 (X11; Linux x86_64) phone-humanoid-cad"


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
