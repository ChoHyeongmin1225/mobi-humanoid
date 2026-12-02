"""보드에 올릴 스케치가 컴파일되는가(단계 4-1, 사용자 2026-11-25 "해당 pc에서 패키지 다운받아 확인해").

- 펌웨어 코어는 PC에서는 g++ 기본 표준으로 빌드하지만 OpenCR 보드 패키지는 `-std=gnu++11`이다 → 코어를 gnu++11로도 문법 검사한다(빠르다, 도구 필요 없음).
- 두 스케치의 실제 컴파일은 arduino-cli와 보드 패키지(vendor/tools/arduino, 저장소 밖)가 있을 때만 한다(느리다. 없으면 건너뛴다).
"""
from __future__ import annotations

import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
CLI = ROOT / "vendor/tools/arduino/cli/arduino-cli"


def test_core_is_valid_gnupp11():
    """OpenCR 보드 패키지의 표준(gnu++11)으로 코어 전체가 문법 검사를 넘는다 — capi.cpp는 보드에서 빠진다(ARDUINO)."""
    gxx = shutil.which("g++")
    if not gxx:
        pytest.skip("g++ 없음")
    src = sorted(str(p) for p in (ROOT / "software/firmware/core").glob("*.cpp"))
    r = subprocess.run([gxx, "-std=gnu++11", "-fsyntax-only", "-Wall", "-Wextra", "-Werror", "-fno-exceptions", "-fno-rtti", "-DARDUINO=10800",
                        f"-I{ROOT / 'firmware'}", *src], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr[-3000:]


def test_sketches_do_not_use_missing_names():
    """컴파일하지 않고 썼던 첫 판의 틀린 이름이 돌아오지 않게(보드 패키지에 없는 것들)."""
    opencr = (ROOT / "software/firmware/opencr/opencr.ino").read_text(encoding="utf-8")
    code = "\n".join(l.split("//")[0] for l in opencr.splitlines())
    assert "BDPIN_DXL_DIR" not in code and "drv_dxl_tx_enable(TRUE)" in code and "drv_dxl_tx_enable(FALSE)" in code
    assert "gyroRaw" not in code and "gyroData" in code and "imuDev.begin(IMU_HZ)" in code     # 영점 뺀 자이로, 1 kHz
    assert not re.search(r"\bSerial\.write\(", code) and "CDC_Itf_Write" in code                 # USB는 기다리지 않는 쓰기
    ble = (ROOT / "software/firmware/ble_bridge/ble_bridge.ino").read_text(encoding="utf-8")
    code = "\n".join(l.split("//")[0] for l in ble.splitlines())
    assert "#include <BLE.h>" in code and "NimBLEDevice" not in code
    assert "BLEPermission::WriteEncrypted" in code and "BLEPermission::ReadEncrypted" in code
    for notify_only in ("BLE_UUID_STATE", "BLE_UUID_EVENT"):                                     # 읽기 속성이 없으면 읽기 권한도 없어야 등록된다(라이브러리 검사)
        line = next(l for l in code.splitlines() if notify_only in l)
        assert "BLEPermission::None" in line


@pytest.mark.slow
def test_sketches_compile_with_arduino_cli():
    """OpenCR(보드 패키지 1.5.3)과 XIAO ESP32S3(esp32 4.0.0)로 컴파일된다. 프로그램 크기가 보드 용량 안이다."""
    if not CLI.exists():
        pytest.skip("arduino-cli 없음(firmware/README.md의 '컴파일 도구 받기')")
    r = subprocess.run(["bash", str(ROOT / "software/firmware/build_sketches.sh")], capture_output=True, text=True, timeout=3000)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-2000:]
    sizes = [int(x) for x in re.findall(r"Sketch uses (\d+) bytes", r.stdout)]
    limits = [int(x) for x in re.findall(r"Maximum is (\d+) bytes", r.stdout)]
    assert len(sizes) == 2 and sizes[0] < 0.8 * limits[0] and sizes[1] < 0.8 * limits[1], r.stdout
