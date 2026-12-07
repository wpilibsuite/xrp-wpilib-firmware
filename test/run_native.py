#!/usr/bin/env python3
"""Run host regression tests with sanitizers and the installed BTstack headers."""
import os
from pathlib import Path
import shlex
import runpy
import subprocess
import tempfile

root = Path(__file__).resolve().parent.parent
framework = Path(os.environ.get(
    "ARDUINO_PICO_DIR",
    str(Path.home() / ".platformio/packages/framework-arduinopico"),
))
btstack = framework / "pico-sdk/lib/btstack/src"
if not (btstack / "l2cap.h").exists():
    raise SystemExit("Run 'pio run' first, or set ARDUINO_PICO_DIR to the Arduino-Pico framework directory.")

compiler = shlex.split(os.environ.get("CXX", "g++"))
flags = [
    "-std=c++17", "-g", "-O1", "-Wall", "-Wextra", "-Werror",
    "-fsanitize=address,undefined,float-cast-overflow",
    "-fno-sanitize-recover=all", "-fno-omit-frame-pointer",
    "-I" + str(root / "test/native/stubs"), "-I" + str(root / "include"),
]
suites = {
    "debug_log": [],
    "identify_led": [],
    "input_voltage": ["src/input_voltage.cpp"],
    "protocol": ["src/wpilib_protocol.cpp", "src/byteutils.cpp", "src/watchdog.cpp",
                 "src/XRPServo.cpp"],
    "config": ["src/config.cpp"],
    "transport": ["src/bluetooth_transport.cpp", "src/main.cpp", "src/config.cpp",
                  "src/wpilib_protocol.cpp", "src/byteutils.cpp", "src/watchdog.cpp",
                  "src/input_voltage.cpp", "src/status_file.cpp"],
}
for test in sorted((root / "test/native").glob("*_test.cpp")):
    suite = test.stem.removesuffix("_test")
    source = f"src/{suite}.cpp"
    suites.setdefault(suite, [source] if (root / source).is_file() else [])

with tempfile.TemporaryDirectory(prefix="xrp-native-tests-") as build_dir:
    for suite, sources in suites.items():
        extra_flags = []
        if suite == "transport":
            extra_flags = ["-DENABLE_BLE", "-isystem", str(btstack),
                           "-isystem", str(framework / "include/rp2040")]
        executable = str(Path(build_dir) / suite)
        command = compiler + flags + extra_flags + [
            str(root / ("test/native/" + suite + "_test.cpp")),
            *(str(root / source) for source in sources),
            str(root / "src/debug_log.cpp"), str(root / "src/debug_log_usb.cpp"),
            "-o", executable,
        ]
        subprocess.run(command, check=True)
        subprocess.run([executable], check=True)

# Compile the same patched BTstack source used by the firmware. Unused radio
# functions are discarded by the linker.
patches = runpy.run_path(str(root / "tools/btstack_overrides.py"))
with tempfile.TemporaryDirectory(prefix="xrp-btstack-tests-") as build_dir:
    flags = shlex.split(os.environ.get("CC", "gcc")) + [
        "-std=c11", "-g", "-O1", "-Wall", "-Wextra",
        "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
        "-fno-omit-frame-pointer", "-ffunction-sections", "-fdata-sections",
        "-Wl,--gc-sections", "-DENABLE_BLE", "-DENABLE_CLASSIC",
        "-I" + build_dir, "-isystem", str(btstack),
        "-isystem", str(framework / "include/rp2040"),
        str(btstack / "btstack_linked_list.c"), str(btstack / "btstack_util.c"),
    ]
    for suite, source, patch in [("l2cap_cid", "l2cap.c", "patch_l2cap"),
                                 ("sm_confirmation", "ble/sm.c", "patch_sm")]:
        generated = Path(build_dir) / Path(source).name
        generated.write_text(patches[patch]((btstack / source).read_text()))
        executable = str(Path(build_dir) / suite)
        subprocess.run(flags + [root / f"test/native/{suite}_test.c",
                                "-o", executable], check=True)
        subprocess.run([executable], check=True)
