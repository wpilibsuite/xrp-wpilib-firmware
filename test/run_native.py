#!/usr/bin/env python3
"""Run native firmware regression tests with sanitizers."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

root = Path(__file__).resolve().parent.parent
compiler = shlex.split(os.environ.get("CXX", "g++"))
flags = [
    "-std=c++17", "-g", "-O1", "-Wall", "-Wextra", "-Werror",
    "-fsanitize=address,undefined,float-cast-overflow",
    "-fno-sanitize-recover=all", "-fno-omit-frame-pointer",
    "-I" + str(root / "test/native/stubs"), "-I" + str(root / "include"),
]
with tempfile.TemporaryDirectory(prefix="xrp-native-tests-") as build_dir:
    for test in sorted((root / "test/native").glob("*_test.cpp")):
        suite = test.stem.removesuffix("_test")
        executable = str(Path(build_dir) / suite)
        # Header-only tests have no matching implementation file.
        source = root / "src" / (suite + ".cpp")
        command = compiler + flags + [str(test)]
        if source.is_file():
            command.append(str(source))
        if suite == "debug_log":
            command.append(str(root / "src/debug_log_usb.cpp"))
        command += ["-o", executable]
        subprocess.run(command, check=True)
        subprocess.run([executable], check=True)
