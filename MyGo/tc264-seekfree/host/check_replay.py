#!/usr/bin/env python3
"""主机回归对拍脚本：对照实车版 cruise-8-1 与 MyGo 便携控制层的测试与 186 帧实采回放结果。"""

import argparse
import ast
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from zipfile import ZipFile


HOST = Path(__file__).resolve().parent
CONTROL = HOST.parent / "control"
BASELINE = HOST.parents[2] / "field-tests" / "tc264-outer-lap-cruise-8-1"
LEGACY = BASELINE / "hardware-diagnostics" / "route"
FIXTURE = (
    HOST.parents[2] / "field-tests" / "tc264-outer-lap-20261125"
    / "docs" / "diagnostics" / "route-trial" / "node-box-replay" / "fields.npz"
)
SOURCES = [
    CONTROL / name
    for name in ("vision.c", "vision_features.c", "outer_lap.c", "wheel_speed.c")
]


def load_fields(fixture):
    # 直接从 NPZ 压缩包读取未经 pickle 的 NumPy v1 灰度图像数组
    with ZipFile(fixture) as archive:
        image = archive.read("images.npy")
    if image[:8] != b"\x93NUMPY\x01\x00":
        raise ValueError(f"expected a NumPy v1 image array in {fixture}")
    offset = 10 + int.from_bytes(image[8:10], "little")
    header = ast.literal_eval(image[10:offset].decode("ascii"))
    shape = header["shape"]
    if (header["descr"] != "|u1" or header["fortran_order"]
            or len(shape) != 3 or shape[1:] != (120, 96) or shape[0] <= 0):
        raise ValueError(f"expected nonempty C-order uint8 fields of size 120×96 in {fixture}")
    frames = image[offset:]
    if len(frames) != shape[0] * 120 * 96:
        raise ValueError(f"wrong pixel count in {fixture}")
    return shape[0], frames


def compile_c(compiler, work, name, source, portable=False):
    exe = work / (name + (".exe" if os.name == "nt" else ""))
    includes = CONTROL if portable else LEGACY
    args = [compiler, "-std=c11", "-O2", "-I", str(includes)]
    if portable:
        args.extend(["-DPORTABLE_CONTROL", *map(str, SOURCES)])
    subprocess.run([*args, str(source), "-o", str(exe)], check=True, timeout=60)
    return exe


def run(executable, *args):
    return subprocess.check_output(
        [str(executable), *map(str, args)], text=True, timeout=30
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default=os.environ.get("CC"),
                        help="GCC or Clang executable (defaults to CC or a compiler on PATH)")
    parser.add_argument("--fixture", type=Path, default=FIXTURE,
                        help="NPZ archive containing the 120×96 grayscale images")
    args = parser.parse_args()
    compiler = args.cc or shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
    if not compiler:
        parser.error("no GCC or Clang found. Set CC or pass --cc with the compiler path")

    count, frames = load_fields(args.fixture)
    with tempfile.TemporaryDirectory() as directory:
        work = Path(directory)
        # 1. 对比实车 test_control.c 单元测试输出
        legacy_test = LEGACY / "test_control.c"
        portable_test = work / "test_control.c"
        portable_test.write_text(
            legacy_test.read_text(encoding="utf-8").replace(
                '#include "control.h"', '#include "outer_lap.h"', 1
            ), encoding="utf-8"
        )
        previous = run(compile_c(compiler, work, "legacy-test", legacy_test))
        current = run(compile_c(compiler, work, "portable-test", portable_test, portable=True))
        if not previous or previous != current:
            raise SystemExit(f"control-test output differs\nLegacy:\n{previous}\nPortable:\n{current}")
        print(current, end="")

        # 2. 逐帧对比 186 张归档图像的视觉输出、路径指令与轮速闭环状态
        pixels = work / "fields.raw"
        pixels.write_bytes(frames)
        replay = HOST / "replay_fields.c"
        previous = run(compile_c(compiler, work, "legacy-replay", replay), pixels).splitlines()
        current = run(compile_c(compiler, work, "portable-replay", replay, portable=True),
                      pixels).splitlines()
        if len(previous) != count or len(current) != count:
            raise SystemExit(f"expected {count} replay fields, got {len(previous)} legacy and "
                             f"{len(current)} portable fields")
        for index, (old, new) in enumerate(zip(previous, current), start=1):
            if old != new:
                raise SystemExit(f"replay field {index} differs\nLegacy: {old}\nPortable: {new}")
        print(f"PASS {count} archived fields: matching vision, route commands and wheel-loop output")


if __name__ == "__main__":
    main()
