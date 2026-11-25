"""Build a flash-only diagnostic module and verify the Intel HEX, without a probe."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent
DEFAULT_TOOLS = Path(os.environ["TEMP"]) / "wenjie-tas-host-build" / "gpt-compiler"
TOOLS = Path(os.environ.get("TRICORE_TOOLS", str(DEFAULT_TOOLS)))
BASE = 0xA0240000


def hex_bytes(path):
    image = {}
    upper = 0
    ended = False
    for line in path.read_text(encoding="ascii").splitlines():
        packet = bytes.fromhex(line[1:])
        count, addr, kind = packet[0], int.from_bytes(packet[1:3], "big"), packet[3]
        assert line.startswith(":") and len(packet) == count + 5 and sum(packet) % 256 == 0
        assert not ended
        data = packet[4:-1]
        if kind == 4:
            assert count == 2 and addr == 0
            upper = int.from_bytes(data, "big") << 16
        elif kind == 0:
            for index, value in enumerate(data):
                target = upper + addr + index
                assert BASE <= target < BASE + 0x40000 and target not in image
                image[target] = value
        elif kind == 1:
            assert count == addr == 0
            ended = True
        else:
            raise ValueError(f"Unexpected HEX record type {kind}")
    assert ended and min(image) == BASE and max(image) == BASE + len(image) - 1
    return bytes(image[BASE + i] for i in range(len(image)))


if __name__ == "__main__":
    os.chdir(ROOT)
    subprocess.run([sys.executable, "panel.py"], check=True)
    with tempfile.TemporaryDirectory(prefix="wheel-build-") as directory:
        temp = Path(directory)
        def run(tool, *args):
            subprocess.run([str(TOOLS / (tool + ".exe")), *args], check=True)
        run("cc1", "-quiet", "-std=gnu11", "-O2", "-mcpu=tc26xx", "-ffreestanding",
            "-fno-common", "-fno-jump-tables", "-msmall-data=1", "-msmall-const=1",
            "-o", temp / "wheel.s", "wheel.c")
        run("tricore-elf-as", "-mtc161", "-o", temp / "wheel.o", temp / "wheel.s")
        run("tricore-elf-ld", "--mcpu=tc161", "-T", "wheel.ld", "-o", "wheel.elf", temp / "wheel.o")
        run("tricore-elf-objcopy", "-O", "binary", "wheel.elf", temp / "wheel.bin")
        run("tricore-elf-objcopy", "-O", "ihex", "wheel.elf", temp / "wheel.hex")
        # Intel HEX start records are optional. Omit them for a data-only download.
        lines = (temp / "wheel.hex").read_text(encoding="ascii").splitlines()
        Path("wheel.hex").write_bytes(("\n".join(x for x in lines if x[7:9] not in ("03", "05")) + "\n").encode("ascii"))
        image = hex_bytes(Path("wheel.hex"))
        assert image == (temp / "wheel.bin").read_bytes()
        print(json.dumps({"base": hex(BASE), "last": hex(BASE + len(image) - 1),
                          "bytes": len(image), "sha256_bytes": hashlib.sha256(image).hexdigest(),
                          "hex_records_verified": True}, indent=2))
