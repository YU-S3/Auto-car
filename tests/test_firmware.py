"""Exercise the main TC264 project with the Release macros from ADS."""
import csv
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

PROJECT = Path(__file__).resolve().parents[1] / "firmware" / "tc264"


class FirmwareTests(unittest.TestCase):
    def test_ads_layout(self):
        self.assertEqual(ET.parse(PROJECT / ".project").findtext("name"), PROJECT.name)
        self.assertTrue((PROJECT.parent / "libraries").is_dir())
        config = ET.parse(PROJECT / ".cproject")
        self.assertIn("${workspace_loc:/tc264}/Release",
                      [b.get("buildPath") for b in config.iter("builder")])

    def build_run(self, source):
        if not shutil.which("gcc"):
            self.skipTest("GCC required for host regression")
        release = ET.parse(PROJECT / ".cproject").find(".//configuration[@name='Release']")
        self.assertIsNotNone(release)
        flags = ["-D" + e.get("value") for e in release.iter("listOptionValue")
                 if e.get("value", "").startswith("MYGO_")]
        self.assertIn("-DMYGO_FAST_PLAN_MODE=4", flags)
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "check.exe"
            subprocess.run(["gcc", "-std=c11", "-O2", *flags, "-Icontrol", "-Iapp", "-Iboard",
                            source, *sorted(Path(PROJECT / "control").glob("*.c")), "-lm", "-o", exe],
                           cwd=PROJECT, check=True)
            return subprocess.check_output([exe], cwd=PROJECT, text=True, timeout=30)

    def test_fast_route(self):
        self.build_run("host/test_fast_route.c")

    def test_sensor_guard(self):
        self.build_run("host/test_sensor_guard.c")

    def test_steps(self):
        with (PROJECT.parent / "steps-v37.csv").open(encoding="utf-8-sig") as f:
            expected = list(csv.DictReader(f))
        lines = self.build_run("host/dump_steps.c").splitlines()
        self.assertEqual(len(lines), len(expected))
        total = 0
        for step, (line, row) in enumerate(zip(lines, expected), 1):
            total += int(row["dist_mm"])
            self.assertEqual(int(row["step"]), step)
            self.assertEqual(int(row["cumulative_mm"]), total)
            self.assertEqual(line.split(","), [row[k] for k in (
                "action", "expected_ports", "forbidden_ports", "target_heading_mdeg", "dist_mm")], step)
