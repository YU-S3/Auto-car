"""Run the compiled C program on real frames and reproducible image fixtures.
Python generates inputs and checks outputs. It does not implement the detector.
"""

import csv
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
EXE = ROOT / "host/build/vision-replay.exe"
WORK = ROOT / "host/build/vision-validation"
DOC = ROOT / "docs/vision"
REAL = ROOT / "docs/diagnostics/camera-frame-20261123-162118"
H, W = 120, 188
Y, X = np.mgrid[:H, :W]


def road(curve=0, offset=0, gap=None, polarity=1, light=0, gradient=0, extra=None):
    rng = np.random.default_rng(264)
    progress = 1 - Y / (H - 1)
    look = (progress - 0.14) / 0.49
    center = (W - 1) / 2 + offset + curve * look**2
    # Deliberately use the low native intensity scale of the real MT9V034 export.
    width = 2.3 + 4.7 * (1 - progress)
    track = abs(X - center) <= width
    if gap is not None:
        track &= ~((Y >= gap[0]) & (Y <= gap[1]))
    if extra == "distractor":
        track |= (abs(X - 150) <= 7) & (Y > 55) & (Y < 95)
    if extra == "parallel":
        track |= abs(X - (center + 30)) <= width
    background = 7.5 + light + gradient * (1 - Y / (H - 1))
    values = background + 15 * track + rng.normal(0, 0.8, (H, W))
    if polarity < 0:
        values = 32 - values
    return np.clip(np.rint(values), 0, 255).astype(np.uint8)


def run(src, folder, ident, *opts):
    subprocess.run(
        [str(EXE), str(src), str(folder), "--frame-id", str(ident), *opts],
        check=True,
        capture_output=True,
    )
    result = json.loads((folder / "result.json").read_text())
    assert result["frame_id"] == ident
    assert np.array_equal(
        np.asarray(Image.open(src)), np.asarray(Image.open(folder / "gray.png"))
    )
    return result


def check(cond, why):
    if not cond:
        raise AssertionError(why)


def targets(curve, offset):
    return [
        (W - 1) / 2 + offset + curve * ((0.86 - f) / 0.49) ** 2
        for f in (0.86, 0.61, 0.37)
    ]


def draw_sheet(path, groups, columns):
    font_dir = Path("C:/Windows/Fonts")
    title = ImageFont.truetype(str(font_dir / "msyh.ttc"), 20)
    font = ImageFont.truetype(str(font_dir / "msyh.ttc"), 16)
    thumb = (282, 180)
    pad = 15
    label_h = 28
    cols = len(columns)
    sheet = Image.new(
        "RGB",
        (pad + cols * (thumb[0] + pad), 55 + len(groups) * (thumb[1] + label_h + 16)),
        "#fafafa",
    )
    draw = ImageDraw.Draw(sheet)
    for j, name in enumerate(columns):
        draw.text((pad + j * (thumb[0] + pad), 12), name, font=title, fill="#1c2533")
    for i, row in enumerate(groups):
        y = 52 + i * (thumb[1] + label_h + 16)
        for j, (p, label) in enumerate(row):
            x = pad + j * (thumb[0] + pad)
            with Image.open(p) as im:
                sheet.paste(
                    im.convert("RGB").resize(thumb, Image.Resampling.NEAREST), (x, y)
                )
            draw.text((x, y + thumb[1] + 2), label, font=font, fill="#25354a")
    sheet.save(path)


def main():
    if not EXE.exists():
        raise SystemExit("Build host/vision/build.ps1 first.")
    WORK.mkdir(parents=True, exist_ok=True)
    contract = WORK / "core-contract.exe"
    subprocess.run(
        [
            "gcc",
            "-std=c11",
            "-O2",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Isrc/core/vision",
            "src/core/vision/line.c",
            "tests/vision/core_contract.c",
            "-o",
            str(contract.relative_to(ROOT)),
            "-lm",
        ],
        cwd=ROOT,
        check=True,
    )
    subprocess.run([str(contract)], check=True)
    records = []
    results = {}
    folders = {}
    real_png = REAL / "mt9v034-gray.png"
    wire = np.frombuffer(
        (REAL / "com8-frame.bin").read_bytes(), dtype=np.uint8
    ).reshape(120, 189)
    assert not wire[:, -1].any() and np.array_equal(
        wire[:, :188], np.asarray(Image.open(real_png))
    )
    evidence = json.loads((DOC / "camera-samples/source.json").read_text())
    for i, src in enumerate(
        [
            real_png,
            DOC / "camera-samples/room-2.png",
            DOC / "camera-samples/room-3.png",
        ],
        1,
    ):
        folder = (DOC / "replay/real-export") if i == 1 else WORK / f"room-{i}"
        assert (
            hashlib.sha256(np.asarray(Image.open(src)).tobytes()).hexdigest()
            == evidence["frames"][i - 1]["pixels_sha256"]
        )
        result = run(src, folder, i)
        results[f"room-{i}"] = result
        folders[f"room-{i}"] = folder
    rng = np.random.default_rng(6703)
    cases = {
        "straight": road(offset=11),
        "curve-right": road(curve=22),
        "curve-left": road(curve=-22),
        "short-gap": road(curve=8, gap=(73, 77)),
        "long-gap": road(gap=(63, 94)),
        "distractor": road(offset=-8, extra="distractor"),
        "parallel": road(offset=-15, extra="parallel"),
        "shift": road(offset=7, light=18),
        "shadow": road(curve=12, gradient=29),
        "inverted": road(offset=-7, polarity=-1),
        "black": np.zeros((H, W), np.uint8),
        "white": np.full((H, W), 255, np.uint8),
        "flat-gray": np.full((H, W), 11, np.uint8),
        "noise": rng.integers(0, 32, (H, W), dtype=np.uint8),
    }
    # Add a known stripe to the unmodified room background, including its bright objects.
    # This is a hybrid fixture and cannot establish actual track performance.
    mixed = np.array(Image.open(real_png))
    xc = targets(-12, 10)[0] - 12 * ((0.86 - Y / (H - 1)) / 0.49) ** 2
    stripe = np.abs(X - xc) <= (2.3 + 4.7 * Y / (H - 1))
    mixed[stripe] = np.clip(mixed[stripe].astype(int) + 16, 0, 31)
    cases["room-plus-stripe"] = mixed
    # A separate path to the left of the actual object's horizontal edge.
    clear = np.array(Image.open(real_png))
    stripe = np.abs(X - (xc - 50)) <= (2.3 + 4.7 * Y / (H - 1))
    clear[stripe] = np.clip(clear[stripe].astype(int) + 16, 0, 31)
    cases["room-clear-stripe"] = clear
    salted = road(offset=4)
    impulse = rng.random((H, W))
    salted[impulse < 0.015] = 0
    salted[impulse > 0.985] = 31
    cases["salt-and-pepper"] = salted
    for i, (name, pixels) in enumerate(cases.items(), 100):
        source = WORK / f"{name}.png"
        Image.fromarray(pixels).save(source)
        folder = (
            DOC / "replay/synthetic-curve" if name == "curve-right" else WORK / name
        )
        result = run(source, folder, i, "--timestamp-ms", str(1000 + (i - 100) * 40))
        assert (
            result["timestamp_source"] == "supplied"
            and result["timestamp_ms"] == 1000 + (i - 100) * 40
        )
        results[name] = result
        folders[name] = folder
    expectations = {
        "straight": (0, 11),
        "curve-right": (22, 0),
        "curve-left": (-22, 0),
        "short-gap": (8, 0),
        "distractor": (0, -8),
        "shift": (0, 7),
        "shadow": (12, 0),
        "inverted": (0, -7),
        "room-clear-stripe": (-12, -40),
        "salt-and-pepper": (0, 4),
    }
    for name, result in results.items():
        for row in result["methods"]:
            mode = row["method"]
            err = None
            if not row["path_valid"]:
                assert all(
                    row[k] is None
                    for k in (
                        "near",
                        "mid",
                        "far",
                        "lateral_px",
                        "heading_deg",
                        "lookahead_px",
                        "curvature_per_px",
                    )
                )
            real = name in ("room-1", "room-2", "room-3")
            if real:
                check(not row["path_valid"], (name, mode, row))
            if name in ("black", "white", "flat-gray"):
                check(
                    not row["image_valid"] and not row["path_valid"], (name, mode, row)
                )
            if name in ("noise", "long-gap", "parallel"):
                check(not row["path_valid"], (name, mode, row))
            if name == "room-plus-stripe" and mode in ("fixed", "local"):
                check(
                    row["status"] == "side_exit" and row["side_exit"]["right"],
                    (name, mode, row),
                )
            # A fixed sensor-scale threshold need not transfer across exposures.
            required = name in expectations and (
                name not in ("shift", "shadow")
                or mode == "local"
                or (name == "shift" and mode == "otsu")
            )
            if required:
                check(row["path_valid"], (name, mode, row))
            if name in expectations and row["path_valid"]:
                want = targets(*expectations[name])
                err = max(
                    abs(row[k][0] - v) for k, v in zip(("near", "mid", "far"), want)
                )
                check(err <= 3, (name, mode, err))
                check(
                    row["polarity"] == ("dark" if name == "inverted" else "bright"),
                    (name, mode, row),
                )
                curve, _ = expectations[name]
                if curve:
                    check(
                        row["heading_deg"] * curve > 0
                        and row["curvature_per_px"] * curve > 0,
                        (name, mode, row),
                    )
                else:
                    check(abs(row["heading_deg"]) < 2, (name, mode, row))
                if name == "short-gap":
                    check(row["status"] == "short_gap", (name, mode, row))
            if name == "shift" and mode == "fixed":
                check(not row["path_valid"], (name, mode, row))
            records.append(
                dict(
                    scene=name,
                    source="camera"
                    if real
                    else "hybrid"
                    if name in ("room-plus-stripe", "room-clear-stripe")
                    else "synthetic",
                    method=mode,
                    polarity=row["polarity"],
                    status=row["status"],
                    image_valid=row["image_valid"],
                    path_valid=row["path_valid"],
                    confidence=row["confidence"],
                    lateral_px=row["lateral_px"],
                    heading_deg=row["heading_deg"],
                    curvature_per_px=row["curvature_per_px"],
                    max_target_error_px=round(err, 3) if err is not None else None,
                    elapsed_ms=row["elapsed_ms"],
                )
            )
    # Exercise the public switches and reject an unsupported image without fabricating a frame.
    for opt, expected in [("bright", False), ("dark", True)]:
        rr = run(
            WORK / "inverted.png",
            WORK / f"forced-{opt}",
            88,
            "--polarity",
            opt,
            "--method",
            "otsu",
        )
        check(
            len(rr["methods"]) == 1 and rr["methods"][0]["path_valid"] == expected,
            (opt, rr),
        )
    tiny = WORK / "tiny.png"
    Image.new("L", (8, 8)).save(tiny)
    check(
        subprocess.run(
            [str(EXE), str(tiny), str(WORK / "tiny")], capture_output=True
        ).returncode
        != 0,
        "tiny image",
    )
    with (DOC / "replay/validation.csv").open("w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(f, records[0])
        wr.writeheader()
        wr.writerows(records)
    orig = folders["room-1"]
    curve = folders["curve-right"]
    draw_sheet(
        DOC / "replay/comparison.png",
        [
            [
                (orig / "contrast.png", "车载实拍 · 室内"),
                *(
                    (orig / f"{m}-binary.png", f"前景 {r['foreground_fraction']:.1%}")
                    for m, r in zip(
                        ("fixed", "otsu", "local"), results["room-1"]["methods"]
                    )
                ),
            ],
            [
                (curve / "contrast.png", "合成 · 右弯（已知几何）"),
                *(
                    (curve / f"{m}-overlay.png", f"方向 {r['heading_deg']:+.1f}°")
                    for m, r in zip(
                        ("fixed", "otsu", "local"), results["curve-right"]["methods"]
                    )
                ),
            ],
        ],
        ["输入（拉伸预览）", "固定阈值", "Otsu", "局部阈值"],
    )
    selected = [
        ("short-gap", "短断线"),
        ("long-gap", "长断线"),
        ("distractor", "偏离主线的亮块"),
        ("parallel", "两条竞争线"),
        ("shadow", "光照渐变"),
        ("noise", "纯噪声"),
    ]
    draw_sheet(
        DOC / "replay/edge-cases.png",
        [
            [
                (
                    folders[name] / "local-overlay.png",
                    title + " · " + results[name]["methods"][2]["status"],
                )
                for name, title in selected[i : i + 3]
            ]
            for i in (0, 3)
        ],
        ["合成验证 / 局部阈值", "合成验证 / 局部阈值", "合成验证 / 局部阈值"],
    )
    mix = folders["room-clear-stripe"]
    draw_sheet(
        DOC / "replay/real-texture-test.png",
        [
            [
                (orig / "contrast.png", "原样实拍 · 室内"),
                (mix / "contrast.png", "同图添加已知几何的亮线"),
                (mix / "local-overlay.png", "局部阈值 · 仅验证已添加的线"),
            ]
        ],
        ["原始背景", "半合成输入", "C 检测结果"],
    )
    print(
        f"PASS: {len(results)} scenes, {len(records)} method results, forced polarity, invalid size and C stride/geometry contract."
    )
    for name in ("room-1", "curve-right", "parallel", "shift", "shadow"):
        print(
            name,
            [
                (r["method"], r["status"], r["elapsed_ms"])
                for r in results[name]["methods"]
            ],
        )


if __name__ == "__main__":
    main()
