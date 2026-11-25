"""Create 188x120 views of attributed public inputs, then run the compiled C detector.

Geometry and labels in views.json were selected on source images. No detector
outputs are used to choose a reference line or to warp a view.
"""

import csv
import hashlib
import html
import json
from pathlib import Path
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

from validate import DOC, EXE, H, W, draw_sheet

SOURCES = DOC / "public-samples"
OUT = DOC / "replay/public"
TARGET_Y = np.array([0.86, 0.61, 0.37]) * (H - 1)
CORNERS = np.array([[0, 0], [W - 1, 0], [W - 1, H - 1], [0, H - 1]], dtype=float)


def corners(case):
    if "box" in case:
        x0, y0, x1, y1 = case["box"]
        return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], dtype=float)
    if "view" not in case:
        return CORNERS
    near, far, nw, fw = case["view"]
    near, far = np.array(near), np.array(far)
    dx, dy = far - near
    right = np.array([-dy, dx]) / np.hypot(dx, dy)
    return np.array(
        [far - fw * right, far + fw * right, near + nw * right, near - nw * right]
    )


def homography(quad):
    # Coordinates on both sides are pixel centres, beginning at (0, 0).
    rows = []
    for (x, y), (u, v) in zip(CORNERS, quad):
        rows.extend(
            [[x, y, 1, 0, 0, 0, -u * x, -u * y], [0, 0, 0, x, y, 1, -v * x, -v * y]]
        )
    return np.append(np.linalg.solve(rows, quad.ravel()), 1).reshape((3, 3))


def read_source(spec):
    p = SOURCES / "originals" / spec["file"]
    data = p.read_bytes()
    if hashlib.sha256(data).hexdigest() != spec["sha256"]:
        raise ValueError(f"Source checksum mismatch: {p}")
    if p.suffix == ".bin":
        return Image.fromarray(np.frombuffer(data, dtype=np.uint8).reshape(H, W))
    with Image.open(p) as im:
        return im.convert("RGB")


def prepare(case, source, matrix):
    gray = source.convert("L")
    if "box" in case or "view" in case:
        # Pillow takes coordinates relative to the pixel edge.
        shift = np.array([[1, 0, 0.5], [0, 1, 0.5], [0, 0, 1]])
        edges = shift @ matrix @ np.linalg.inv(shift)
        coeff = (edges / edges[2, 2]).ravel()[:8]
        gray = gray.transform(
            (W, H), Image.Transform.PERSPECTIVE, coeff, Image.Resampling.BILINEAR
        )
    variant = case.get("variant")
    if variant == "dim_blur":
        gray = gray.filter(ImageFilter.GaussianBlur(1.0)).point(
            lambda x: round(7 + 0.43 * x)
        )
    if variant == "five_bit":
        gray = gray.point(lambda x: round(x * 31 / 255))
    return gray


def reference(case, matrix):
    if "marked_centres" in case:
        marks = np.column_stack((case["marked_centres"], np.ones(3)))
        p = marks @ np.linalg.inv(matrix).T
        xy = (p[:, :2] / p[:, 2:])[::-1]
        return np.interp(TARGET_Y, xy[:, 1], xy[:, 0])
    if "line" not in case:
        return None
    p, q = [[*xy, 1] for xy in case["line"]]
    # The equation of the marked source line in output pixel coordinates.
    a, b, c = matrix.T @ np.cross(p, q)
    return -(b * TARGET_Y + c) / a


def contrast(gray, ref):
    # Independent foreground polarity check at the three labelled target rows.
    img = np.asarray(gray)
    deltas = []
    for y, x in zip(TARGET_Y, ref):
        x, y = round(x), round(y)
        row = img[y]
        flank = np.r_[row[x - 16 : x - 10], row[x + 11 : x + 17]]
        deltas.append(float(np.median(row[x - 1 : x + 2]) - np.median(flank)))
    return deltas


def main():
    sources = json.loads((SOURCES / "sources.json").read_text(encoding="utf-8"))
    cases = json.loads((SOURCES / "views.json").read_text(encoding="utf-8"))
    original = {name: read_source(spec) for name, spec in sources.items()}
    OUT.mkdir(parents=True, exist_ok=True)
    map_img = original["campus"].copy()
    draw = ImageDraw.Draw(map_img)
    records = []
    index = []
    transforms = {}
    for number, case in enumerate(cases, 1):
        name = case["id"]
        folder = OUT / name
        folder.mkdir(exist_ok=True)
        quad = corners(case)
        matrix = homography(quad)
        src = original[case["source"]]
        if (
            np.any(quad < 0)
            or np.any(quad[:, 0] >= src.width)
            or np.any(quad[:, 1] >= src.height)
        ):
            raise ValueError(f"View exceeds source: {name}")
        gray = prepare(case, src, matrix)
        path = folder / "input.png"
        gray.save(path)
        ref = reference(case, matrix)
        transforms[name] = {
            "source": case["source"],
            "corners_tl_tr_br_bl": quad.tolist(),
            "view_to_source_homography": matrix.tolist(),
            "known_center_x": None if ref is None else ref.tolist(),
            "stripe_minus_flanks_gray": None if ref is None else contrast(gray, ref),
        }
        if case["source"] == "campus" and not case.get("variant"):
            pts = [tuple(p) for p in quad]
            draw.line(pts + [pts[0]], fill="#ffb700", width=2)
            draw.text(
                pts[-1], str(number), fill="white", stroke_width=2, stroke_fill="black"
            )
        args = [
            str(EXE),
            str(path),
            str(folder),
            "--frame-id",
            str(200 + number),
            "--fixed",
            "15" if case.get("variant") == "five_bit" else "124",
        ]
        subprocess.run(args, check=True, capture_output=True)
        report = json.loads((folder / "result.json").read_text())
        assert np.array_equal(
            np.asarray(gray), np.asarray(Image.open(folder / "gray.png"))
        )
        row_cells = []
        for result in report["methods"]:
            valid = result["path_valid"]
            if not valid:
                assert all(
                    result[k] is None
                    for k in (
                        "near",
                        "mid",
                        "far",
                        "heading_deg",
                        "curvature_per_px",
                        "lateral_px",
                        "lookahead_px",
                    )
                )
            err = None
            verdict = "unscored"
            if case["expect"] == "track":
                if valid:
                    err = float(
                        max(
                            abs(
                                ref
                                - np.array(
                                    [result[k][0] for k in ("near", "mid", "far")]
                                )
                            )
                        )
                    )
                    verdict = "hit" if err <= 4 else "wrong_center"
                else:
                    verdict = "missed"
            elif case["expect"] == "withhold":
                verdict = "false_path" if valid else "withheld"
            records.append(
                dict(
                    scene=name,
                    source_kind=sources[case["source"]]["kind"],
                    expect=case["expect"],
                    method=result["method"],
                    status=result["status"],
                    polarity=result["polarity"],
                    path_valid=valid,
                    confidence=result["confidence"],
                    max_error_px=None if err is None else round(err, 3),
                    heading_deg=result["heading_deg"],
                    elapsed_ms=result["elapsed_ms"],
                    verdict=verdict,
                )
            )
            row_cells.append(
                f"<td>{result['status']}<br>{verdict}"
                + (f" · {err:.2f} px" if err is not None else "")
                + "</td>"
            )
        title = html.escape(case["title"])
        index.append(
            f"<tr><td>{number}. <a href='{name}/index.html'>{title}</a></td><td>{case['expect']}</td>"
            + "".join(row_cells)
            + "</tr>"
        )
    map_img.save(OUT / "photo-regions.jpg", quality=92)
    (OUT / "geometry.json").write_text(
        json.dumps(transforms, indent=2), encoding="utf-8"
    )
    with (OUT / "scores.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=records[0])
        writer.writeheader()
        writer.writerows(records)
    selected = [
        ("photo-crop", "实拍直段"),
        ("photo-oblique", "斜向进入"),
        ("photo-tee", "实拍侧方分支"),
        ("photo-parallel", "平行支路"),
        ("photo-corner", "直角尽头"),
        ("series-break", "图纸元件断口"),
        ("esp-left", "外车实拍左弯"),
        ("esp-right", "外车实拍右弯"),
        ("esp-cross", "外车实拍交叉线"),
    ]
    group = []
    for name, label in selected:
        hit = next(r for r in records if r["scene"] == name and r["method"] == "local")
        direction = f" · {hit['heading_deg']:+.1f}°" if hit["path_valid"] else ""
        group.append(
            [
                (OUT / name / "input.png", label),
                (OUT / name / "local-binary.png", "局部阈值"),
                (OUT / name / "local-overlay.png", hit["status"] + direction),
            ]
        )
    draw_sheet(
        OUT / "photo-replay.png", group[:3], ["灰度裁片", "二值化", "C 检测结果"]
    )
    draw_sheet(
        OUT / "complex-replay.png", group[3:6], ["灰度裁片", "二值化", "C 检测结果"]
    )
    draw_sheet(
        OUT / "vehicle-curves.png", group[6:], ["车载灰度", "二值化", "C 检测结果"]
    )
    (OUT / "index.html").write_text(
        "<!doctype html><html lang='zh-CN'><meta charset='utf-8'><title>公开赛道回放</title>"
        "<style>body{font:16px system-ui;max-width:1050px;margin:2rem auto;padding:0 1rem}td,th{padding:.5rem;text-align:left;border-bottom:1px solid #ddd}img{width:100%;max-width:800px}</style>"
        "<h1>公开赛道回放</h1><p>编号对应原照片裁切区。每个样本可打开原始灰度、二值图、边界、中心和处理耗时。</p>"
        "<img src='photo-regions.jpg' alt='原始实拍和裁切范围'><p>原照片来自卓晴的校赛现场报道，标号为本次添加。"
        "<a href='https://www.eet-china.com/mp/a494534.html'>照片来源</a></p>"
        "<p><a href='photo-replay.png'>实拍裁片对照</a> · <a href='complex-replay.png'>复杂路段</a> · <a href='vehicle-curves.png'>外车弯道与交叉线</a></p>"
        "<p>track 有独立标注，近中远三点最大偏差 ≤4 px 计为命中。withhold 代表缺乏唯一可直接跟踪的前向路径。challenge 和 unlabelled 仅记录现象。</p>"
        "<table><tr><th>样本</th><th>预期</th><th>固定阈值</th><th>Otsu</th><th>局部阈值</th></tr>"
        + "".join(index)
        + "</table><p><a href='scores.csv'>逐项评估</a> · <a href='geometry.json'>变换与中心标注</a> · <a href='../../public-samples/sources.json'>原图来源</a></p></html>",
        encoding="utf-8",
    )
    for method in ("fixed", "otsu", "local"):
        part = [r for r in records if r["method"] == method]
        print(
            method,
            {
                v: sum(r["verdict"] == v for r in part)
                for v in (
                    "hit",
                    "missed",
                    "wrong_center",
                    "withheld",
                    "false_path",
                    "unscored",
                )
            },
        )
    # Regressions that require these actual photo geometries or darkness levels.
    local = {r["scene"]: r for r in records if r["method"] == "local"}
    for scene in (
        "photo-crop",
        "photo-oblique",
        "photo-dim",
        "photo-5bit",
        "esp-left",
        "esp-right",
    ):
        assert local[scene]["verdict"] == "hit", local[scene]
    assert local["esp-left"]["heading_deg"] < 0 < local["esp-right"]["heading_deg"]
    assert local["esp-left"]["polarity"] == local["esp-right"]["polarity"] == "dark"
    for scene in (
        "photo-tee",
        "diagram-tee",
        "photo-corner",
        "diagram-corner",
        "esp-cross",
    ):
        assert (
            local[scene]["status"] == "side_exit" and not local[scene]["path_valid"]
        ), local[scene]
    assert local["photo-parallel"]["status"] == "ambiguous"


if __name__ == "__main__":
    main()
