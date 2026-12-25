"""Build MyGo from this checkout and run its C controller on the measured track."""
import argparse
import hashlib
import importlib.util
import io
import json
import platform
import shutil
import struct
import subprocess
import tempfile
import zipfile
from pathlib import Path

import numpy
from PIL import __version__ as pillow_version

import mygo
from lab_paths import HERE, ROOT
from replay_repository_routes import run

PROJECTS = {"mygo": "MyGo/tc264-seekfree", "reference": "MyGo-reference-9ad4274/tc264-seekfree"}
MODEL = HERE / "models/40rps-powered-fan.json"


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT)


def load_module(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def project_at(revision, project):
    # Old commits predate the archive directory.
    archived = "archive/" + project
    return archived if git("ls-tree", "--name-only", revision, "--", archived) else project


def snapshot(tmp, revision, project):
    # Read committed blobs. This also works in shallow or sparse clones.
    project = project_at(revision, project)
    directories = [f"{project}/{name}" for name in ("app", "board", "control", "host")]
    contents = git("archive", "--format=zip", revision, "--", *directories)
    with zipfile.ZipFile(io.BytesIO(contents)) as archive:
        archive.extractall(tmp)
    return tmp / project


def working_id(project):
    files = sorted(p for folder in ("app", "board", "control", "host")
                   for p in (project / folder).rglob("*")
                   if p.is_file() and p.suffix in {".c", ".h", ".inc", ".py"})
    checksum = hashlib.sha256()
    for path in files:
        checksum.update(path.relative_to(project).as_posix().encode() + b"\0")
        checksum.update(hashlib.sha256(path.read_bytes()).digest())
    return checksum.hexdigest()


def trajectory_hash(frames):
    """Independent of sub-micrometre differences between system math libraries."""
    checksum = hashlib.sha256()
    for frame in frames:
        checksum.update(struct.pack("<4q", round(frame["t"] * 1000), round(frame["x"] * 1e6),
                                    round(frame["y"] * 1e6), round(frame["h"] * 1e6)))
    return checksum.hexdigest()


def check_results(baseline, results, entries, batch, exact):
    expected = {r["seed"]: r for r in baseline["results"]}
    differences = []
    frame_matches = 0
    for result, entry in zip(results, entries, strict=True):
        old = expected[result["seed"]]
        for key in result:
            if old[key] != result[key]:
                differences.append(f"seed {result['seed']}: {key} {result[key]} (archive {old[key]})")
        telemetry = batch / Path(entry["id"]).name / "telemetry.json"
        if trajectory_hash(json.loads(telemetry.read_bytes())["frames"]) != old["trajectory_sha256"]:
            differences.append(f"seed {result['seed']}: time-aligned trajectory differs from archive")
        if entry["frames_sha256"] == old["frames_sha256"]:
            frame_matches += 1
        elif exact:
            differences.append(f"seed {result['seed']}: frame hash differs from archive")
    print(f"Exact frame hashes matching archive: {frame_matches}/{len(entries)}")
    if differences:
        raise SystemExit("\n".join(differences))
    print(f"Route, fault, drive duration and per-frame trajectory match for {len(results)} run(s).")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--firmware", choices=PROJECTS, default="mygo")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--revision", help="repository commit containing the selected directory (default HEAD)")
    source.add_argument("--working-tree", action="store_true", help="include uncommitted firmware edits")
    scenarios = parser.add_mutually_exclusive_group()
    scenarios.add_argument("--seeds", nargs="+", type=int, default=[1, 2, 3, 4, 5])
    scenarios.add_argument("--fixed", action="store_true", help="one run without seeded field disturbances")
    camera = parser.add_mutually_exclusive_group()
    camera.add_argument("--continuous", nargs=2, type=int, metavar=("PERIOD_MS", "AGE_MS"), default=[20, 15])
    camera.add_argument("--batch-camera", action="store_true", help="use historical paired capture timing")
    parser.add_argument("--mode", choices=["photo", "numbered"], default="photo")
    parser.add_argument("--route", type=Path, help="independent scoring route for a compatible numbered firmware")
    parser.add_argument("--straight-disturbance", choices=["none", "matched", "legacy"], default="matched")
    parser.add_argument("--model", type=Path, default=MODEL)
    parser.add_argument("--check", action="store_true", help="compare to this firmware's archived 40 rps runs")
    parser.add_argument("--exact", action="store_true", help="also require identical frame hashes")
    args = parser.parse_args()
    if not shutil.which("gcc"):
        parser.error("GCC is missing from PATH. See TrackLab/README.md.")
    if any(seed < 0 for seed in args.seeds):
        parser.error("seeds must be nonnegative integers")
    if args.route and args.mode != "numbered":
        parser.error("--route needs --mode numbered")
    project = PROJECTS[args.firmware]
    commit = git("rev-parse", "--verify", "--end-of-options", (args.revision or "HEAD") + "^{commit}").decode().strip()
    tree_id = git("rev-parse", commit + ":" + project_at(commit, project)).decode().strip()
    baseline = json.loads((HERE / "baselines.json").read_bytes()).get(tree_id)
    if (args.check or args.exact) and (args.working_tree or not baseline or args.model.resolve() != MODEL or
                       args.straight_disturbance != "matched" or args.fixed or args.batch_camera or args.continuous != [20, 15] or args.mode != "photo" or
                       any(seed not in {r["seed"] for r in baseline["results"]} for seed in args.seeds)):
        parser.error("--check needs a known committed project, the supplied model and seeds 1 through 5")
    commit_time = int(git("show", "-s", "--format=%ct", commit))
    with tempfile.TemporaryDirectory() as scratch:
        tmp = Path(scratch)
        source_dir = ROOT / "archive" / project if args.working_tree else snapshot(tmp, commit, project)
        source_id = working_id(source_dir) if args.working_tree else tree_id
        label = source_id + "-worktree" if args.working_tree else (baseline["firmware"] if baseline else commit)
        tree, _, guard = mygo.sources(tmp, source_dir)
        meta = dict(repository_commit=commit, project_path=project, source_id=source_id,
                    source_mode="working-tree" if args.working_tree else "git-tree",
                    python=platform.python_version(), system=platform.platform(), numpy=numpy.__version__,
                    pillow=pillow_version, gcc=subprocess.check_output(["gcc", "-dumpfullversion"], text=True).strip())
        course = None
        if args.route:
            from course_map import load_course
            route_tools = load_module(source_dir / "host/course_route.py")
            course = route_tools.resolve_route(load_course(json.loads(args.model.read_bytes())["map_id"]), args.route)
        timing = (None, None) if args.batch_camera else args.continuous
        batch, results, entries = run(label, args.model, args.mode, [None] if args.fixed else args.seeds,
                                      tmp, load_module(source_dir / "host/numbered_replay.py"), tree, guard,
                                      *timing, course_override=course, straight_disturbance=args.straight_disturbance, commit_time=commit_time, source_meta=meta)
    for result in results:
        print(f"seed {result['seed']}: {result['turns']} turns, fault {result['fault']}, drive {result['drive_s']} s")
    print(batch / "index.html", flush=True)
    if args.check or args.exact:
        check_results(baseline, results, entries, batch, args.exact)


if __name__ == "__main__":
    main()
