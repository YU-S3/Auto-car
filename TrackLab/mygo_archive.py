"""Publish each simulation as an independent offline replay."""
import hashlib
import json
import os
import subprocess
import time
from pathlib import Path
from tempfile import NamedTemporaryFile

from lab_paths import HERE, ROOT


def encoded(value):
    return json.dumps(value, ensure_ascii=False, separators=(",", ":"), allow_nan=False)


def relative_url(path, directory):
    try:
        return Path(os.path.relpath(path, directory)).as_posix()
    except ValueError:  # Windows paths on different volumes
        return path.resolve().as_uri()


def save_trial(directory, destination, run, metadata):
    metadata = dict(metadata)
    if "physics_id" in run["calibration"]:
        metadata.update(physics_id=run["calibration"]["physics_id"],
                        dynamics_sha256=hashlib.sha256((HERE/"body_dynamics.py").read_bytes()).hexdigest(),
                        plant_sha256=hashlib.sha256((HERE/"plant.py").read_bytes()).hexdigest(),
                        resolved_config_sha256=hashlib.sha256(encoded(run["calibration"]).encode()).hexdigest())
    texture = run["calibration"].get("track_texture", "track.jpg")
    metadata.setdefault("texture_sha256", hashlib.sha256((HERE/texture).read_bytes()).hexdigest())
    frames_hash = hashlib.sha256(encoded(run["frames"]).encode("utf-8")).hexdigest()
    run["trial"] = dict(metadata, frames_sha256=frames_hash)
    data = encoded(run)
    (directory/"telemetry.json").write_text(data, encoding="utf-8")
    template = (HERE/"replay-template.html").read_text(encoding="utf-8")
    before, inputs = template.split("<!-- replay inputs -->")
    _, after = inputs.split("<!-- end replay inputs -->")
    base = relative_url(HERE, destination) + "/"
    before = before.replace('<meta charset="utf-8">', f'<meta charset="utf-8"><base href="{base}">')
    script_data = data.replace("<", r"\u003c")
    (directory/"index.html").write_text(before + "<script>window.MYGO_TRIAL=" +
                                        script_data + ";</script>" + after, encoding="utf-8")
    return dict(id=destination.parent.name+"/"+destination.name, batch=destination.parent.name,
                revision=run["version"], revision_time=metadata["revision_time"],
                scenario=run["case"], ordinal=metadata["ordinal"],
                label=metadata["batch_time"]+" · "+run["name"], frames_sha256=frames_hash,
                time_s=run["summary"]["time_s"])


def catalog_entries(manifests):
    rows = []
    commit_times = {}
    for manifest in manifests:
        batch = json.loads(manifest.read_bytes())
        for entry in batch:
            if "scenario" not in entry:
                # Older archives have these fields in the individual telemetry only.
                trial_dir = manifest.parent / Path(entry["id"]).name
                replay = json.loads((trial_dir / "telemetry.json").read_bytes())
                entry.update(revision=replay["version"], scenario=replay["case"],
                             ordinal=replay["trial"]["ordinal"])
            revision = entry["revision"]
            if "revision_time" not in entry:
                if revision not in commit_times:
                    commit = subprocess.run(["git", "show", "-s", "--format=%ct", revision],
                                            cwd=ROOT, capture_output=True, text=True)
                    commit_times[revision] = int(commit.stdout) if commit.returncode == 0 else 0
                entry["revision_time"] = commit_times[revision]
        repeated = len(batch) > 1 and all(e["scenario"] == "mygo-enabled" for e in batch)
        for entry in batch:
            entry["series"] = "repeat" if repeated else "cases" if len(batch) > 1 else "single"
            rows.append(entry)
    # Backfilling an old commit today must not make it the newest firmware.
    return sorted(rows, key=lambda e: e["revision_time"] or 0, reverse=True)


def publish_batch(stage, destination, entries):
    base = relative_url(HERE, destination) + "/"
    template = (HERE/"mygo-compare.html").read_text(encoding="utf-8")
    page = template.replace('<meta charset="utf-8">', f'<meta charset="utf-8"><base href="{base}">')
    catalog = relative_url(destination.parent/"catalog.js", HERE)
    page = page.replace('src="output/mygo-runs/catalog.js"', f'src="{catalog}"')
    page = page.replace('<script id="catalog"', '<script>window.MYGO_BATCH=' +
                        encoded(destination.name) + ';</script><script id="catalog"')
    (stage/"index.html").write_text(page, encoding="utf-8")
    (stage/"entries.json").write_text(encoded(entries), encoding="utf-8")
    # Windows indexers can briefly hold a just-written page without delete sharing.
    for attempt in range(6):
        try:
            stage.rename(destination)
            break
        except PermissionError:
            if attempt == 5:
                raise
            time.sleep(0.15 * 2**attempt)
    archive = destination.parent
    # A batch becomes visible only after every replay is complete. If another
    # batch appears while publishing the catalog, include it on the next pass.
    while True:
        manifests = sorted(archive.glob("*/entries.json"), reverse=True)
        rows = catalog_entries(manifests)
        with NamedTemporaryFile(mode="w", encoding="utf-8", dir=archive, delete=False) as tmp:
            tmp.write("window.MYGO_CATALOG="+encoded(rows).replace("<", r"\u003c")+";")
        os.replace(tmp.name, archive/"catalog.js")
        if manifests == sorted(archive.glob("*/entries.json"), reverse=True):
            break
