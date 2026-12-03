"""Compare the committed MyGo route tables using the surveyed field and ground model."""
import hashlib
import json
import tempfile
from datetime import datetime
from pathlib import Path
from uuid import uuid4

import mygo
from course_map import load_course, with_course
from lab_paths import HERE
from mygo_archive import publish_batch, save_trial
from mygo_vision import compile_probe


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(revision, model_path, mode, seeds, build_dir, board, tree, guard, field_period=None, field_age=None,
        course_override=None, straight_disturbance="matched", *, commit_time, source_meta):
    course_cfg = with_course(json.loads(model_path.read_bytes()))
    course = course_override or load_course(course_cfg["map_id"])
    turns = course.get("expected_turns", board.TURNS)
    route_label = course.get("route_label", "1–24")
    gates = [(m["x"], m["y"], m["heading"]) for m in course["markers"]]
    vertices = course["vertices_m"]
    photo = mode == "photo"
    if photo and not mygo.control_file(tree,"route_plan.c").exists():
        raise ValueError("This revision has no photo route controller; select --numbered for its distance-based route")
    if not photo and not mygo.control_file(tree,"numbered_speed.inc").exists():
        raise ValueError("This revision has no numbered speed table; use its photo route controller")
    staged_photo = photo and "RoutePhotoCommand" in (tree/"app/vehicle_app.c").read_text(encoding="utf8")
    supports_fields = "board_camera_take_fields(" in (tree/"app/vehicle_app.c").read_text(encoding="utf8")
    if field_period is not None:
        if not supports_fields or field_period <= 0 or field_age is None or field_age < (field_period+1)//2:
            raise ValueError("Continuous replay needs field timestamps and an age of at least half a positive period")
        course_cfg.update(camera_period_ms=field_period,capture_age_ms=field_age,field_gap_ms=field_period)
    exe = mygo.build(build_dir, tree, 1, guard, high_speed=True, numbered_course=True, photo_route=photo,
                     match_legacy_imu=True, continuous=bool(field_period))
    probe = compile_probe(build_dir, tree)
    stamp = datetime.now().astimezone()
    archive = HERE/"output/mygo-runs"
    tag = "照片转向表" if photo else "仓库原装速度表"
    if supports_fields:
        tag += f" · 连续场 {field_period}/{field_age} ms" if field_period else " · 历史批采时序"
    batch = archive/f"{stamp:%Y%m%d-%H%M%S}-{revision[:7]}-{mode}-{uuid4().hex[:6]}"
    archive.mkdir(parents=True, exist_ok=True)
    results = []
    with tempfile.TemporaryDirectory(dir=archive.parent) as tmp:
        staging = Path(tmp)/"batch"
        entries = []
        for n, seed in enumerate(seeds,1):
            name = f"run-{n:02d}"
            directory = staging/name
            directory.mkdir(parents=True)
            noise = "固定条件" if seed is None else f"{'按轮速校准 v2.1' if straight_disturbance == 'matched' else '旧版实测波动'} · 种子 {seed}"
            case = f"mygo-{mode}-40"
            label = f"MyGo {revision[:7]} · {route_label} · {tag} · {noise} · {course_cfg['physics_id']}"
            scenario = dict(label=label,version=revision,enabled=1,press_s3=True,limit_ms=120000,
                            high_speed=True,clock_step_ms=1,trace_period_ms=5)
            scenario.update(continuous=bool(field_period), latest_field=staged_photo)
            if seed is not None:
                scenario.update(field_seed=seed,field_inputs="both",sensor_profile="field-glare",
                                straight_disturbance=straight_disturbance)
            data = mygo.simulate(exe,course_cfg,directory,case,scenario,probe)
            audit = board.audit(data,vertices,gates,turns) if course_override else board.audit(data,vertices,gates)
            times = {g["marker"]:g["t"] for g in audit["gates"]}
            data["numbered_course"] = dict(gates=audit["gates"],vertices=vertices,turns=turns,
                markers=[dict(x=x,y=y,t=times.get(i),heading=h) for i,(x,y,h) in enumerate(gates,1)])
            metrics = data["summary"]
            metrics["lap"] = audit["passed"]
            if audit["passed"]:
                data["outcome"] = metrics["result"] = f"{len(gates)} 个路标按序通过，{len(turns)} 弯后回到起点"
            for e in metrics["phases"]:
                if e["phase"] == "左转" and e["corners"] < len(turns):
                    e["phase"] = "左转" if turns[e["corners"]] == "L" else "右转"
            audit.update(board.driving_metrics(data,vertices))
            (directory/"audit.json").write_text(json.dumps(audit,indent=2),encoding="utf8")
            board.draw_track(HERE,directory,data,course)
            metadata = dict(batch_time=stamp.strftime("%Y-%m-%d %H:%M:%S"),ordinal=n,
                revision_time=commit_time,host_executable_sha256=digest(exe),model_sha256=digest(model_path),
                profile_sha256=digest(mygo.control_file(tree,"route_plan.c" if photo else "numbered_speed.inc")),virtual_board_sha256=digest(tree/"track_lab_board.c" if (tree/"track_lab_board.c").is_file() else HERE/"mygo_board.c"),
                speed_profile=tag,field_seed=seed,camera_timing="continuous" if field_period else "field",clock_step_ms=1,map_id=course["id"],
                **source_meta, runner_sha256=digest(Path(__file__)),audit_sha256=digest(Path(board.__file__)))
            entries.append(save_trial(directory,batch/name,data,metadata))
            results.append(dict(seed=seed,gates=len(audit["gates"]),turns=sum(t["passed"] for t in audit["turns"]),
                fault=metrics["fault"],passed=metrics["lap"],controller_corners=metrics["corners"],
                drive_s=round(metrics["time_s"]-metrics["first_wheel_ms"]/1000,3) if metrics["first_wheel_ms"] else None))
        (staging/"results.json").write_text(json.dumps(results,indent=2),encoding="utf8")
        publish_batch(staging,batch,entries)
    return batch, results, entries

