"""Run the MyGo C application against a fresh differential-drive plant on the PC."""
import ctypes
import math
import os
import re
import shutil
import struct
import subprocess
import threading

from lab_paths import HERE
from mygo_vision import measure_rows
from plant import run_model
from course_map import with_course



def control_file(tree, name):
    """Resolve firmware control files in both the flat and modular layouts."""
    root = tree / "control"
    flat = root / name
    if flat.is_file():
        return flat
    matches = list(root.glob("*/" + name))
    if len(matches) > 1:
        raise ValueError(f"Multiple control modules contain {name}: {matches}")
    return matches[0] if matches else flat

HEADER = struct.Struct("<9i")
RESULT = struct.Struct("<32i")
PHASE = ("待命", "直行", "入弯", "左转", "末段", "停车", "中止")
FAULT = ("", "按键", "电压", "相机", "失线", "无进展", "里程保护", "超时", "反向",
         "引脚", "驱动请求被拒或电机时钟", "驱动过期", "IMU 超时", "转角上限", "风扇电信号", "倾斜保护")


def sources(tmp, project):
    tree = tmp / "mygo"
    for directory in ("app", "control", "board"):
        shutil.copytree(project / directory, tree / directory)
    adapter = project / "host/track_lab_board.c"
    if adapter.is_file():
        shutil.copyfile(adapter, tree / adapter.name)

    # One synchronization point in an otherwise unchanged application loop.
    app = tree / "app/vehicle_app.c"
    code = app.read_text(encoding="utf-8")
    loop = "while (v->route.phase < PARKED) {"
    if code.count(loop) != 1:
        raise ValueError("MyGo scheduler changed; check the virtual clock integration")
    code = code.replace(loop, loop+"\n        virtual_scheduler_tick();")
    begin, end = "v->frame_sequence = sequence;", "v->view = view;"
    if code.count(begin) == code.count(end) == 1:
        code = code.replace(begin, begin+"\n        virtual_vision_begin();")
        code = code.replace(end, end+"\n        virtual_vision_end();")
    elif "vehicle_vision_step(" in code:
        begin, end = "int paired_edges = vision_analyse(frame, &view, mode,", "pkt.view = view;"
        hook = "virtual_far_only = (mode & FIND_FAR_ONLY) != 0;\n        virtual_vision_begin();\n        "
        if "vision_route_thresholds(primary," in code:
            begin = "int global = vision_frame_thresholds(primary, thresholds);"
            hook = "virtual_vision_begin();\n        "
            code = code.replace(end, "virtual_far_only = (mode & FIND_FAR_ONLY) != 0;\n        " + end)
        if code.count(begin) != 1 or code.count(end) != 1:
            raise ValueError("Check the CPU1 primary-field instrumentation points")
        code = code.replace(begin, hook + begin)
        code = code.replace(end, end + "\n        virtual_vision_end();")
    app.write_text(code, encoding="utf-8")
    board = (tree/"board/board_drive.c").read_text(encoding="utf-8")
    default = int(re.search(r"#define\s+MYGO_ENABLE_DRIVE\s+([01])\b", board)[1])
    guard = int(re.search(r"DRIVE_GUARD_MS\s*=\s*(\d+)", board)[1])
    return tree, default, guard


def build(tmp, tree, enabled, guard, high_speed=False, numbered_course=False, photo_route=False,
          match_legacy_imu=False, continuous=False, extra_defines=()):
    exe = tmp / f"mygo-{enabled}-{int(high_speed)}.exe"
    header = (tree/"board/board.h").read_text(encoding="utf-8")
    paired = bool(re.search(r"board_camera_take\([^;]*\bhas_next\b", header))
    io = (tree/"board/board_io.c").read_text(encoding="utf-8")
    imu_104 = re.search(r"IMU_GYR_CONFIG\s*=\s*(0x48|0x40)\b", io)
    sample_imu = imu_104 and (imu_104[1] == "0x48" or match_legacy_imu)
    imu_config = int(imu_104[1], 16) if sample_imu else None
    fast_imu = re.search(r"IMU_GYR_CONFIG\s*=\s*MYGO_IMU_ODR_416HZ\s*\?\s*(0x68|0x6[Cc])\s*:\s*0x48", io)
    if fast_imu:
        imu_config = int(fast_imu[1], 16) if high_speed else 0x48
    numbered_only = ("route_start_update(" in control_file(tree,"outer_lap.h").read_text(encoding="utf-8")
                     and not control_file(tree,"route_plan.c").exists())
    staged = "RoutePhotoCommand" in (tree/"app/vehicle_app.c").read_text(encoding="utf-8")
    photo_only = staged and not control_file(tree,"numbered_course.c").exists()
    # Match the SDK's standard NULL definition and expose the POSIX host clock.
    host_headers = [] if os.name == "nt" else ["-D_POSIX_C_SOURCE=200809L", "-include", "stddef.h"]
    # Some firmware revisions pass integer IMU samples to fabsf. Keep the
    # host warning visible without modifying the actual control expression.
    subprocess.run(["gcc","-std=c11",*host_headers,"-O2","-Wall","-Wextra","-Werror",
                    "-Wno-error=absolute-value",f"-DMYGO_ENABLE_DRIVE={enabled}",
                    *("-D"+flag for flag in extra_defines),
                    *(["-DMYGO_HIGH_SPEED_MODE=1"] if high_speed else []),
                    *(["-DMYGO_NUMBERED_COURSE=1"] if numbered_course and not photo_only else []),
                    *(["-DMYGO_ROUTE_PLAN_MODE=1"] if photo_route and not photo_only else []),
                    *(["-DMYGO_CAMERA_CONTINUOUS=1"] if continuous else []),
                    *(["-DVIRTUAL_PHOTO_STAGES=1"] if staged and (photo_route or photo_only) else []),
                    *(["-DVIRTUAL_PHOTO_ONLY=1"] if photo_only else []),
                    *([f"-DVIRTUAL_IMU_CONFIG={imu_config}"] if imu_config is not None else []),
                    *(["-DVIRTUAL_NUMBERED_ONLY=1"] if numbered_only else []),
                    *(["-DVIRTUAL_DISPLAY_MONITOR"] if "board_display_monitor(" in header else []),
                    f"-DVIRTUAL_GUARD_MS={guard}",f"-DMYGO_CAMERA_PAIR={int(paired)}","-I",tree,(tree/"track_lab_board.c" if (tree/"track_lab_board.c").is_file() else HERE/"mygo_board.c"),
                    *sorted((tree/"control").rglob("*.c")),
                    *([] if numbered_only or photo_only else ["-Wl,--wrap=speed_update"]),
                    *(["-lm"] if numbered_course or numbered_only or photo_only else []),"-o",exe], check=True)
    return exe


class VirtualBoard:
    def __init__(self, exe, stage=None, camera=None):
        self.exe = exe
        self.proc = None
        self.stage = stage
        self.camera = camera or {}

    def bench_reset(self):
        # A new process resets all C statics and enters vehicle_app_run at power-on.
        env = os.environ.copy()
        if self.camera.get("continuous"):
            env.update(VIRTUAL_FIELD_MS=str(self.camera["period"]), VIRTUAL_FIELD_AGE=str(self.camera["age"]))
        self.proc = subprocess.Popen([self.exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     cwd=self.stage, env=env)
        self.watchdog = threading.Timer(float(os.environ.get("TRACKLAB_RUN_TIMEOUT_S", "300")), self.proc.kill)
        self.watchdog.start()
        self.events = []
        self.first_wheel_ms = None
        self.fan_lead_peak = 0
        self.peak_pwm = [0, 0]
        self.before_release_power = False
        self.images = {}
        self.vision_us = {}
        self.far_only = {}
        self.latest_image = None

    def bench_step(self, ms, left, right, yaw, cv, key, imu, camera, a, b, out):
        fields = [p for p in (a, b) if p is not None]
        packet = HEADER.pack(ms,left,right,yaw,cv,key,imu,camera,len(fields))
        for address in fields:
            packet += ctypes.string_at(address, 96*120)
        if fields:
            offset = len(packet)-96*120 if self.camera.get("latest") else HEADER.size
            self.latest_image = packet[offset:offset + 96*120]
        self.proc.stdin.write(packet)
        self.proc.stdin.flush()
        reply = self.proc.stdout.read(RESULT.size)
        if len(reply) != RESULT.size:
            raise RuntimeError(f"MyGo host stopped or timed out at virtual {ms} ms")
        values = RESULT.unpack(reply)
        out[:] = values[:17]
        sequence = out[15]
        if sequence and sequence not in self.images:
            self.images[sequence] = self.latest_image
            self.far_only[sequence] = values[31]
            if values[30] >= 0:
                self.vision_us[sequence] = values[30] / 1000
        self.diagnostics = dict(zip(("right_minus_left_counts_since_phase_entry","turn_mdeg","phase_age_ms",
                                     "exit_confirmations","side_row","diode_row","elbow_row"), values[17:24]))
        self.pairs_consumed, self.pairs_with_changed_pixels = values[24:26]
        if self.pairs_consumed:
            self.diagnostics.update(zip(("unseen_ms", "guide_horizon_ms", "counts_since_guide",
                                         "heading_change_since_guide_mdeg"), values[26:]))
        if not self.events or self.events[-1]["phase"] != PHASE[out[0]]:
            self.events.append(dict(t_ms=ms, phase=PHASE[out[0]], corners=out[2], fault=out[1]))
        if self.first_wheel_ms is None:
            self.fan_lead_peak = max(self.fan_lead_peak, out[9])
            if out[7] or out[8]:
                if self.fan_lead_peak < 350:
                    raise AssertionError("Wheel PWM before fan lead completed")
                self.first_wheel_ms = ms
        self.before_release_power |= ms < 1550 and any(out[7:10])
        for i in range(2):
            self.peak_pwm[i] = max(self.peak_pwm[i], out[7+i])

    def close(self):
        if self.proc is not None:
            self.watchdog.cancel()
            self.proc.stdin.close()
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
            self.proc.stdout.close()


def simulate(exe, cfg, stage, name, scenario, probe=None):
    # The virtual board returns pin-level signed duty; never infer its direction from the wheel target.
    scenario = dict(scenario, forward_pwm_only=True)
    cfg = with_course(cfg)
    periods = conditions = None
    if "field_seed" in scenario:
        from field_conditions import field_conditions
        cfg,periods,conditions = field_conditions(cfg,scenario)
    board = VirtualBoard(exe, stage, dict(continuous=scenario.get("continuous"), latest=scenario.get("latest_field"),
                                        age=cfg["capture_age_ms"], period=cfg["camera_period_ms"]))
    try:
        run = run_model(board, cfg, name, stage, periods=periods, scenario=scenario)
    finally:
        board.close()
    first, last = run["frames"][0], run["frames"][-1]
    run["wheel_output"] = "applied PWM from board_drive_apply (direction included)"
    control_end = next(f for f in reversed(run["frames"]) if not f.get("coasting"))
    if probe:
        run["vision"] = measure_rows(probe, board.images, board.vision_us, board.far_only)
    moved = board.first_wheel_ms is not None
    if first["phase"] != 0 or first["counts"] != [0, 0] or board.before_release_power:
        raise AssertionError("Cold start or standby output check failed")
    if not scenario.get("press_s3", True):
        if moved or last["phase"] != 0 or last["counts"] != [0,0] or any(f["fan"] for f in run["frames"]):
            raise AssertionError("Movement without S3")
        result = "未按 S3，全程待命"
    elif not scenario["enabled"]:
        if moved or last["fault"] != 10 or last["counts"] != [0,0]:
            raise AssertionError("Default drive gate did not reject the command")
        result = "默认禁驱，首次非零请求被拒（故障 10）"
    elif last["fault"]:
        result = f"故障 {last['fault']} · {FAULT[last['fault']]}"
    elif last["phase"] == 5:
        result = "控制器报停车"
    else:
        result = "到达仿真时限"
    distance_to_start = math.hypot(last["x"]-first["x"],last["y"]-first["y"])
    course = 2*(cfg["span_x_m"]+cfg["span_y_m"])
    # Compare physical progress to the real start even if firmware reports PARKED.
    lap = last["phase"] == 5 and last["corners"] == 4 and distance_to_start < .20 and last["dist"] >= .9*course
    run["outcome"] = result
    run["host_pid"] = board.proc.pid
    run["calibration"] = cfg
    if conditions is not None:
        run["field_conditions"] = conditions
    run["summary"] = dict(case=name, version=scenario["version"], drive_enabled=scenario["enabled"],
                          result=result, time_s=control_end["t"], motion_end_s=last["t"],
                          coast_distance_m=last["dist"]-control_end["dist"],
                          corners=last["corners"], fault=last["fault"],
                          distance_m=last["dist"], distance_to_start_m=distance_to_start, lap=lap,
                          counts=last["counts"], consumed_frame=last["frame"], first_wheel_ms=board.first_wheel_ms,
                          peak_pwm_percent=[v/10 for v in board.peak_pwm], last_pwm=[last["pl"],last["pr"],last["fan"]],
                          camera_period_ms=cfg["camera_period_ms"], capture_age_ms=cfg["capture_age_ms"],
                          field_gap_ms=cfg["field_gap_ms"], high_speed=scenario.get("high_speed", False),
                          peak_sampled_mean_wheel_rps=max((f["l"]+f["r"])/2 for f in run["frames"]),
                          pairs_consumed=board.pairs_consumed, pairs_with_changed_pixels=board.pairs_with_changed_pixels,
                          phases=board.events, terminal_diagnostics=board.diagnostics)
    if periods is not None:
        shots=[round(1000*f["t"]) for f in run["frames"] if "capture_pose" in f and not f.get("coasting")
               and board.first_wheel_ms is not None and 1000*f["t"]>=board.first_wheel_ms]
        gaps=[b-a for a,b in zip(shots,shots[1:])]
        run["summary"].update(camera_timing="legacy-decision-delivery",camera_nominal_period_ms=cfg["camera_period_ms"],
                              camera_period_ms=None,delivery_intervals_ms=gaps)
    return run

