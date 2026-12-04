"""Measured PC test conditions. Keep trial-to-trial supply and visual delivery separate."""
import csv
import hashlib
from pathlib import Path

import numpy as np

from lab_paths import FIELD_DATA as DIAG


def battery_profile(name, model):
    path = DIAG / ("ground-single-corner-" + name) / "motion.csv"
    rows = np.genfromtxt(path, delimiter=",", names=True)
    active = rows["phase"] < 5
    volts = rows["battery_cv"] * .01
    loads = np.column_stack((rows["fan_permille"], abs(rows["pwm_left_permille"])
                             + abs(rows["pwm_right_permille"]))) * .001
    # One unit of ridge weight anchors poorly separated fan/drive load coefficients.
    prior = [model["fan_sag_v_per_duty"], model["sag_v_per_duty"]]
    u = loads[active]
    coefficients = np.linalg.solve(u.T @ u + np.eye(2), u.T @ (volts[0] - volts[active]) + prior)
    if np.any(coefficients <= 0):
        raise ValueError("Invalid load coefficients in " + name)
    return dict(open_voltage=float(volts[0]), fan_sag_v_per_duty=float(coefficients[0]),
                sag_v_per_duty=float(coefficients[1])), hashlib.sha256(path.read_bytes()).hexdigest()


def decision_intervals(run_number):
    path = DIAG / "route-trial" / f"ground-outer-lap-cruise-8-1-run{run_number}" / "decisions.csv"
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    periods = []
    for a,b in zip(rows, rows[1:]):
        if int(b["call"]) != int(a["call"])+1:
            raise ValueError("Non-contiguous decision log: " + str(path))
        if not all(0<int(r["phase"])<5 for r in (a,b)):
            continue
        dt = ((int(b["stm"])-int(a["stm"])) % 2**32)/50000.
        if not 10 < dt < 400:
            raise ValueError("Invalid decision interval")
        periods.append(dt)
    return periods, hashlib.sha256(path.read_bytes()).hexdigest()


def field_conditions(cfg, scenario):
    seed = scenario["field_seed"]
    # Keep optics, power and the original wheel-load draws independent for A/B tests.
    power_rng, time_rng = [np.random.default_rng(s) for s in np.random.SeedSequence([seed, 2]).spawn(2)]
    mode = scenario.get("field_inputs", "both")
    cfg = dict(cfg)
    metadata = dict(mode=mode, implementation_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    sensor_mode = scenario.get("sensor_profile", "legacy")
    if sensor_mode != "legacy":
        from field_sensors import field_sensor_profile
        cfg["field_sensors"] = field_sensor_profile(seed,sensor_mode)
        metadata["sensors"] = sensor_mode
        cfg["exposure_test_ms"] = scenario.get("exposure_test_ms",0)
    if cfg.get("physics_id") == "blue-track-20261204-v1":
        metadata["battery"] = dict(source="blue-track measured battery", **{
            key: cfg[key] for key in ("open_voltage", "fan_sag_v_per_duty", "sag_v_per_duty")})
    elif mode in ("battery", "both"):
        with (DIAG/"single-corner-model-20261130/runs.csv").open(encoding="utf-8-sig") as stream:
            names = sorted(r["run"] for r in csv.DictReader(stream) if r["role"] == "fit")
        donor = str(power_rng.choice(names))
        profile, digest = battery_profile(donor, cfg)
        if scenario.get("pin_open_voltage"):
            profile["open_voltage"] = cfg["open_voltage"]
        cfg.update(profile)
        metadata["battery"] = dict(donor=donor, motion_sha256=digest, **profile)
    periods = None
    if mode in ("timing", "both") and cfg["camera_period_ms"] == 85:
        # These STM timestamps measure when *results* became available on the older
        # visual firmware. Use only as a delivery stress case, not as exposure times.
        traces, hashes = zip(*(decision_intervals(n) for n in (1, 2)))
        periods = []
        elapsed = 0.
        while elapsed <= scenario["limit_ms"]:
            trace = traces[int(time_rng.integers(len(traces)))]
            size = int(time_rng.integers(4, 9))
            start = int(time_rng.integers(len(trace)-size+1))
            block = trace[start:start+size]
            periods.extend(block)
            elapsed += sum(block)
        metadata["vision_delivery"] = dict(source="8 rps driving decision intervals, runs 1 and 2; applied after first wheel output",
                                           decisions_sha256=hashes, capture_age_ms=cfg["capture_age_ms"])
    return cfg, periods, metadata
