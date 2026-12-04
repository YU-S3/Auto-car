"""Seeded straight-running disturbances for the 35% fan / 40 rps field comparison."""
import csv
import hashlib
import math
from pathlib import Path

import numpy as np

from body_dynamics import straight_wheel_yaw
from lab_paths import FIELD_DATA


class CameraMount:
    def __init__(self, seed):
        self.rng = np.random.default_rng(seed)
        self.pitch = self.roll = self.speed = 0.
        # Elastic camera mount response is a sensitivity setting. There is no
        # onboard pitch/roll recording synchronized to these camera-free runs.
        self.pitch_gain, self.roll_gain = self.rng.uniform(.07, .15, 2)  # deg / (m/s²)
        self.metadata = dict(seed=int(seed), pitch_deg_per_mps2=self.pitch_gain,
                             roll_deg_per_mps2=self.roll_gain, angle_limit_deg=2., mount_tau_s=.045)

    def mount(self, speed, yaw, dt):
        accel = (speed-self.speed)/dt
        self.speed = speed
        gain = -math.expm1(-dt/.045)
        def bounded(value):
            return math.radians(max(-2., min(2., value)))
        self.pitch += gain*(bounded(-self.pitch_gain*accel)-self.pitch)
        self.roll += gain*(bounded(self.roll_gain*speed*yaw)-self.roll)
        return self.pitch, self.roll


class FieldVariation(CameraMount):
    """Resample paired, time-correlated residuals; the controller still decides both PWMs."""

    donors = ("35-40-run1", "35-40-run2")
    paired_drive_required = True
    include_conditions = False

    def __init__(self, seed, cfg, donors=None):
        self.samples = []
        sources = {}
        self.step = .021  # resample both STM clocks to one time base
        for name in self.donors if donors is None else donors:
            path = FIELD_DATA / ("ground-single-corner-" + name) / "motion.csv"
            sources[name] = hashlib.sha256(path.read_bytes()).hexdigest()
            with path.open(encoding="utf-8-sig", newline="") as src:
                rows = [r for r in csv.DictReader(src) if int(r["phase"]) == 1
                        and min(int(r[k]) for k in ("pwm_left_permille", "pwm_right_permille")) > 0]
            self.samples.append(self.residuals(rows, cfg, self.include_conditions))

        self.trace = self.samples[0]
        self.index = self.left = 0
        self.elapsed = self.step
        self.filtered = np.zeros(2)
        super().__init__(seed)
        self.metadata.update(source_motion_sha256=sources, residual_period_s=self.step,
                             model="35pct-40rps-straight-residual-v1",
                             source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())

    def residuals(self, rows, cfg, include_conditions=False):
        def col(key, scale):
            return np.array([float(r[key])*scale for r in rows])
        t = col("ms", .001)
        dt = np.diff(t)
        pwm = np.array([col(k, .001) for k in ("pwm_left_permille", "pwm_right_permille")]).T
        v = col("battery_cv", .01)[:-1] / 8.3
        rates = np.array([col(k, .001) for k in ("left_mrps", "right_mrps")]).T
        wheel_target = np.asarray(cfg["motor_rps_per_duty"]) * np.maximum(0, pwm[:-1]-cfg["rolling_dead_duty"]) * v[:,None]
        decay = -np.expm1(-dt[:,None]/np.asarray(cfg["motor_tau_s"]))
        unmatched = rates[:-1] + np.diff(rates,axis=0)/decay - wheel_target
        # Keep the unmodelled differential wheel load. Common startup acceleration
        # and the measured PWM correction are already represented by the plant.
        differential = (unmatched[:,1]-unmatched[:,0])*.5
        p = cfg["body_yaw"]
        torque = pwm[:-1,1]-pwm[:-1,0]+p["straight_asymmetry"]*pwm[:-1].mean(axis=1)
        # Use integrated gyro heading over each interval to suppress sample spikes.
        observed = np.diff(col("heading_mdeg", math.pi/180000)) / dt
        yaw = col("yaw_cdps", math.pi/18000)[:-1]
        retain = p["straight_tau_s"]/dt * (-np.expm1(-dt/p["straight_tau_s"]))
        if "straight_kinematic_efficiency" in p:
            cpr = np.array([cfg["left_counts_per_rev"], cfg["right_counts_per_rev"]])
            roll = np.asarray(cfg["m_per_count"]) * cpr
            mid_rates = .5 * (rates[1:] + rates[:-1])
            target = straight_wheel_yaw(p, mid_rates.T, roll, cfg["effective_track_m"])
            predicted = retain*yaw + (1-retain)*target
        else:
            predicted = retain*yaw + (1-retain)*p["straight_gain"]*torque*v
        yaw_target_error = (observed-predicted)/(1-retain)
        middle = (t[1:]+t[:-1])*.5
        grid = np.arange(middle[0], middle[-1], self.step)
        values = np.stack([np.interp(grid,middle,a) for a in (differential,yaw_target_error)],axis=1)
        if len(values)<9:
            raise ValueError("Insufficient powered straight samples")
        if include_conditions:
            conditions = [np.interp(grid, middle, q) for q in
                          (rates[:-1].mean(axis=1), pwm[:-1].mean(axis=1))]
            return np.column_stack((values, *conditions, grid-grid[0]))
        return values

    def drive_at(self, dt, moving, wheel_rps, mean_duty):
        return self.drive(dt, moving)

    def drive(self, dt, moving):
        if moving:
            self.elapsed += dt
            if self.elapsed >= self.step:
                self.elapsed %= self.step
                if self.left == 0:
                    self.trace = self.samples[int(self.rng.integers(len(self.samples)))]
                    self.left = int(self.rng.integers(5, 10))
                    self.index = int(self.rng.integers(len(self.trace)-self.left+1))
                self.target = self.trace[self.index]
                self.index += 1
                self.left -= 1
            target = self.target
        else:
            target = 0.
        self.filtered += -math.expm1(-dt/.020)*(target-self.filtered)
        return self.filtered

class MatchedFieldVariation(FieldVariation):
    """Draw connected straight-line samples at comparable speed, load and launch age."""

    donors = ("35-8-run1", "35-24-run1", "35-24-run2", "35-40-run1", "35-40-run2")
    paired_drive_required = False
    include_conditions = True

    def __init__(self, seed, cfg, donors=None):
        super().__init__(seed, cfg, donors)
        self.duty_to_rps = float(np.mean(cfg["motor_rps_per_duty"]))
        self.age = 0.
        self.block = 9  # 189 ms of correlated load when cruising.
        self.launch_s = min(trace[-1, 4] for trace in self.samples)
        self.metadata.update(model="35pct-speed-matched-straight-v2.1",
                             block_samples=self.block, launch_s=self.launch_s,
                             yaw_speed_scaling="attenuate for slower wheels within a block",
                             powered_gate="either wheel", donor_columns=["wheel_load", "yaw_load", "rps", "duty", "time_s"])

    def select_block(self, wheel_rps, mean_duty):
        candidates = []
        launching = self.age < self.launch_s
        size = self.block
        for trace in self.samples:
            starts = np.arange(len(trace)-size+1)
            if launching:
                # The beginning of a trial can only be used during the actual launch.
                time_error = abs(trace[starts, 4]-self.age)
                starts = starts[time_error <= time_error.min()+self.step]
            else:
                starts = starts[trace[starts, 4] >= self.launch_s]
            if not len(starts):
                continue
            speed_error = trace[starts, 2]-wheel_rps
            duty_error = (trace[starts, 3]-mean_duty)*self.duty_to_rps
            score = np.hypot(speed_error, duty_error)
            for i, distance in zip(starts, score):
                candidates.append((distance, trace, int(i)))
        if not candidates:
            raise ValueError("No matching settled straight-run segment in the donor set")
        distances = np.array([row[0] for row in candidates])
        # Smooth matching; a distant high-speed sample must not dominate a slow cruise.
        # The width reflects wheel-speed spread within a measured block.
        spreads = [np.std(trace[i:i+size, 2]) for _, trace, i in candidates]
        width = max(1., float(np.median(spreads)))
        weights = np.exp(-.5*((distances-distances.min())/width)**2)
        _, self.trace, self.index = candidates[self.rng.choice(len(weights), p=weights/weights.sum())]
        self.left = size

    def drive_at(self, dt, moving, wheel_rps, mean_duty):
        if moving:
            self.elapsed += dt
            if self.elapsed >= self.step:
                self.elapsed %= self.step
                if self.left == 0:
                    self.select_block(wheel_rps, mean_duty)
                self.target = self.trace[self.index, :2]
                self.reference_rps = self.trace[self.index, 2]
                self.index += 1
                self.left -= 1
            self.age += dt
            # For the same path curvature the angular rate scales with travel speed.
            # Only attenuate when the selected sample rolled faster than this car.
            ratio = min(1., abs(wheel_rps)/max(1., abs(self.reference_rps)))
            target = (self.target[0], self.target[1]*ratio)
        else:
            self.left = 0
            self.elapsed = self.step
            target = 0.
        self.filtered += -math.expm1(-dt/.020)*(target-self.filtered)
        return self.filtered
