"""Empirical ground response of the on-track car. SI units, positive yaw to the left."""
import math


def straight_wheel_yaw(p, rates, roll, track_m):
    rigid = (rates[1] * roll[1] - rates[0] * roll[0]) / track_m
    return p["straight_kinematic_efficiency"] * rigid + p.get("straight_yaw_bias_rps", 0.0)


def yaw_response(p, previous, duty, rates, volts, dt, corner, fan, roll=None, track_m=None):
    left,right=duty
    if not corner and "straight_kinematic_efficiency" in p and roll is not None and track_m is not None:
        target = straight_wheel_yaw(p, rates, roll, track_m)
        return previous + (-math.expm1(-dt / p["straight_tau_s"])) * (target - previous)
    if not (left or right):
        return previous*math.exp(-dt/p["coast_tau_s"])
    speed=min(1.,max(0.,(abs(rates[0]+rates[1])*.5-8)/32))
    gain=p["drive_gain_low"]+speed*(p["drive_gain_high"]-p["drive_gain_low"])
    tau=p["drive_tau_low_s"]+speed*(p["drive_tau_high_s"]-p["drive_tau_low_s"])
    asym=p["drive_asymmetry"]
    if corner and "fan_slope_24" in p:
        high=min(1.,max(0.,(abs(rates[0]+rates[1])*.5-24)/16))
        slope=p["fan_slope_24"]+high*(p["fan_slope_40"]-p["fan_slope_24"])
        gain*=1+slope*(fan-.50)
    if not corner:
        gain,tau,asym=p["straight_gain"],p["straight_tau_s"],p["straight_asymmetry"]
    # Different rolling and turning loads, with the same yaw state across transitions.
    torque=((right-left)+asym*(right+left)*.5)*volts/8.3
    target=gain*torque
    return previous+(-math.expm1(-dt/tau))*(target-previous)


def ground_step(p, velocity, angle, yaw, rolling_speed, powered, dt, fan=0.):
    """Relax ground velocity in world coordinates, including yaw-induced sideslip."""
    speed=abs(rolling_speed)
    blend=min(1.,max(0.,(speed-.6)/2.3))
    tau=p["travel_tau_low_s"]+blend*(p["travel_tau_high_s"]-p["travel_tau_low_s"])
    if not powered: tau=p["coast_travel_tau_s"]
    decay=math.exp(-dt/tau)
    scale=p["rolling_scale"]
    if powered and fan>0 and "powered_scale_at_half_fan" in p:
        measured_fan=min(.75,max(.35,fan))
        calibrated=p["powered_scale_at_half_fan"] + p["powered_scale_fan_slope"]*(measured_fan-.50)
        # The field trials had steady suction. Blend back to the existing scale at zero fan.
        scale+=min(1.,fan/.35)*(calibrated-scale)
    speed_target=scale*rolling_speed
    mid=angle-.5*yaw*dt
    tx,ty=speed_target*math.cos(mid),speed_target*math.sin(mid)
    vx,vy=velocity
    if "side_tau_s" in p:
        # Resolve the old ground velocity in the new body axes. Limited lateral
        # grip dissipates sideways motion independently of wheel spin/longitudinal lag.
        co,si=math.cos(mid),math.sin(mid)
        forward=vx*co+vy*si
        sideways=-vx*si+vy*co
        side_tau=p["side_tau_s"]
        limit=p["side_accel_mps2"]
        # Exact solution of dv/dt = -clip(v/tau, -limit, limit).
        mag=abs(sideways)
        sliding=min(dt,max(0.,(mag-limit*side_tau)/limit))
        rem=mag-limit*sliding
        side_decay=-math.expm1(-(dt-sliding)/side_tau)
        end_side=math.copysign(rem*(1-side_decay),sideways)
        side_m=math.copysign(sliding*(mag+rem)*.5+rem*side_tau*side_decay,sideways)
        end_forward=speed_target+(forward-speed_target)*decay
        forward_m=speed_target*dt+(forward-speed_target)*tau*(1-decay)
        return ((end_forward*co-end_side*si,end_forward*si+end_side*co),
                (forward_m*co-side_m*si,forward_m*si+side_m*co))
    # Exact displacement for constant target over this interval.
    d=tau*(1-decay)
    return ((tx+(vx-tx)*decay,ty+(vy-ty)*decay),
            (tx*dt+(vx-tx)*d,ty*dt+(vy-ty)*d))
