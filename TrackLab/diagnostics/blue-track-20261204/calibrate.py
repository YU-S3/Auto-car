"""Fit the blue-track profile. Only the nine training images determine the camera."""
from pathlib import Path
import csv
import json
import sys

import numpy as np
from scipy.optimize import least_squares, lsq_linear

HERE = Path(__file__).resolve().parent
LAB = HERE.parents[1]
sys.path.insert(0, str(LAB))
from plant import FloorCamera

INPUT = HERE / "inputs"
REFERENCE = LAB / "models/40rps-powered-fan.json"
PROFILE = LAB / "models/blue-track-20261204.json"
RUNS = ("old50", "new50", "new55", "new60")


def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf8", newline="\n")


def read_run(name):
    return np.genfromtxt(INPUT / (name + "-trace.csv"), delimiter=",", names=True)


def optics(model):
    from scipy.ndimage import label
    pts = np.genfromtxt(INPUT / "axle-distance.csv", delimiter=",", names=True)
    split = json.loads((INPUT / "axle-fit.json").read_bytes())
    train = np.isin(pts["capture"], split["fit_ids"])
    images = np.load(INPUT / "push-fields.npz")
    rows = np.array([60, 90, 112])
    expected = np.array([6, 8, 10])
    measured = {}
    for name, mask in (("fit", train), ("check", ~train)):
        sizes = [[] for _ in rows]
        for obs in pts[mask]:
            field = images[str(int(obs["capture"]))]
            for i, y in enumerate(rows):
                if y <= obs["arm_center_row"] + 3:  # transverse arm or beyond the corner
                    continue
                line = field[y].astype(float)
                labels, count = label(line > .5 * (line.min() + line.max()))
                regions = [np.where(labels == k)[0] for k in range(1, count + 1)]
                candidates = [r for r in regions if r[0] <= 45 <= r[-1]]
                if candidates:
                    sizes[i].append(len(candidates[0]))
        measured[name] = sizes
    width = np.array([np.median(w) for w in measured["fit"]])
    y = pts["arm_center_row"]; dist = pts["average_remaining_mm"]
    def rays(p, y):
        near, far, height, offset, tan_h = p
        tilt = (np.arctan2(height, near) + np.arctan2(height, far)) / 2
        v = np.tan(np.arctan2(height, near) - tilt) * (2*y/119 - 1)
        den = np.sin(tilt) + v*np.cos(tilt)
        return offset + height*(np.cos(tilt)-v*np.sin(tilt))/den, 20*48*den/(tan_h*height)
    def error(p):
        d = rays(p,y[train])[0]
        w = rays(p,rows)[1]
        return np.r_[(d-dist[train])/2.5, (rays(p,0)[0]-split["range_mm"][0])/5, w-width,w-expected]
    opt = least_squares(error,[44,550,160,80,.86],
                        bounds=([1,100,10,0,.05],[400,1000,500,250,3]),x_scale="jac")
    near,far,height,offset,tan_h = opt.x
    optics_cfg = dict(camera_near_m=near/1000,camera_far_m=far/1000,camera_height_m=height/1000,
                      camera_forward_offset_m=offset/1000,camera_half_fov_tan=tan_h)
    # The pinhole shape alone need not fit this small lens. Measure row residuals
    # on training observations only and leave both sensor end rays anchored.
    grid=np.linspace(0,119,11901)
    native_distance=rays(opt.x,grid)[0]
    shifts=np.interp(dist[train],native_distance[::-1],grid[::-1])-y[train]
    opts=np.r_[0,shifts,0]
    knots=np.r_[0,y[train],119]
    optics_cfg["camera_row_calibration"]=np.column_stack((knots,opts)).tolist()
    cam=FloorCamera(dict(model,**optics_cfg))
    # Render the surveyed map with the real camera. The top straight points left:
    # place the axle far from the start LED and from any junction.
    map_image=cam.capture((1.1,0,np.pi))
    # Isolate a metric 20 mm stripe from the width of the printed map texture.
    cam.floor=np.full((4001,129),25,dtype=np.uint8)
    cam.floor[1001:3000,:]=255  # 0.01 mm texels, centered at y=0
    cam.floor[[1000,3000],:]=140  # half-covered boundary texels at exactly ±10 mm
    cam.origin=(0,2000);cam.span=(100,2000)
    cam.c=dict(cam.c,span_x_m=1.,span_y_m=.020)
    image=cam.capture((0.,0.,0.))
    def width_at(line):
        labs,_=label(line>140)
        return int((labs==labs[45]).sum()) if labs[45] else 0
    widths=[width_at(image[y]) for y in rows]
    corr=rays(opt.x,y+np.interp(y,knots,opts))[0]
    stats=[]
    for i,yy in enumerate(rows):
        stats.append(dict(row=int(yy),render_px=widths[i],firmware_px=int(expected[i]),map_texture_px=width_at(map_image[yy]),
                          training_widths=measured["fit"][i],heldout_widths=measured["check"][i],
                          observed_px=float(np.median(measured["check"][i]))))
    with (HERE/"optical-rows.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow(["row","virtual_mm","firmware_mm"])
        for i in range(120):
            b=i//10; m=split["range_mm"]
            w.writerow([i,cam.fwd[i,45]*1000,m[b]+int((m[b+1]-m[b])*(i%10)/(9 if b==11 else 10))])
    err=corr[~train]-dist[~train]
    return optics_cfg,dict(check_ids=split["check_ids"],check_rows=y[~train].tolist(),
        errors_mm=err.tolist(),mae_mm=float(np.mean(abs(err))),max_mm=float(max(abs(err))),
        pinhole_only_error_mm=(rays(opt.x,y[~train])[0]-dist[~train]).tolist(),
        far_mm=float(cam.fwd[0,45]*1000),widths=stats,
        pass_distance=bool(np.mean(abs(err))<=2.5 and max(abs(err))<=5 and cam.fwd[0,45]<1),
        pass_width=all(abs(t["render_px"]-t[k])<=1 for t in stats for k in ("firmware_px","observed_px")))


def signals(r):
    dt=np.diff(r["s3_elapsed_ms"])/1000
    pwm=np.stack([r["requested_pwm_L"],r["requested_pwm_R"]],axis=1)/1000
    speed=np.stack([r["left"],r["right"]],axis=1)/1000
    return dt,pwm,speed,r["battery_cv"]*.01


def motor(p,r,i):
    dt,pwm,speed,v=signals(r)
    u=pwm[:-1,i]
    tgt=p[0]*np.sign(u)*np.maximum(abs(u)-p[1],0)*v[:-1]/8.3
    decay=-np.expm1(-dt/p[2]); rate=[speed[0,i]]
    for a,b in zip(tgt,decay):
        rate.append(rate[-1]+b*(a-rate[-1]))
    return np.asarray(rate)


def rolling(cfg):
    return np.asarray(cfg["m_per_count"])*[cfg["left_counts_per_rev"],cfg["right_counts_per_rev"]]


def yaw_predict(cfg,r, rates, filtered=True, use_counts=False):
    dt,pwm,_,volts=signals(r);p=cfg["body_yaw"]; roll=rolling(cfg)
    t=r["s3_elapsed_ms"]*.001
    state=0.; time=[0.]; yaw=[0.]
    # The trace gyro is filtered by firmware (1/4 per 2 ms). Reproduce this
    # observation operator separately from the plant and IMU transport delay.
    from body_dynamics import yaw_response
    if use_counts:
        counts=np.column_stack((r["count_L"],r["count_R"]))
        count_average=np.diff(counts,axis=0)/dt[:,None]/[cfg["left_counts_per_rev"],cfg["right_counts_per_rev"]]
        # Exact integral constraint for the logged 3 ms wheel observer.
        slope=np.diff(rates,axis=0)
        bubble=count_average-.003*slope/dt[:,None]-.5*(rates[1:]+rates[:-1])
    for i,span in enumerate(dt):
        n=max(1,round(span/.002)); step=span/n
        for j in range(1,n+1):
            rate=rates[i]+(rates[i+1]-rates[i])*(j/n)
            if use_counts:
                u=(j-.5)/n
                rate=(rates[i]+slope[i]*u+6*bubble[i]*u*(1-u)
                      +.003/span*(slope[i]+6*bubble[i]*(1-2*u)))
            state=yaw_response(p,state,pwm[i],rate,volts[i],step,False,r["fan_pwm"][i]/1000,roll,cfg["effective_track_m"])
            time.append(t[i]+j*step);yaw.append(np.degrees(state))
    observed=np.interp(np.asarray(time)-cfg.get("gyro_delay_ms",0)*.001,time,yaw)
    if filtered:
        for k in range(1,len(observed)):
            observed[k]=observed[k-1]+(observed[k]-observed[k-1])*.25
    return np.interp(t,time,observed)


def fit_battery(runs):
    # Center each run on its pre-launch ADC observation to separate initial charge
    # from load. Use all voltage samples once, with equal weight per trial.
    A=[];b=[];opens=[]
    for r in runs:
        _,pwm,_,v=signals(r)
        u=np.column_stack((r["fan_pwm"]*.001,np.abs(pwm).sum(axis=1)))
        v0=float(v[0]); opens.append(v0)
        A.append(u/np.sqrt(len(r)));b.append((v0-v)/np.sqrt(len(r)))
    result=lsq_linear(np.vstack(A),np.concatenate(b),bounds=(0,np.inf))
    return dict(open_voltage=float(np.mean(opens)),fan_sag_v_per_duty=float(result.x[0]),sag_v_per_duty=float(result.x[1]))


def yaw_spectra(cfg, runs):
    # Integrating both channels over identical encoder intervals cancels the
    # sampling aperture. Use only the observed excitation band, before braking.
    result=[]
    for r in runs:
        r=r[(r["s3_elapsed_ms"]>=560)&(r["s3_elapsed_ms"]<=1140)]
        angle=(np.diff(r["count_R"])*cfg["m_per_count"][1]-np.diff(r["count_L"])*cfg["m_per_count"][0])/cfg["effective_track_m"]
        gyro_angle=np.deg2rad(np.diff(r["heading_mdeg"])*.001)
        win=np.hanning(len(angle))
        bins=np.fft.rfftfreq(len(angle),.020);selected=(bins>=14)&(bins<=22)
        amplitude=lambda a: abs(np.fft.rfft((a-a.mean())*win))[selected]
        result.append((bins[selected],amplitude(angle),amplitude(gyro_angle)))
    return result


def band_gain(spectra,tau):
    basis=np.concatenate([a/np.sqrt(1+(2*np.pi*f*tau)**2) for f,a,b in spectra])
    measured=np.concatenate([b for f,a,b in spectra])
    return float(basis@measured/(basis@basis))


def fit_model(base,data):
    import copy
    cfg=copy.deepcopy(base)
    for wheel in (0,1):
        def residual(p):
            parts=[]
            for r in data.values():
                _,_,speed,_=signals(r)
                use=r["s3_elapsed_ms"]>=450
                parts.append((motor(p,r,wheel)[use]-speed[use,wheel])/np.sqrt(sum(use)))
            return np.concatenate(parts)
        res=least_squares(residual,[cfg["motor_rps_per_duty"][wheel],.01,cfg["motor_tau_s"][wheel]],
                          bounds=([1,0,.001],[np.inf,1,1]))
        for key,v in zip(["motor_rps_per_duty","rolling_dead_duty","motor_tau_s"],res.x):
            cfg[key][wheel]=float(v)
    smooth=[r for name,r in data.items() if name.startswith("new")]
    cfg.update(fit_battery(smooth))
    p=cfg["body_yaw"]
    def yaw_error(x):
        p.update(straight_kinematic_efficiency=x[0],straight_tau_s=x[1])
        cfg["gyro_delay_ms"]=x[2]
        parts=[]
        for r in smooth:
            use=r["s3_elapsed_ms"]>=450
            pred=yaw_predict(cfg,r,signals(r)[2],use_counts=True)
            parts.append((pred[use]-r["yaw_cdps"][use]*.01)/np.sqrt(sum(use)))
        return np.concatenate(parts)
    starts=[[.84,.0101,2.01],[.84,.025,6.]]
    res=min((least_squares(yaw_error,x,bounds=([0,.010,2],[np.inf,.040,10]),xtol=1e-6)
             for x in starts),key=lambda r:r.cost)
    yaw_error(res.x)
    # The 20 ms point samples are phase-sensitive close to Nyquist. Retain
    # timing from the waveform fit, estimate gain independently from full
    # interval count/heading increments on the three smooth runs (or fold).
    p["straight_kinematic_efficiency"]=band_gain(yaw_spectra(cfg,smooth),p["straight_tau_s"])
    return cfg


def scores(cfg,r):
    pars=np.array([cfg[k] for k in ["motor_rps_per_duty","rolling_dead_duty","motor_tau_s"]]).T
    rates=np.column_stack([motor(p,r,i) for i,p in enumerate(pars)])
    _,pwm,speed,v=signals(r); use=r["s3_elapsed_ms"]>=450
    pred_v=cfg["open_voltage"]-cfg["fan_sag_v_per_duty"]*r["fan_pwm"]*.001-cfg["sag_v_per_duty"]*abs(pwm).sum(axis=1)
    yaw=yaw_predict(cfg,r,rates)
    return dict(wheel_mae_rps=np.abs(rates[use]-speed[use]).mean(axis=0).tolist(),
                voltage_mae_v=float(abs(pred_v-v).mean()),
                voltage_mae_start_conditioned_v=float(abs(pred_v+(v[0]-cfg["open_voltage"])-v).mean()),
                yaw_corr=float(np.corrcoef(yaw[use],r["yaw_cdps"][use])[0,1]))


def main():
    base=json.loads(REFERENCE.read_bytes())
    data={n:read_run(n) for n in RUNS}
    camera,check=optics(base)
    cfg=fit_model(base,data);cfg.update(camera,physics_id="blue-track-20261204-v1")
    cfg["body_travel"].update(powered_scale_at_half_fan=.976,powered_scale_fan_slope=0.)
    old_power=fit_battery([data["old50"]])
    save(PROFILE,cfg)
    scores_by_run={}
    for name,r in data.items():
        fold=fit_model(base,{n:v for n,v in data.items() if n!=name})
        scores_by_run[name]=dict(legacy=scores(base,r),held_out=scores(fold,r),fit={k:fold[k] for k in
             ("open_voltage","fan_sag_v_per_duty","sag_v_per_duty","motor_rps_per_duty","rolling_dead_duty","motor_tau_s","body_yaw","gyro_delay_ms")})
    save(HERE/"calibration.json",dict(optics=check,old_battery=old_power,open_loop=scores_by_run))
    print(check,old_power,flush=True)


if __name__=="__main__":
    main()
