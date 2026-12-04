"""Differential-drive plant, ground-plane camera and synthetic timestamped sensor input."""
from collections import deque
import ctypes
import math
import numpy as np
from PIL import Image
from lab_paths import HERE
from course_map import with_course
from body_dynamics import ground_step, yaw_response
from field_variation import CameraMount, FieldVariation, MatchedFieldVariation


def wheel_step(rates, duty, volts, gain, dead, decay):
    target = gain * np.sign(duty) * np.maximum(0, np.abs(duty)-dead) * volts/8.3
    return rates + (target-rates)*decay


def motor_params(cfg, pivot):
    profile=cfg.get("corner_motor",cfg) if pivot else cfg
    return tuple(np.asarray(profile[key]) for key in ("motor_rps_per_duty","rolling_dead_duty","motor_tau_s"))


def supply_voltage(cfg, duty, fan):
    wheel_sag = cfg["sag_v_per_duty"]
    fan_sag = cfg.get("fan_sag_v_per_duty", .4 * wheel_sag)
    return cfg["open_voltage"] - wheel_sag*sum(np.abs(duty)) - fan_sag*fan


class FloorCamera:
    def __init__(self,cfg):
        self.c=with_course(cfg) if "map_id" in cfg and "track_texture" not in cfg else cfg
        self.origin=self.c.get("origin_px",(32,32))
        self.span=self.c.get("span_px",(1300,470))
        self.floor=np.asarray(Image.open(HERE/self.c.get("track_texture","track.jpg")).convert("L"))
        row,col=np.indices((120,96))
        # Pinhole rays intersect a plane; near/far limits are editable estimates.
        a,b,h=cfg["camera_near_m"],cfg["camera_far_m"],cfg["camera_height_m"]
        tilt=(math.atan2(h,a)+math.atan2(h,b))/2
        ray_row = row
        if "camera_row_calibration" in cfg:
            measured, offsets = np.asarray(cfg["camera_row_calibration"]).T
            ray_row = row + np.interp(row, measured, offsets)
        v=np.tan(math.atan2(h,a)-tilt)*(2*ray_row/119-1)
        self.offset = cfg.get("camera_forward_offset_m", 0.0)
        self.fwd_lens=h*(math.cos(tilt)-v*math.sin(tilt))/(math.sin(tilt)+v*math.cos(tilt))
        self.fwd = self.fwd_lens + self.offset
        self.side=(col-cfg["camera_centre"])/48*cfg["camera_half_fov_tan"]*h/(math.sin(tilt)+v*math.cos(tilt))
        self.light = None
        if "field_sensors" in cfg:
            from field_sensors import FieldLight
            self.light = FieldLight(cfg["field_sensors"],self.fwd,self.side)

    def capture(self,pose):
        x,y,theta=pose[:3]
        co,si=math.cos(theta),math.sin(theta)
        forward,side=self.fwd,self.side
        if len(pose)>3:
            pitch,roll=pose[3:]
            height=self.c["camera_height_m"]
            # Rotate the original rays about the mount, then intersect the floor.
            forward = self.fwd_lens
            down=side*math.sin(roll)+height*math.cos(roll)
            side=side*math.cos(roll)-height*math.sin(roll)
            scale=height/(forward*math.sin(pitch)+down*math.cos(pitch))
            forward=(forward*math.cos(pitch)-down*math.sin(pitch))*scale
            forward = forward + self.offset
            side=side*scale
        world_x=x+co*forward-si*side
        world_y=y+si*forward+co*side
        u=np.rint(self.origin[0]+world_x*self.span[0]/self.c["span_x_m"]).astype(int)
        v=np.rint(self.origin[1]+world_y*self.span[1]/self.c["span_y_m"]).astype(int)
        valid=(u>=0)&(v>=0)&(u<self.floor.shape[1])&(v<self.floor.shape[0])
        im=np.full(u.shape,24,np.uint8)
        im[valid]=self.floor[v[valid],u[valid]]
        return self.light.apply(im,world_x,world_y) if self.light else im

    def field(self,poses,index,exposure_steps):
        if not exposure_steps or index==0:
            return self.capture(poses[index])
        # Integrate past ray projections until the field timestamp; no future pose.
        first=max(0,index-exposure_steps)
        total=(self.capture(poses[first]).astype(float)+self.capture(poses[index]))*.5
        for i in range(first+1,index):
            total+=self.capture(poses[i])
        return np.rint(total/(index-first)).astype(np.uint8)


def run_model(lib,cfg,name,output,periods=None,scenario=None):
    if "track_texture" not in cfg:
        cfg=with_course(cfg)
    camera=FloorCamera(cfg)
    variation = None
    mount = None
    if scenario and "field_seed" in scenario:
        if cfg.get("physics_id") not in ("field-20261130-v1","field-40rps-powered-fan-20261201", "blue-track-20261204-v1") or not scenario.get("high_speed"):
            raise ValueError("Field variation requires the 40 rps field physics model")
        profile = scenario.get("straight_disturbance", "matched")
        profiles = {"matched": MatchedFieldVariation, "legacy": FieldVariation}
        if profile == "none":
            mount = CameraMount(scenario["field_seed"])
        else:
            variation = profiles[profile](scenario["field_seed"],cfg)
            mount = variation
    lib.bench_reset()
    x=cfg["span_x_m"]*cfg["start_fraction"]
    y=scenario.get("start_across_mm",0)*.001 if scenario else 0.0
    theta=math.pi
    lateral_limit=cfg.get("lateral_accel_limit_mps2")
    if lateral_limit is not None and lateral_limit<=0:
        raise ValueError("lateral acceleration limit must be positive")
    rates=np.zeros(2); turns=np.zeros(2); duty=np.zeros(2); fan=0.
    cpr=np.array([cfg["left_counts_per_rev"],cfg["right_counts_per_rev"]])
    step_ms = scenario.get("clock_step_ms", 5) if scenario else 5
    c=math.pi*cfg["diameter_m"];dt=step_ms/1000
    motors={}
    for pivot in (False,True):
        gain,dead,tau=motor_params(cfg,pivot)
        motors[pivot]=(gain,dead,1-np.exp(-dt/tau))
    field="body_yaw" in cfg
    if field:
        roll=np.asarray(cfg["m_per_count"])*cpr
        coast_decay=-np.expm1(-dt/np.asarray(cfg["wheel_coast_tau_s"]))
    delay_steps = round(cfg.get("gyro_delay_ms", 0) / step_ms)
    if delay_steps < 0:
        raise ValueError("Negative gyro delay")
    gyro_history = deque([0.] * delay_steps)
    raw_yaw=yaw=distance=0.
    velocity=(0.,0.)
    def advance():
        nonlocal rates,turns,x,y,theta,raw_yaw,yaw,velocity,distance
        gain,dead,decay=motors[phase==3]
        if field and phase>=5:
            decay=coast_decay
        rates=wheel_step(rates,duty,volts,gain,dead,decay)
        if variation:
            powered = min(duty)>0 if variation.paired_drive_required else max(duty)>0
            powered_straight = phase in (1,4) and powered
            differential, yaw_load = variation.drive_at(dt,powered_straight,float(rates.mean()),float(duty.mean()))
            if powered_straight:
                if abs(fan-.35)>.01:
                    raise ValueError("This disturbance profile was measured at 35% fan")
                rates[0]-=differential*decay[0]
                rates[1]+=differential*decay[1]
        turns+=rates*dt
        if field:
            previous=yaw
            raw_yaw=yaw_response(cfg["body_yaw"],raw_yaw,duty,rates,volts,dt,phase==3,fan,roll=roll,track_m=cfg["effective_track_m"])
            if variation and powered_straight:
                raw_yaw+=yaw_load*(-math.expm1(-dt/cfg["body_yaw"]["straight_tau_s"]))
            yaw=raw_yaw*cfg["grip"]
            speed=float(rates@roll)*.5
        else:
            yaw=(rates[1]-rates[0])*c/cfg["effective_track_m"]*cfg["grip"]
            speed=c*float(rates.mean())
        if lateral_limit is not None:
            max_yaw=lateral_limit/max(abs(speed),.01)
            yaw=max(-max_yaw,min(max_yaw,yaw))
        if field:
            omega=.5*(previous+yaw)
            velocity,(dx,dy)=ground_step(cfg["body_travel"],velocity,theta,omega,speed,bool(duty.any()),dt,fan)
            distance+=math.hypot(dx,dy)
            if mount:
                mount.mount(math.hypot(*velocity),yaw,dt)
        else:
            omega=yaw
            dx=speed*dt*math.cos(theta-.5*omega*dt)
            dy=speed*dt*math.sin(theta-.5*omega*dt)
            distance=float(turns.mean()*c)
        x+=dx;y+=dy;theta-=omega*dt
        return np.rint(turns*cpr).astype(int)
    phase=0
    volts=cfg["open_voltage"]
    result=(ctypes.c_int*17)()
    frames=[];poses=[];images=[]
    next_image=0;shot_index=0
    interval_index=0
    moving_timing=False
    ramp_start_ms=None
    sensor_profile=cfg.get("field_sensors")
    exposure_steps=round(cfg.get("exposure_test_ms",0)/step_ms)
    limit_ms = scenario.get("limit_ms", 120000) if scenario else 120000
    press_s3 = scenario.get("press_s3", True) if scenario else True
    forward_pwm_only = bool(scenario and scenario.get("forward_pwm_only"))
    trace_ms = scenario.get("trace_period_ms", 0) if scenario else 0
    last_phase, last_sequence, last_tile = -1, 0, None
    for ms in range(0,limit_ms+1,step_ms):
        if field:
            volts=supply_voltage(cfg,duty,fan)
            if name=="voltage" and ms>=3000:volts=7.10
        counts=advance()
        poses.append((x,y,theta,mount.pitch,mount.roll) if mount else (x,y,theta))
        shoot=ms>=next_image
        if duty.any():
            moving_timing=True
        if shoot:
            if periods and (not variation or moving_timing):
                next_image+=periods[interval_index%len(periods)]
                interval_index+=1
            else:
                next_image+=cfg["camera_period_ms"]
            shot_index+=1
            idx=max(0,len(poses)-1-round(cfg["capture_age_ms"]/step_ms))
            idx2=min(len(poses)-1,idx+round(cfg["field_gap_ms"]/step_ms))
            a=camera.field(poses,idx,exposure_steps)
            b=None if scenario and scenario.get("continuous") else camera.field(poses,idx2,exposure_steps)
            if name=="dark" and ms>=3000:
                a.fill(0)
                if b is not None:b.fill(0)
        volts=supply_voltage(cfg,duty,fan)
        if name=="voltage" and ms>=3000:volts=7.10
        imu=int(name!="imu" or ms<3000)
        sensed_yaw=math.degrees(yaw)
        if delay_steps:
            gyro_history.append(sensed_yaw)
            sensed_yaw = gyro_history.popleft()
        if sensor_profile and fan>0 and not moving_timing:
            if ramp_start_ms is None:
                ramp_start_ms=ms
            sensed_yaw+=np.interp(ms-ramp_start_ms,sensor_profile["ramp_ms"],sensor_profile["ramp_dps"])
        lib.bench_step(ms,*map(int,counts),round(sensed_yaw*100),round(volts*100),
                       int(press_s3 and 1200<=ms<1550),imu,1,a.ctypes.data if shoot else None,
                       b.ctypes.data if shoot and b is not None else None,result)
        phase,fault,corners,valid,near,far,support,pl,pr,fp,heading,gl,gr,yg,cut,nframes,miss=result
        duty = np.array([pl, pr]) / 1000
        if not forward_pwm_only:
            duty *= np.sign([gl, gr])
        fan = fp / 1000
        if phase==0 and (pl or pr or fp):raise RuntimeError("output in standby")
        new_view = nframes != last_sequence
        if scenario and new_view:
            if nframes != shot_index:
                raise RuntimeError("Controller frame does not match the latest virtual camera input")
            images.append(Image.fromarray(b if scenario.get("latest_field") and b is not None else a))
            last_tile = len(images)-1
        trace_due = trace_ms > 0 and ms % trace_ms == 0
        if shoot or trace_due or fault or phase==5 or (scenario and (new_view or phase!=last_phase or ms==limit_ms)):
            item=dict(t=ms/1000,x=x,y=y,h=theta,dist=distance,
                      counts=list(map(int,counts)),l=rates[0],r=rates[1],yaw=math.degrees(yaw),
                      phase=phase,fault=fault,corners=corners,valid=valid,near=near,far=far,
                      support=support,miss=miss,frame=nframes,pl=pl/10,pr=pr/10,fan=fp/10,
                      volts=volts,seg=0,target=[gl/1000,gr/1000],cut=cut)
            if field:
                item.update(ground_speed_mps=math.hypot(*velocity),wheel_odom_m=float(turns@roll)*.5)
            if scenario:
                if last_tile is not None: item["tile"] = last_tile
            elif shoot and ms and nframes: # last camera buffer fed to the control pipeline
                images.append(Image.fromarray(a));item["tile"]=len(images)-1
            if mount and shoot:
                item["capture_pose"]=poses[idx]
            if sensor_profile:
                item["gyro_input_dps"]=round(sensed_yaw,2)
                if shoot:
                    item["primary_gray_p10_p50_p90"]=np.percentile(a,[10,50,90]).tolist()
            frames.append(item)
        last_sequence, last_phase = nframes, phase
        if phase>=5:
            if pl or pr or fp:raise RuntimeError("powered after trip")
            if field and distance>0:
                terminal=frames[-1]
                volts=supply_voltage(cfg,duty,fan) if name!="voltage" else volts
                for tick in range(1,round(.75/dt)+1):
                    counts=advance()
                    if tick%max(1,round(.020/dt))==0 or tick==round(.75/dt):
                        sample=dict(terminal,t=(ms+step_ms*tick)/1000,x=x,y=y,h=theta,dist=distance,
                            counts=list(map(int,counts)),l=rates[0],r=rates[1],yaw=math.degrees(yaw),
                            ground_speed_mps=math.hypot(*velocity),wheel_odom_m=float(turns@roll)*.5,
                            volts=volts,valid=0,support=0,coasting=True)
                        sample.pop("tile",None)
                        if sensor_profile:
                            sample["gyro_input_dps"]=None  # coast is integrated after the controller stopped
                            sample.pop("primary_gray_p10_p50_p90",None)
                            sample.pop("capture_pose",None)
                        frames.append(sample)
            break
    if not scenario and not any(f["pl"] or f["pr"] for f in frames):raise RuntimeError("virtual S3 never drove")
    if name=="voltage" and fault!=2:raise RuntimeError("voltage interlock failed")
    if name=="imu" and fault!=12:raise RuntimeError("IMU interlock failed")
    if name=="dark" and not fault:raise RuntimeError("loss of image not detected")
    prefix="cam-"+name
    for start in range(0,len(images),128):
        sheet=Image.new("L",(96*16,120*8))
        for i,im in enumerate(images[start:start+128]):sheet.paste(im,(i%16*96,i//16*120))
        sheet.save(output/(prefix+f"-{start//128}.jpg"),quality=86)
    labels={"nominal":"标称工况","timing":"实测帧间隔","dark":"相机全黑","voltage":"电压跌落","imu":"IMU 停更"}
    if scenario:
        run=dict(name=scenario["label"],kind="model",frames=frames,gaps=[],atlas=prefix,
                 version=scenario["version"],firmware="MyGo",case=name)
        if variation:
            run["field_variation"]=variation.metadata
        elif mount:
            run["field_variation"] = dict(mount.metadata, straight_disturbance="none")
        return run
    return dict(name=labels[name],kind="model",frames=frames,gaps=[],atlas=prefix,
                version="当前工作区 C 源码",outcome="故障 "+str(fault) if fault else
                ("返回起点" if phase==5 else "120 s 截止"))

