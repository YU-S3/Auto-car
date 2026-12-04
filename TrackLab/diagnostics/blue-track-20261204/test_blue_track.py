"""Regression checks for yaw sign, camera offsets, and field-fixed glare."""
from pathlib import Path
from tempfile import TemporaryDirectory
import json
import math
import unittest
import numpy as np
from calibrate import PROFILE, REFERENCE
from body_dynamics import yaw_response
from field_conditions import field_conditions
from field_sensors import FieldLight,field_sensor_profile
from field_variation import CameraMount
from plant import FloorCamera,run_model


class BlueTrackTests(unittest.TestCase):
    def test_yaw_branch_and_legacy_fallback(self):
        p=json.loads(REFERENCE.read_bytes())["body_yaw"]
        args=(0.,(.1,.2),(3.,4.),8.3,.002,False,.35)
        legacy=yaw_response(p,*args)
        self.assertEqual(legacy,yaw_response(p,*args,roll=(.08,.08),track_m=.14))
        blue=dict(p,straight_kinematic_efficiency=.7,straight_yaw_bias_rps=.03)
        result=yaw_response(blue,*args,roll=(.08,.08),track_m=.14)
        self.assertAlmostEqual(result,(-math.expm1(-.002/p['straight_tau_s']))*(.7*.08/.14+.03))
        self.assertEqual(yaw_response(blue,*args),legacy)

    def test_offset_rotates_at_mount(self):
        cfg=json.loads(PROFILE.read_bytes())
        offset=cfg["camera_forward_offset_m"]
        ahead=FloorCamera(cfg);bare=FloorCamera(dict(cfg,camera_forward_offset_m=0.))
        np.testing.assert_allclose(ahead.fwd,bare.fwd+offset)
        np.testing.assert_array_equal(ahead.side,bare.side)
        heading=.71;x=.5;y=.45
        for pitch,roll in [(0.,0.),(.025,-.018)]:
            translated=(x+offset*math.cos(heading),y+offset*math.sin(heading),heading,pitch,roll)
            np.testing.assert_array_equal(ahead.capture((x,y,heading,pitch,roll)),bare.capture(translated))

    def test_glare_peak_stays_at_measured_world_point(self):
        cfg=json.loads(PROFILE.read_bytes())
        profile=field_sensor_profile(1,"field-glare")
        for offset in (0.,cfg['camera_forward_offset_m']):
            cam=FloorCamera(dict(cfg,camera_forward_offset_m=offset))
            light=FieldLight(profile,cam.fwd,cam.side)
            r,c=np.unravel_index(np.argmax(light.patch),light.patch.shape)
            theta=profile["glare_reference_heading_rad"];co=math.cos(theta);si=math.sin(theta)
            x=light.origin[0]+co*cam.fwd-si*cam.side
            y=light.origin[1]+si*cam.fwd+co*cam.side
            np.testing.assert_allclose([x[r,c],y[r,c]],profile['glare_peak_ground_m'],atol=1e-10)
            # Sample the patch through the inverse projection as well as its origin.
            zero=np.full((120,96),25,dtype='uint8')
            actual=light.apply(zero,x,y)
            self.assertAlmostEqual(float(actual[r,c]),min(255,light.shade[r,c]+light.patch[r,c]),delta=1.)

    def test_gyro_delay_and_60_percent_without_residuals(self):
        class ConstantPwm:
            def bench_reset(self):
                pass
            def bench_step(self, ms, left, right, yaw, cv, key, imu, camera, a, b, out):
                out[:] = [1,0,0,1,0,0,1,80,160,600,0,8000,9000,0,0,0,0]

        cfg=json.loads(PROFILE.read_bytes());cfg["gyro_delay_ms"]=4
        scenario=dict(field_seed=2,high_speed=True,straight_disturbance="none",trace_period_ms=1,
                      clock_step_ms=1,limit_ms=30,version="test",label="test",forward_pwm_only=True)
        cfg,_,_=field_conditions(cfg,dict(scenario,field_inputs="both",sensor_profile="field-glare"))
        with TemporaryDirectory() as path:
            output=run_model(ConstantPwm(),cfg,"test",Path(path),scenario=scenario)
            self.assertEqual(output["field_variation"]["straight_disturbance"],"none")
            frames=output["frames"]
            self.assertGreater(frames[-1]["yaw"],0.)
            for i,f in enumerate(frames):
                self.assertEqual(f["gyro_input_dps"],round(frames[max(0,i-4)]["yaw"],2))
            with self.assertRaisesRegex(ValueError,"35% fan"):
                run_model(ConstantPwm(),cfg,"test",Path(path),scenario=dict(scenario,straight_disturbance="matched"))

    def test_model_specific_battery_and_mount(self):
        blue=json.loads(PROFILE.read_bytes())
        cfg,_,meta=field_conditions(blue,dict(field_seed=4,field_inputs="battery"))
        for k in ("open_voltage","sag_v_per_duty","fan_sag_v_per_duty"):
            self.assertEqual(blue[k],cfg[k])
        mount=CameraMount(4)
        self.assertNotEqual(mount.mount(1.,.3,.001),(0.,0.))


if __name__=="__main__":unittest.main(verbosity=2)
