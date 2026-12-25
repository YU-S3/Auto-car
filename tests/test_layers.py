"""Host checks for layer boundaries, ADS paths and control equivalence."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / 'archive/soberup/upstream'
CODE = BASE / 'code'
BASELINE_COMMIT = '120750b80dcb6ac28bfb735be28d4a978645a370'

def text(path):
    return path.read_bytes().decode('latin1').replace('\r', '')

def function(source, name):
    start = re.search(r'\b(?:void|MotionCommand) ' + name + r'\([^)]*\)\s*\{', source).start()
    opening = source.index('{', start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]

class LayersTest(unittest.TestCase):
    def test_public_boundaries(self):
        for layer, forbidden in [('motion', ['inertial_navigation.h', 'state_control.h', 'line.h', 'run_features.h']),
                                 ('planning', ['motor.h', 'encoder.h', 'MahonyAHRS.h', 'controllers.h'])]:
            for path in (CODE / layer).glob('*.[ch]'):
                includes = re.findall(r'#include\s*"([^"]+)"', text(path))
                self.assertFalse(set(includes) & set(forbidden), str(path))

    def test_local_includes_resolve(self):
        headers = list(BASE.rglob('*.h'))
        for path in CODE.rglob('*.[ch]'):
            for name in re.findall(r'#include\s*"([^"]+)"', text(path)):
                if name in {'stdio.h', 'stdint.h', 'math.h', 'string.h', 'stdlib.h', 'stdbool.h'}:
                    continue
                self.assertTrue((path.parent / name).exists() or any(p.as_posix().endswith('/' + name) for p in headers), (path, name))

    def test_ads_all_compilers_have_layer_paths(self):
        tree = ET.parse(BASE / '.cproject')
        options = tree.findall('.//option[@valueType="includePath"]')
        self.assertTrue(options)
        for option in options:
            values = [node.get('value') for node in option]
            for folder in ['motion', 'planning', 'common', 'app', 'app/menu']:
                self.assertTrue(any('/code/' + folder + '}' in v for v in values), option.get('id'))

    @unittest.skipUnless(shutil.which('gcc'), 'host GCC unavailable')
    def test_motion_matches_baseline(self):
        baseline = subprocess.run(['git', 'show', BASELINE_COMMIT + ':soberup/upstream/code/motor.c'], cwd=ROOT,
                                  capture_output=True, check=True, timeout=15).stdout.decode('latin1').replace('\r', '')
        old = function(baseline, 'combined_control')
        current = function(text(CODE / 'motion/motor.c'), 'motion_execute')
        # Exercise the actual old/new control bodies against identical peripheral
        # doubles; controller math itself is preserved in controllers.c.
        stub = r'''
#include <stdio.h>
#include <stdint.h>
#define constrain(x,a,b) ((x)<(a)?(a):((x)>(b)?(b):(x)))
#define DE_SPD_PARAM 0.8f
#define IN_SPD_PARAM 0.2f
typedef struct { int unused; } PID;
PID turnPID;
int encoder_max_val=800, stop_flag, current_ramp_speed, speed_decision_enable;
int planned=600, left_speed, right_speed, steer_speed_val;
int actual_left_speed, actual_right_speed, fan_speed;
int reduce_downforce;
int drs_enable=1, max_target_speed=1000;
float steer_output_max=350, turn_damping_scale;
uint8_t race_soft_start_active=1;
int INS_Get_Target_Speed(void) { return planned; }
int INS_Is_DRS_Eligible(void) { return 1; }
int motion_is_stopped(void) {return stop_flag==1;}
int deviation;
int return_error(void) {return deviation;}
float state_get_turn_damping_scale(void) {return 1.0f;}
void motor_soft_start_toward(int target) {
 if(current_ramp_speed<100 && target>=100) current_ramp_speed=100;
 else if(current_ramp_speed<target) {current_ramp_speed+=5;if(current_ramp_speed>target)current_ramp_speed=target;}
 else if(current_ramp_speed>target)current_ramp_speed=target;
}
float steering_fuzzy_pd_control(PID *p,float set,float actual) { (void)p; return set-actual; }
void speed_control_L(int speed) {actual_left_speed=speed;}
void speed_control_R(int speed) {actual_right_speed=speed;}
void Motor_Protection_Check(void) {}
void negative_pressure_update(int speed) {fan_speed=speed;}
float get_yaw(void) {return 0;}
void INS_Update(int l,int r,float yaw) {(void)l;(void)r;(void)yaw;}
'''
        public = text(CODE / 'common/motion_api.h')
        main = r'''
int main(void) {
 int i;
 for(i=0;i<240;i++) {
  int base=(i%9==0)?0:((i%13==0)?-100:((i%11==0)?1200:500));
  int error=(i%101)-50;
  deviation=error;
  stop_flag=(i%17==0);
  speed_decision_enable=(i%3!=0);
  planned=200+(i%9)*100;
  CALL
  printf("%d,%d,%d,%d,%d,%d\n",current_ramp_speed,left_speed,right_speed,steer_speed_val,fan_speed,race_soft_start_active);
 }
 return 0;
}
'''
        calls = ['combined_control(base,error);', '''MotionCommand command=planning_get_command(base,encoder_max_val);
 motion_execute(&command);
 INS_Update(actual_left_speed,actual_right_speed,get_yaw());''']
        outputs = []
        with tempfile.TemporaryDirectory(prefix='tc264-layers-') as tmp:
            for n, body in enumerate([old, current]):
                source = Path(tmp) / ('control%d.c' % n)
                planner = function(text(CODE / 'planning/planning_api.c'), 'planning_get_command') if n else ''
                source.write_bytes((stub + public + planner + body + main.replace('CALL', calls[n])).encode('latin1'))
                exe = source.with_suffix('.exe')
                subprocess.run(['gcc', '-std=c99', '-Wall', '-Werror', str(source), '-o', str(exe)],
                               capture_output=True, check=True, timeout=30)
                outputs.append(subprocess.run([str(exe)], capture_output=True, check=True, timeout=15).stdout)
        self.assertEqual(outputs[0], outputs[1])

if __name__ == '__main__':
    unittest.main()
