/* Unit checks at the boundaries between navigation, wheel control and the H-bridge. */
#include "../control/motion_servo.h"
#include "../control/camera_geom.h"
#include "../board/drive_output.h"
#include "../board/imu_profile.h"
#include <assert.h>
#include <stdlib.h>
#include <stdio.h>

int main(void)
{
    assert(fabsf(91210*VM_LEFT_M_PER_COUNT - 1.70f) < .0001f);
    assert(fabsf(91378*VM_RIGHT_M_PER_COUNT - 1.70f) < .0001f);
    assert(vm_ground_scale(.35f) > vm_ground_scale(.75f));
    assert(vm_brake_envelope(.3f,1.5f,.7f,.040f) < vm_brake_envelope(.3f,1.5f,.7f,.010f));
    assert(vm_longitudinal(1.f,vm_lateral_limit(),car_model.accel) < .001f);

    WheelDirection bridge = {0};
    assert(wheel_commutate(&bridge,300,UINT32_MAX-1) == 300);
    assert(wheel_commutate(&bridge,-300,UINT32_MAX) == 0);
    assert(wheel_commutate(&bridge,-300,0) == 0);
    assert(wheel_commutate(&bridge,-300,1) == -300);
    assert(wheel_commutate(&bridge,0,2) == 0);
    assert(wheel_commutate(&bridge,200,4) == 200);

    MotionServo s = {.forward = .7f, .turn_weight = 1.f};
    int goal[2], duty[2];
    motion_targets(&s,.7f,4.f,4.f,1,.95f,48.f,.002f,goal);
    assert(goal[0] < goal[1] && goal[0] > 0);
    motion_targets(&s,.7f,-4.f,-4.f,1,.95f,48.f,.002f,goal);
    assert(goal[1] < goal[0] && goal[1] > 0);
    int equal[2] = {20000,20000}, measured[2] = {22000,10000};
    s = (MotionServo){.last_rps = {20.f,20.f}};
    motion_drive(&s,equal,measured,8.3f,1.5f,.002f,duty);
    assert(duty[1] > duty[0]);
    int stopped[2] = {0,0};
    motion_drive(&s,stopped,measured,7.8f,.17f,.002f,duty);
    assert(abs(duty[0])+abs(duty[1]) <= 171 && duty[0] < 0);
    for (int i=0; i<1000; ++i)
        motion_drive(&s,equal,stopped,7.2f,0.f,.002f,duty);
    assert(duty[0]==0 && duty[1]==0 && fabsf(s.wheel_i[0]) < .01f);
    assert(mygo_gyro_cdps(1000) == (MYGO_HIGH_SPEED_MODE ? 7000 : 3500));
    assert(mygo_accel_mg(1000) == (MYGO_HIGH_SPEED_MODE ? 244 : 61));
    puts("wheel control, battery budget, direction dead time, IMU and odometry passed");
    return 0;
}
