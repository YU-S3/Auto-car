#ifndef MYGO_IMU_PROFILE_H
#define MYGO_IMU_PROFILE_H
#include "../control/vehicle_model.h"
#ifndef MYGO_IMU_ODR_416HZ
#define MYGO_IMU_ODR_416HZ MYGO_HIGH_SPEED_MODE
#endif
enum {
    MYGO_IMU_HZ = MYGO_IMU_ODR_416HZ ? 416 : 104,
    IMU_ACC_CONFIG = (MYGO_IMU_ODR_416HZ ? 0x60 : 0x40) | (MYGO_HIGH_SPEED_MODE ? 0x04 : 0),
    IMU_GYR_CONFIG = (MYGO_IMU_ODR_416HZ ? 0x60 : 0x40) | (MYGO_HIGH_SPEED_MODE ? 0x0c : 0x08),
    MYGO_GYRO_LIMIT_CDPS = MYGO_HIGH_SPEED_MODE ? 200000 : 100000,
    MYGO_GYRO_MDPS_PER_LSB = MYGO_HIGH_SPEED_MODE ? 70 : 35
};
#ifndef MYGO_GYRO_SCALE_PERMILLE
#define MYGO_GYRO_SCALE_PERMILLE 1000
#endif
static inline int mygo_gyro_cdps(int raw)
{
    return (int)((long long)raw * MYGO_GYRO_MDPS_PER_LSB * MYGO_GYRO_SCALE_PERMILLE / 10000);
}
static inline int mygo_accel_mg(int raw) { return raw * (MYGO_HIGH_SPEED_MODE ? 488 : 61) / 1000; }
#endif
