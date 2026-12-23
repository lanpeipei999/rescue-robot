#ifndef DRV_IMU_H
#define DRV_IMU_H

#include <stdint.h>

typedef struct {
    int      online;
    uint8_t  addr;
    uint8_t  who_am_i;
    uint8_t  read_failures; /* consecutive failed 10 ms transactions */
    int32_t  gz_bias_q100;
    int32_t  yaw_rem_num;
    int32_t  yaw_mdeg;       /* millidegrees (+ = CCW / turn left) */
    int32_t  gz_tdps;        /* 0.1 deg/s */
    int16_t  ax, ay, az;
    int16_t  level[3]; /* boot gravity vector, +/-2g */
    int sample_valid; /* latest 10 ms transaction */
} imu_state_t;

/* Onboard MPU6050 (PB8/PB9 Open-Drain I2C) */
int  imu_init_and_calibrate(void);
void imu_update_10ms(void);
void imu_zero_yaw(void);
int32_t imu_get_yaw_tdeg(void);  /* tenths of a degree (+900 = +90.0 deg left) */
const imu_state_t *imu_get_state(void);

/* Integrated yaw keeps counting through full search rotations. */
static __inline int32_t imu_heading_error_tdeg(int32_t target)
{
    int32_t error = (target - imu_get_yaw_tdeg()) % 3600;
    if (error > 1800) error -= 3600;
    if (error < -1800) error += 3600;
    return error;
}

#endif /* DRV_IMU_H */
