/*
 * ShopB 2-Wheel Differential Drive Chassis Controller (RescueBot R01)
 *   - 16 kHz TIM8 PWM (PC6..PC9) + calibrated forward polarity (IN1=0, IN2=1)
 *   - M1/TIM1 left and M4/TIM3 right, verify signs on the new chassis
 *   - 50 Hz (20 ms) PI + Feedforward per wheel (Kp=0.60, Ki=0.15, Kff=0.70)
 *   - Linear odometry (mm), MPU6050 straight heading-hold, closed-loop angle turn
 *   - Automatic 1.0 s stall / encoder-loss safety cutoff
 */
#ifndef CHASSIS_CTRL_H
#define CHASSIS_CTRL_H

#include <stdint.h>

/* Physical D24A slots. Keep all four telemetry fields for the serial monitor. */
enum { DRIVE_LEFT = 0, DRIVE_RIGHT = 3, DRIVE_COUNT = 2 };
#define DRIVE_ACTIVE(i) ((i) == DRIVE_LEFT || (i) == DRIVE_RIGHT)

typedef struct {
    int32_t meas_drpm[4];   /* measured wheel speeds in 0.1 RPM */
    int32_t last_pwm[4];    /* applied PWM commands (-980..+980) */
    int32_t odom_counts;    /* average forward encoder counts since reset */
    int32_t odom_mm;        /* forward distance in mm */
    int     running;
    int     fault_wheel;    /* -1 = ok, 0..3 = stalled/disconnected wheel */
} chassis_telemetry_t;

void chassis_init(void);
void chassis_stop(void);
void chassis_clear_fault(void);

/* Reset linear odometry distance counter to 0 mm */
void chassis_zero_odom(void);
int32_t chassis_get_odom_mm(void);

/* Differential drive: linear_rpm (+fwd), turn_rpm (+CCW/left, -CW/right) */
void chassis_set_vw(int32_t linear_rpm, int32_t turn_rpm);

/* Drive straight holding target_yaw_tdeg (0.1 deg) using onboard MPU6050 */
void chassis_drive_heading(int32_t linear_rpm, int32_t target_yaw_tdeg);

/* In-place closed-loop turn to target_yaw_tdeg; returns 1 when settled within +/-2 deg */
int  chassis_turn_to_yaw(int32_t target_yaw_tdeg);

/* Must be called every 20 ms (50 Hz) from the main loop */
void chassis_update_20ms(void);

const chassis_telemetry_t *chassis_get_telemetry(void);

#endif /* CHASSIS_CTRL_H */
