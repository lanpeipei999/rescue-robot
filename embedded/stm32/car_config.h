/*
 * Unified Calibrated Parameters for RescueBot BUY R01 (2026-12-09)
 * Bench-verified on WildFire STM32F407ZGT6 Batianhu V2 + Wheeltec D24A + K230.
 */
#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H

/* --- Chassis geometry --- */
#define WHEEL_DIAMETER_MM       65.0f
#define WHEEL_COUNTS_PER_REV    1562    /* 11 PPR * 4 (TI12) * 35.5 gear ratio */

/* --- Verified Direction & Encoder Signs (on-chassis verified 2026-12-11) ---
 * Front wheels (M1=Motor_A LF, M4=Motor_D RF): IN1=0, IN2=1 (DIR=-1) drives forward.
 * Rear wheels  (M2=Motor_B LR, M3=Motor_C RR): IN1=1, IN2=0 (DIR=+1) drives forward. */
#define M1_DIR_SIGN             (-1)    /* Motor_A Left-Front  */
#define M2_DIR_SIGN             (+1)    /* Motor_B Left-Rear   */
#define M3_DIR_SIGN             (+1)    /* Motor_C Right-Rear  */
#define M4_DIR_SIGN             (-1)    /* Motor_D Right-Front */

#define M1_ENC_SIGN             (-1)    /* Motor_A Left-Front  TIM1 (forward) */
#define M2_ENC_SIGN             (-1)    /* Motor_B Left-Rear   TIM4 (forward) */
#define M3_ENC_SIGN             (+1)    /* Motor_C Right-Rear  TIM2 (forward) */
#define M4_ENC_SIGN             (+1)    /* Motor_D Right-Front TIM3 (forward) */

/* --- Verified Velocity PI + Feedforward Gains (50 Hz / 20 ms, 16 kHz PWM) --- */
#define VEL_LOOP_MS             20U
#define VEL_PWM_ARR             999U
#define VEL_PWM_LIMIT           980
#define VEL_RAMP_DRPM_STEP      30      /* 150 RPM/s */
#define VEL_KP_Q100             60      /* Kp  = 0.60 */
#define VEL_KI_Q100             15      /* Ki  = 0.15 */
#define VEL_KFF_Q100            70      /* Kff = 0.70 */
#define VEL_I_ACCUM_LIMIT       50000
#define VEL_CRUISE_MAX_RPM      110     /* safe cruise ceiling under load */

/* --- Verified SG90 Camera Gimbal (PE5 / TIM9_CH1, 50 Hz) --- */
#define GIMBAL_HOME_US          1700U
/* First green delivery. Zero keeps the car stopped after bay alignment.
 * Set all four after measuring the actual field and the K230 front line. */
/* Supply bay centre relative to launch, mm. Zero Y disables uncalibrated homing. */
#ifndef BAY_LAUNCH_X_MM
#define BAY_LAUNCH_X_MM 0
#endif
#ifndef BAY_LAUNCH_Y_MM
#define BAY_LAUNCH_Y_MM 0
#endif
#ifndef ZONE_FIRST_APPROACH_MM
#define ZONE_FIRST_APPROACH_MM 550
#endif
#ifndef ZONE_FIRST_PUSH_MM
#define ZONE_FIRST_PUSH_MM 170
#endif
#ifndef ZONE_FIRST_BACKOFF_MM
#define ZONE_FIRST_BACKOFF_MM 220
#endif
#ifndef ZONE_FIRST_RPM
#define ZONE_FIRST_RPM 0 /* Disabled until the powered crossing trial. */
#endif
#define GIMBAL_LOOK_FAR_US      1600U   /* horizontal bay view */
#define GIMBAL_LOOK_NEAR_US     2300U   /* ShopB inspection, nominal 36 deg; calibrate */
#define GIMBAL_UP_MAX_US        1100U   /* verified interference-free up limit */
#define GIMBAL_DN_MAX_US        2400U   /* mechanical limit, allows 2400 us low scan */
#define GIMBAL_DY_DEADBAND_PX   24      /* +/-24 px vertical deadband */
#define GIMBAL_DY_STEP_DIV      4       /* +25 us per 100 px dy on each new K230 frame */
#define GIMBAL_DY_STEP_MAX_US   45      /* max step per K230 frame (10 Hz -> smooth, no hunting) */
#define GIMBAL_TRACK_SIGN       (+1)    /* +1: dy>0 (below center) -> +us (pitch down) */

/* --- Verified MG90S Front Claw (PE6 / TIM9_CH2, 50 Hz) --- */
#define CLAW_CENTER_US          1500U
#define CLAW_OPEN_US            1240U   /* ShopB guard raised, nominal 106 deg; verify horn */
#define CLAW_ESCORT_US          1800U   /* ShopB guard down, nominal 0 deg; verify horn */
#define CLAW_MIN_LIMIT_US       1220U
#define CLAW_MAX_LIMIT_US       1820U

/* --- K230 UART3 Protocol (PB10/PB11, 115200 8N1) --- */
#define K230_BAUDRATE           115200U
#define K230_LINK_TIMEOUT_MS    500U

/* --- Verified Onboard MPU6050 (Batianhu V2: PB8=SCL, PB9=SDA, addr 0x68) --- */
#define MPU_I2C_ADDR            0x68U
#define MPU_GYRO_FS_DPS         500     /* +/-500 dps -> 65.5 LSB/(deg/s) */
#define MPU_YAW_DIV_10MS_Q100   655     /* delta_mdeg = gz_corr_q100 / 655 @ 100 Hz */
#define MPU_GYRO_DEADBAND_Q100  400     /* 4.00 LSB (~0.06 deg/s) static deadband */

/* --- Heading Hold & Turn-to-Angle Gains (units: 0.1 deg -> RPM) --- */
#define HEADING_KP_Q100         25      /* 0.25 RPM per 0.1 deg -> 2.5 RPM/deg */
#define HEADING_MAX_TURN_RPM    45
#define TURN_KP_Q100            20      /* 2.0 RPM/deg for in-place turns */
#define TURN_MIN_RPM            22      /* overcome static friction */
#define TURN_MAX_RPM            65
#define TURN_TOL_TDEG           20      /* +/-2.0 deg settle tolerance */

/* --- Vision Alignment Parameters (K230 640x480 offline LCD script) --- */
#define VISION_DX_DEADBAND_PX   24      /* +/-24 px center tolerance */
#define VISION_TURN_NUM         60      /* turn_rpm = -dx * 60 / 240 */
#define VISION_TURN_DEN         240
#define VISION_TURN_MAX_RPM     65
#define VISION_APPROACH_RPM     60      /* speed while approaching target */
#define VISION_ESCORT_RPM       42      /* slower gentle push when close */
#define VISION_CLOSE_AREA_PX    6000    /* switch open -> escort claw when area >= 6000 */
#define VISION_LOST_HOLD_MS     500U    /* stop if no valid frame for 0.5 s */

/* --- Competition First-Trip Mission Tunables (adjust after chassis lands) --- */
#define MISSION_BUMP_RPM        75      /* speed crossing 3x 10 mm speed bumps */
#define MISSION_BUMP_DIST_MM    600     /* distance from start box past bumps */
#define MISSION_PUSH_DIST_MM    900     /* escort push distance into safe zone */
#define MISSION_BACKOFF_DIST_MM 220     /* reverse cleanly after release */

/* --- Battery Voltage Monitor (D24A ADC -> PC0 / ADC1_IN10, 11:1 divider) --- */
#define VBAT_VREF_MV            3300U   /* STM32 VDDA reference (mV) */
#define VBAT_DIV_Q100           1100U   /* 11.00x Wheeltec D24A divider (100k + 10k) */
#define VBAT_DETECT_MIN_MV      6000U   /* < 6.0 V = wire unplugged / D24A SW1 OFF */
#define VBAT_WARN_MV            10600U  /* 3S LiPo low-voltage warn (3.53 V/cell) */
#define VBAT_CRIT_MV            9800U   /* 3S LiPo critical alarm (3.27 V/cell) */

#endif /* CAR_CONFIG_H */
