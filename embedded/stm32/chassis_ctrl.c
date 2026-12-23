/*
 * 4-Wheel Differential Drive Chassis Controller implementation
 */
#include "chassis_ctrl.h"
#include "hal_lowlevel.h"

enum {
    STALL_TICKS_MAX = 50U  /* 50 * 20 ms = 1.0 s */
};

typedef struct {
    uint16_t last_cnt;
    int32_t  enc_sign;
    int32_t  dir_sign;
    int32_t  target_drpm;
    int32_t  ref_drpm;
    int32_t  i_accum;
    uint32_t stall_ticks;
} wheel_ctrl_t;

typedef struct {
    wheel_ctrl_t        w[4];
    chassis_telemetry_t tel;
    int32_t             odom_sum_counts; /* sum of 4 wheels -> /4 for average */
    uint32_t            turn_settle_cnt;
} chassis_ctx_t;

static chassis_ctx_t g_ch;

static void config_encoder_timer(TIM_TypeDef *tim)
{
    tim->CR1 = 0U;
    tim->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
    tim->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 | (6U << 4U) | (6U << 12U);
    tim->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    tim->PSC = 0U;
    tim->ARR = 0xFFFFU;
    tim->CNT = 0U;
    tim->EGR = TIM_EGR_UG;
    tim->SR = 0U;
    tim->CR1 |= TIM_CR1_CEN;
}

static uint16_t read_enc_cnt(int idx)
{
    switch (idx) {
        case 0: return (uint16_t)TIM1->CNT;
        case 1: return (uint16_t)TIM4->CNT;
        case 2: return (uint16_t)TIM2->CNT;
        default: return (uint16_t)TIM3->CNT;
    }
}

static void motor_apply_pwm(int idx, int32_t pwm)
{
    GPIO_TypeDef *p1;
    GPIO_TypeDef *p2;
    uint32_t pin1, pin2;
    volatile uint32_t *ccr;
    int32_t hw_pwm;

    if (idx == 0) {
        p1 = M1_IN1_PORT; pin1 = M1_IN1_PIN;
        p2 = M1_IN2_PORT; pin2 = M1_IN2_PIN;
        ccr = &TIM8->CCR1;
    } else if (idx == 1) {
        p1 = M2_IN1_PORT; pin1 = M2_IN1_PIN;
        p2 = M2_IN2_PORT; pin2 = M2_IN2_PIN;
        ccr = &TIM8->CCR2;
    } else if (idx == 2) {
        p1 = M3_IN1_PORT; pin1 = M3_IN1_PIN;
        p2 = M3_IN2_PORT; pin2 = M3_IN2_PIN;
        ccr = &TIM8->CCR3;
    } else {
        p1 = M4_IN1_PORT; pin1 = M4_IN1_PIN;
        p2 = M4_IN2_PORT; pin2 = M4_IN2_PIN;
        ccr = &TIM8->CCR4;
    }

    if (pwm == 0) {
        *ccr = 0U;
        gpio_write(p1, pin1, 0);
        gpio_write(p2, pin2, 0);
        return;
    }

    /* Apply calibrated per-wheel direction sign (M1..M4_DIR_SIGN = -1 -> IN1=0,IN2=1 forward) */
    hw_pwm = pwm * g_ch.w[idx].dir_sign;
    gpio_write(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 1);

    if (hw_pwm > 0) {
        if (hw_pwm > VEL_PWM_LIMIT) hw_pwm = VEL_PWM_LIMIT;
        gpio_write(p1, pin1, 1);
        gpio_write(p2, pin2, 0);
        *ccr = (uint32_t)hw_pwm;
    } else {
        hw_pwm = -hw_pwm;
        if (hw_pwm > VEL_PWM_LIMIT) hw_pwm = VEL_PWM_LIMIT;
        gpio_write(p1, pin1, 0);
        gpio_write(p2, pin2, 1);
        *ccr = (uint32_t)hw_pwm;
    }
}

static void motors_all_disable(void)
{
    int i;
    for (i = 0; i < 4; i++) {
        motor_apply_pwm(i, 0);
        g_ch.tel.last_pwm[i] = 0;
    }
    gpio_write(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);
}

void chassis_init(void)
{
    int i;
    mem_zero(&g_ch, sizeof(g_ch));

    /* Direction outputs all LOW, STBY LOW */
    gpio_config_output(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);
    gpio_config_output(M1_IN1_PORT, M1_IN1_PIN, 0);
    gpio_config_output(M1_IN2_PORT, M1_IN2_PIN, 0);
    gpio_config_output(M2_IN1_PORT, M2_IN1_PIN, 0);
    gpio_config_output(M2_IN2_PORT, M2_IN2_PIN, 0);
    gpio_config_output(M3_IN1_PORT, M3_IN1_PIN, 0);
    gpio_config_output(M3_IN2_PORT, M3_IN2_PIN, 0);
    gpio_config_output(M4_IN1_PORT, M4_IN1_PIN, 0);
    gpio_config_output(M4_IN2_PORT, M4_IN2_PIN, 0);

    /* TIM8 CH1..4 on PC6..PC9 -> 16 kHz PWM */
    TIM8->CR1 = TIM_CR1_ARPE;
    TIM8->CCER = 0U;
    TIM8->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    TIM8->CCMR2 = TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3PE |
                  TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4PE;
    TIM8->PSC = 0U;
    TIM8->ARR = VEL_PWM_ARR;
    TIM8->CCR1 = 0U;
    TIM8->CCR2 = 0U;
    TIM8->CCR3 = 0U;
    TIM8->CCR4 = 0U;
    TIM8->BDTR = TIM_BDTR_MOE;
    TIM8->EGR = TIM_EGR_UG;
    TIM8->SR = 0U;
    gpio_config_af(MOTOR_PWM_PORT, M1_PWM_PIN, MOTOR_PWM_AF, 0U);
    gpio_config_af(MOTOR_PWM_PORT, M2_PWM_PIN, MOTOR_PWM_AF, 0U);
    gpio_config_af(MOTOR_PWM_PORT, M3_PWM_PIN, MOTOR_PWM_AF, 0U);
    gpio_config_af(MOTOR_PWM_PORT, M4_PWM_PIN, MOTOR_PWM_AF, 0U);
    TIM8->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM8->CR1 |= TIM_CR1_CEN;

    /* 4x hardware quadrature encoders */
    gpio_config_af(M1_ENC_PORT,   M1_ENC_A_PIN, M1_ENC_AF, 1U);
    gpio_config_af(M1_ENC_PORT,   M1_ENC_B_PIN, M1_ENC_AF, 1U);
    gpio_config_af(M2_ENC_PORT,   M2_ENC_A_PIN, M2_ENC_AF, 1U);
    gpio_config_af(M2_ENC_PORT,   M2_ENC_B_PIN, M2_ENC_AF, 1U);
    gpio_config_af(M3_ENC_A_PORT, M3_ENC_A_PIN, M3_ENC_AF, 1U);
    gpio_config_af(M3_ENC_B_PORT, M3_ENC_B_PIN, M3_ENC_AF, 1U);
    gpio_config_af(M4_ENC_PORT,   M4_ENC_A_PIN, M4_ENC_AF, 1U);
    gpio_config_af(M4_ENC_PORT,   M4_ENC_B_PIN, M4_ENC_AF, 1U);
    config_encoder_timer(TIM1);
    config_encoder_timer(TIM4);
    config_encoder_timer(TIM2);
    config_encoder_timer(TIM3);

    g_ch.w[0].dir_sign = M1_DIR_SIGN; g_ch.w[0].enc_sign = M1_ENC_SIGN;
    g_ch.w[1].dir_sign = M2_DIR_SIGN; g_ch.w[1].enc_sign = M2_ENC_SIGN;
    g_ch.w[2].dir_sign = M3_DIR_SIGN; g_ch.w[2].enc_sign = M3_ENC_SIGN;
    g_ch.w[3].dir_sign = M4_DIR_SIGN; g_ch.w[3].enc_sign = M4_ENC_SIGN;

    for (i = 0; i < 4; i++) {
        g_ch.w[i].last_cnt = read_enc_cnt(i);
    }
    g_ch.tel.fault_wheel = -1;
}

static void stop_motion(void)
{
    int i;
    motors_all_disable();
    g_ch.tel.running = 0;
    for (i = 0; i < 4; i++) {
        g_ch.w[i].target_drpm = 0;
        g_ch.w[i].ref_drpm = 0;
        g_ch.w[i].i_accum = 0;
        g_ch.w[i].stall_ticks = 0U;
    }
}

void chassis_stop(void)
{
    stop_motion();
    g_ch.turn_settle_cnt = 0U;
}

void chassis_clear_fault(void)
{
    g_ch.tel.fault_wheel = -1;
    chassis_stop();
}

void chassis_zero_odom(void)
{
    g_ch.odom_sum_counts = 0;
    g_ch.tel.odom_counts = 0;
    g_ch.tel.odom_mm = 0;
}

int32_t chassis_get_odom_mm(void)
{
    return g_ch.tel.odom_mm;
}

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/*
 * Differential drive mixer (actual D24A wiring):
 *   Left wheels  (M1=Motor_A Left-Front,  M2=Motor_B Left-Rear)  = linear_rpm - turn_rpm
 *   Right wheels (M4=Motor_D Right-Front, M3=Motor_C Right-Rear) = linear_rpm + turn_rpm
 * Positive turn_rpm -> Right > Left -> Turn LEFT (CCW, positive MPU6050 Yaw).
 */
void chassis_set_vw(int32_t linear_rpm, int32_t turn_rpm)
{
    int32_t left_rpm  = clamp_i32(linear_rpm - turn_rpm, -VEL_CRUISE_MAX_RPM, VEL_CRUISE_MAX_RPM);
    int32_t right_rpm = clamp_i32(linear_rpm + turn_rpm, -VEL_CRUISE_MAX_RPM, VEL_CRUISE_MAX_RPM);

    if (g_ch.tel.fault_wheel >= 0) {
        motors_all_disable();
        return;
    }

    if (left_rpm == 0 && right_rpm == 0) {
        chassis_stop();
        return;
    }

    g_ch.w[0].target_drpm = left_rpm * 10;   /* M1 / Motor_A: Left-Front  */
    g_ch.w[1].target_drpm = left_rpm * 10;   /* M2 / Motor_B: Left-Rear   */
    g_ch.w[2].target_drpm = right_rpm * 10;  /* M3 / Motor_C: Right-Rear  */
    g_ch.w[3].target_drpm = right_rpm * 10;  /* M4 / Motor_D: Right-Front */
    g_ch.tel.running = 1;
}

void chassis_drive_heading(int32_t linear_rpm, int32_t target_yaw_tdeg)
{
    int32_t turn_rpm = 0;
    if (imu_get_state()->online) {
        int32_t yaw_err = imu_heading_error_tdeg(target_yaw_tdeg);
        turn_rpm = (yaw_err * HEADING_KP_Q100) / 100;
        turn_rpm = clamp_i32(turn_rpm, -HEADING_MAX_TURN_RPM, HEADING_MAX_TURN_RPM);
    }
    chassis_set_vw(linear_rpm, turn_rpm);
}

int chassis_turn_to_yaw(int32_t target_yaw_tdeg)
{
    int32_t yaw_err, abs_err, turn_rpm;

    if (!imu_get_state()->online) {
        chassis_stop();
        return 1;
    }

    yaw_err = target_yaw_tdeg - imu_get_yaw_tdeg();
    abs_err = (yaw_err >= 0) ? yaw_err : -yaw_err;

    if (abs_err <= TURN_TOL_TDEG) {
        /* Hold the wheels stopped while counting consecutive in-tolerance ticks. */
        stop_motion();
        g_ch.turn_settle_cnt++;
        if (g_ch.turn_settle_cnt >= 8U) { /* settled 160 ms */
            g_ch.turn_settle_cnt = 0U;
            return 1;
        }
        return 0;
    }

    g_ch.turn_settle_cnt = 0U;
    turn_rpm = (yaw_err * TURN_KP_Q100) / 100;
    if (yaw_err > 0 && turn_rpm < TURN_MIN_RPM)  turn_rpm = TURN_MIN_RPM;
    if (yaw_err < 0 && turn_rpm > -TURN_MIN_RPM) turn_rpm = -TURN_MIN_RPM;
    turn_rpm = clamp_i32(turn_rpm, -TURN_MAX_RPM, TURN_MAX_RPM);

    chassis_set_vw(0, turn_rpm);
    return 0;
}

void chassis_update_20ms(void)
{
    int i;
    int32_t avg_cnt;

    /* 1. Read all 4 quadrature encoders and update odometry */
    for (i = 0; i < 4; i++) {
        uint16_t now = read_enc_cnt(i);
        int16_t raw_d = (int16_t)(now - g_ch.w[i].last_cnt);
        int32_t signed_d = (int32_t)raw_d * g_ch.w[i].enc_sign;
        g_ch.w[i].last_cnt = now;
        g_ch.odom_sum_counts += signed_d;
        g_ch.tel.meas_drpm[i] = (signed_d * 30000) / WHEEL_COUNTS_PER_REV;
    }
    avg_cnt = g_ch.odom_sum_counts / 4;
    g_ch.tel.odom_counts = avg_cnt;
    /* 65 mm wheel -> 204.2 mm per 1562 counts */
    g_ch.tel.odom_mm = (avg_cnt * 1021) / 7810;

    if (g_ch.tel.fault_wheel >= 0 || !g_ch.tel.running) {
        motors_all_disable();
        return;
    }

    /* 2. 50 Hz PI + Feedforward loop per wheel */
    for (i = 0; i < 4; i++) {
        wheel_ctrl_t *w = &g_ch.w[i];
        int32_t err, ff, p_term, i_term, unsat, pwm, abs_pwm, abs_meas;
        int32_t partner_meas, partner_pwm;
        int sat_hi, sat_lo, partner, encoder_mismatch = 0;

        if (w->target_drpm == 0 && w->ref_drpm == 0) {
            w->i_accum = 0;
            w->stall_ticks = 0U;
            g_ch.tel.last_pwm[i] = 0;
            motor_apply_pwm(i, 0);
            continue;
        }

        if (w->ref_drpm < w->target_drpm) {
            w->ref_drpm += VEL_RAMP_DRPM_STEP;
            if (w->ref_drpm > w->target_drpm) w->ref_drpm = w->target_drpm;
        } else if (w->ref_drpm > w->target_drpm) {
            w->ref_drpm -= VEL_RAMP_DRPM_STEP;
            if (w->ref_drpm < w->target_drpm) w->ref_drpm = w->target_drpm;
        }

        err = w->ref_drpm - g_ch.tel.meas_drpm[i];
        ff = (w->ref_drpm * VEL_KFF_Q100) / 100;
        p_term = (VEL_KP_Q100 * err) / 100;
        i_term = w->i_accum / 100;
        unsat = ff + p_term + i_term;

        sat_hi = (unsat >= VEL_PWM_LIMIT);
        sat_lo = (unsat <= -VEL_PWM_LIMIT);
        if ((!sat_hi || err < 0) && (!sat_lo || err > 0)) {
            w->i_accum += VEL_KI_Q100 * err;
            w->i_accum = clamp_i32(w->i_accum, -VEL_I_ACCUM_LIMIT, VEL_I_ACCUM_LIMIT);
        }

        pwm = clamp_i32(ff + p_term + (w->i_accum / 100), -VEL_PWM_LIMIT, VEL_PWM_LIMIT);

        /* Same-side cross check. A dropping encoder reads low, so the PI loop
         * winds up and that wheel spins visibly faster than its partner.
         * When one wheel reads far below its side partner at the same target
         * yet needs much more PWM, distrust its encoder: follow the partner's
         * drive and drop the integral so it cannot run away. */
        partner = (i == 0) ? 1 : (i == 1) ? 0 : (i == 2) ? 3 : 2;
        partner_meas = g_ch.tel.meas_drpm[partner];
        partner_pwm = g_ch.tel.last_pwm[partner];
        if (g_ch.w[partner].target_drpm == w->target_drpm) {
            int32_t am = (g_ch.tel.meas_drpm[i] >= 0) ? g_ch.tel.meas_drpm[i] : -g_ch.tel.meas_drpm[i];
            int32_t pm = (partner_meas >= 0) ? partner_meas : -partner_meas;
            int32_t ap = (pwm >= 0) ? pwm : -pwm;
            int32_t pp = (partner_pwm >= 0) ? partner_pwm : -partner_pwm;
            if (pm >= 100 && 2 * am < pm && ap > pp + 120) {
                encoder_mismatch = 1;
                pwm = partner_pwm;
                w->i_accum = 0;
            }
        }
        g_ch.tel.last_pwm[i] = pwm;

        abs_pwm  = (pwm >= 0) ? pwm : -pwm;
        abs_meas = (g_ch.tel.meas_drpm[i] >= 0) ? g_ch.tel.meas_drpm[i] : -g_ch.tel.meas_drpm[i];
        if (encoder_mismatch || (abs_pwm > 380 && abs_meas < 40)) {
            w->stall_ticks++;
            if (w->stall_ticks >= STALL_TICKS_MAX) {
                g_ch.tel.fault_wheel = i;
                g_ch.tel.running = 0;
                motors_all_disable();
                dbg_puts("FAULT: CHASSIS M");
                dbg_put_i32(i + 1);
                dbg_puts(" STALL/ENC LOST! Press KEY2 or '0'.\r\n");
                hal_buzzer_beep_ms(300U);
                return;
            }
        } else {
            w->stall_ticks = 0U;
        }

        motor_apply_pwm(i, pwm);
    }
}

const chassis_telemetry_t *chassis_get_telemetry(void)
{
    return &g_ch.tel;
}
