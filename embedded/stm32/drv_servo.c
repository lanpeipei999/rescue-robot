/* TIM9 PWM and 10 ms slew limiting for the gimbal and claw. */
#include "drv_servo.h"
#include "bsp_core.h"
#include "board_pins.h"
#include "car_config.h"

enum {
    SERVO_PERIOD_US = 20000U,
    SERVO_SLEW_10MS = 8U  /* 800 us/s */
};

typedef struct {
    uint32_t gimbal_cur;
    uint32_t gimbal_tgt;
    uint32_t claw_cur;
    uint32_t claw_tgt;
} servo_ctrl_t;

static servo_ctrl_t g_servo;

void servo_init(void)
{
    mem_zero(&g_servo, sizeof(g_servo));
    g_servo.gimbal_cur = GIMBAL_HOME_US;
    g_servo.gimbal_tgt = GIMBAL_HOME_US;
    g_servo.claw_cur   = CLAW_OPEN_US;
    g_servo.claw_tgt   = CLAW_OPEN_US;

    TIM9->CR1 = TIM_CR1_ARPE;
    TIM9->CCER = 0U;
    TIM9->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    TIM9->PSC = (BSP_HSI_HZ / 1000000U) - 1U;
    TIM9->ARR = SERVO_PERIOD_US - 1U;
    TIM9->CCR1 = g_servo.gimbal_cur;
    TIM9->CCR2 = g_servo.claw_cur;
    TIM9->EGR = TIM_EGR_UG;
    TIM9->SR = 0U;

    gpio_config_af(SERVO_GIMBAL_PORT, SERVO_GIMBAL_PIN, SERVO_GPIO_AF, 0U);
    gpio_config_af(SERVO_ARM_PORT, SERVO_ARM_PIN, SERVO_GPIO_AF, 0U);
    TIM9->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM9->CR1 |= TIM_CR1_CEN;
}

void servo_set_gimbal_target(uint32_t us)
{
    if (us < GIMBAL_UP_MAX_US) us = GIMBAL_UP_MAX_US;
    if (us > GIMBAL_DN_MAX_US) us = GIMBAL_DN_MAX_US;
    g_servo.gimbal_tgt = us;
}

void servo_set_claw_target(uint32_t us)
{
    if (us < CLAW_MIN_LIMIT_US) us = CLAW_MIN_LIMIT_US;
    if (us > CLAW_MAX_LIMIT_US) us = CLAW_MAX_LIMIT_US;
    g_servo.claw_tgt = us;
}

uint32_t servo_get_gimbal_us(void) { return g_servo.gimbal_cur; }
uint32_t servo_get_gimbal_target_us(void) { return g_servo.gimbal_tgt; }
uint32_t servo_get_claw_us(void)   { return g_servo.claw_cur; }

static uint32_t slew_u32(uint32_t cur, uint32_t tgt, uint32_t step)
{
    if (cur < tgt) {
        return (tgt - cur > step) ? (cur + step) : tgt;
    }
    if (cur > tgt) {
        return (cur - tgt > step) ? (cur - step) : tgt;
    }
    return cur;
}

void servo_update_10ms(void)
{
    /* One joint at a time. Finish the guard sweep before following a
     * queued camera command. An idle/stop command can reverse the guard. */
    if (g_servo.claw_cur == g_servo.claw_tgt)
        g_servo.gimbal_cur = slew_u32(g_servo.gimbal_cur, g_servo.gimbal_tgt, SERVO_SLEW_10MS);
    g_servo.claw_cur   = slew_u32(g_servo.claw_cur,   g_servo.claw_tgt,   SERVO_SLEW_10MS);
    TIM9->CCR1 = g_servo.gimbal_cur;
    TIM9->CCR2 = g_servo.claw_cur;
}
