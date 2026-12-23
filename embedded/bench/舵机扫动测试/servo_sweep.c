/*
 * SG90 small-swing test on PE5 (TIM9_CH1), 50 Hz PWM.
 * Sequence: 1500 (hold 2 s) -> 1400 -> 1500 -> 1600 -> 1500 (hold forever).
 * Each move ramps 5 us per 20 ms frame (100 us in 0.4 s), then holds 1 s.
 * Same clock/pin setup as servo_center.c; PE6 is untouched.
 */
#include <stdint.h>
#if defined(SERVO_USE_LEGACY_DEVICE_HEADER)
#include "stm32f4xx.h"
#else
#include "stm32f407xx.h"
#endif

enum {
    HSI_HZ = 16000000U,
    TIMER_TICK_HZ = 1000000U,
    SERVO_PERIOD_US = 20000U,
    SERVO_CENTER_US = 1500U,
    SERVO_MIN_US = 1400U,       /* hard clamp for this test */
    SERVO_MAX_US = 1600U,
    RAMP_STEP_US = 5U,
    HOLD_FRAMES = 50U,          /* 50 x 20 ms = 1 s */
    START_HOLD_FRAMES = 100U,   /* 2 s at center before moving */
    SERVO_PIN = 5U,
    GPIO_AF_TIM9 = 3U
};

void Reset_Handler(void);

static void Fault_Handler(void)
{
    for (;;) {
        __NOP();
    }
}

__attribute__((used, section("RESET"), aligned(512)))
const uintptr_t vector_table[16] = {
    SRAM1_BASE + 128U * 1024U,
    (uintptr_t)Reset_Handler,
    [2] = (uintptr_t)Fault_Handler,
    [3] = (uintptr_t)Fault_Handler,
    [4] = (uintptr_t)Fault_Handler,
    [5] = (uintptr_t)Fault_Handler,
    [6] = (uintptr_t)Fault_Handler
};

/* Block until the next PWM period starts (update event). */
static void wait_frame(void)
{
    while ((TIM9->SR & TIM_SR_UIF) == 0U) {
    }
    TIM9->SR = ~TIM_SR_UIF;
}

static void hold(uint32_t frames)
{
    while (frames-- > 0U) {
        wait_frame();
    }
}

static uint32_t clamp_us(uint32_t us)
{
    if (us < SERVO_MIN_US) return SERVO_MIN_US;
    if (us > SERVO_MAX_US) return SERVO_MAX_US;
    return us;
}

static void move_to(uint32_t target)
{
    uint32_t now = TIM9->CCR1;
    target = clamp_us(target);
    while (now != target) {
        if (now < target) {
            now = (target - now > RAMP_STEP_US) ? now + RAMP_STEP_US : target;
        } else {
            now = (now - target > RAMP_STEP_US) ? now - RAMP_STEP_US : target;
        }
        TIM9->CCR1 = now;   /* preloaded, takes effect next period */
        wait_frame();
    }
    hold(HOLD_FRAMES);
}

void Reset_Handler(void)
{
    __disable_irq();
    SCB->VTOR = FLASH_BASE;
    __DSB();
    __ISB();

    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
    }
    RCC->CFGR &= ~RCC_CFGR_SW;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {
    }
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM9EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;

    TIM9->CR1 = TIM_CR1_ARPE;
    TIM9->CCER = 0U;
    TIM9->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE;
    TIM9->PSC = HSI_HZ / TIMER_TICK_HZ - 1U;
    TIM9->ARR = SERVO_PERIOD_US - 1U;
    TIM9->CCR1 = SERVO_CENTER_US;
    TIM9->EGR = TIM_EGR_UG;
    TIM9->SR = 0U;
    TIM9->CNT = SERVO_CENTER_US;

    const uint32_t af_shift = SERVO_PIN * 4U;
    GPIOE->AFR[0] = (GPIOE->AFR[0] & ~(0xFU << af_shift))
                  | (GPIO_AF_TIM9 << af_shift);
    GPIOE->OTYPER &= ~(1U << SERVO_PIN);
    GPIOE->PUPDR &= ~GPIO_PUPDR_PUPDR5;
    GPIOE->MODER = (GPIOE->MODER & ~GPIO_MODER_MODER5) | GPIO_MODER_MODER5_1;

    TIM9->CCER = TIM_CCER_CC1E;
    TIM9->CR1 |= TIM_CR1_CEN;

    hold(START_HOLD_FRAMES);
    move_to(1400U);
    move_to(1500U);
    move_to(1600U);
    move_to(1500U);

    for (;;) {
        __NOP();    /* PWM keeps holding 1500 us */
    }
}
