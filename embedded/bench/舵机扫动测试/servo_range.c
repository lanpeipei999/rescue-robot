/*
 * SG90 gimbal range finder on PE5 (TIM9_CH1), 50 Hz PWM.
 *
 * Reset  -> hold HOME = 1600 us (trimmed center, level 0). Reset is the "safe" button.
 * KEY1 (PA0, high when pressed) -> next level k = 1..5:
 *     green LED (PF7, low = on) blinks k times at center,
 *     ramp to HOME - 100k (A, up), hold 2 s, back to HOME, hold 1 s,
 *     ramp to HOME + 100k (B, down), hold 2 s, back to HOME, wait KEY1.
 * After level 5 further presses repeat level 5.
 * Ramp: 5 us per 20 ms frame. Hard clamp 1000..2000 us.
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
    SERVO_CENTER_US = 1600U,   /* trimmed gimbal home, 2026-12-08 */
    SERVO_MIN_US = 1000U,
    SERVO_MAX_US = 2000U,
    LEVEL_STEP_US = 100U,
    MAX_LEVEL = 5U,
    RAMP_STEP_US = 5U,
    SIDE_HOLD_FRAMES = 100U,    /* 2 s */
    CENTER_HOLD_FRAMES = 50U,   /* 1 s */
    SERVO_PIN = 5U,
    GPIO_AF_TIM9 = 3U,
    LED_G_PIN = 7U,             /* PF7, active low */
    KEY1_PIN = 0U               /* PA0, active high */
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

static void led(int on)
{
#if defined(SERVO_USE_LEGACY_DEVICE_HEADER)
    if (on) {
        GPIOF->BSRRH = (uint16_t)(1U << LED_G_PIN);   /* reset -> LED on */
    } else {
        GPIOF->BSRRL = (uint16_t)(1U << LED_G_PIN);   /* set -> LED off */
    }
#else
    GPIOF->BSRR = on ? (1U << (LED_G_PIN + 16U)) : (1U << LED_G_PIN);
#endif
}

static int key1_down(void)
{
    return (GPIOA->IDR & (1U << KEY1_PIN)) != 0U;
}

static void move_to(uint32_t target)
{
    uint32_t now = TIM9->CCR1;
    if (target < SERVO_MIN_US) target = SERVO_MIN_US;
    if (target > SERVO_MAX_US) target = SERVO_MAX_US;
    while (now != target) {
        if (now < target) {
            now = (target - now > RAMP_STEP_US) ? now + RAMP_STEP_US : target;
        } else {
            now = (now - target > RAMP_STEP_US) ? now - RAMP_STEP_US : target;
        }
        TIM9->CCR1 = now;
        wait_frame();
    }
}

static void blink(uint32_t times)
{
    while (times-- > 0U) {
        led(1);
        hold(10);   /* 200 ms */
        led(0);
        hold(15);   /* 300 ms */
    }
}

static void wait_key1_press(void)
{
    uint32_t stable = 0U;
    /* wait for release first, then a 60 ms stable press */
    while (stable < 3U) {
        wait_frame();
        stable = key1_down() ? 0U : stable + 1U;
    }
    stable = 0U;
    while (stable < 3U) {
        wait_frame();
        stable = key1_down() ? stable + 1U : 0U;
    }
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

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOFEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM9EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;

    /* PA0 input with pull-down (board also has its own). */
    GPIOA->MODER &= ~(3U << (KEY1_PIN * 2U));
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3U << (KEY1_PIN * 2U))) | (2U << (KEY1_PIN * 2U));

    /* PF7 push-pull output, LED off. */
    led(0);
    GPIOF->OTYPER &= ~(1U << LED_G_PIN);
    GPIOF->MODER = (GPIOF->MODER & ~(3U << (LED_G_PIN * 2U))) | (1U << (LED_G_PIN * 2U));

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

    uint32_t level = 0U;
    for (;;) {
        wait_key1_press();
        if (level < MAX_LEVEL) {
            level++;
        }
        blink(level);
        move_to(SERVO_CENTER_US - LEVEL_STEP_US * level);
        hold(SIDE_HOLD_FRAMES);
        move_to(SERVO_CENTER_US);
        hold(CENTER_HOLD_FRAMES);
        move_to(SERVO_CENTER_US + LEVEL_STEP_US * level);
        hold(SIDE_HOLD_FRAMES);
        move_to(SERVO_CENTER_US);
    }
}
