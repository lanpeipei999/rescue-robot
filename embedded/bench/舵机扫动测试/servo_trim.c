/*
 * SG90 gimbal center fine-tune on PE5 (TIM9_CH1), 50 Hz PWM.
 *
 * Reset -> ramp to 1500 us and hold.
 * KEY1 (PA0, high when pressed)  -> +10 us (B side, camera tilts down)
 * KEY2 (PC13, high when pressed) -> -10 us (A side, camera tilts up)
 * Every press blinks the green LED (PF7) once.
 * Reaching exactly 1500 us gives a long 1 s blink as a landmark.
 * Clamp 1300..1700 us (double blink at limit). Current value = TIM9->CCR1.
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
    SERVO_MIN_US = 1300U,
    SERVO_MAX_US = 1700U,
    TRIM_STEP_US = 10U,
    SERVO_PIN = 5U,
    GPIO_AF_TIM9 = 3U,
    LED_G_PIN = 7U,     /* PF7, active low */
    KEY1_PIN = 0U,      /* PA0, active high */
    KEY2_PIN = 13U      /* PC13, active high */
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
        GPIOF->BSRRH = (uint16_t)(1U << LED_G_PIN);
    } else {
        GPIOF->BSRRL = (uint16_t)(1U << LED_G_PIN);
    }
#else
    GPIOF->BSRR = on ? (1U << (LED_G_PIN + 16U)) : (1U << LED_G_PIN);
#endif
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

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOCEN
                  | RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOFEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM9EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;

    GPIOA->MODER &= ~(3U << (KEY1_PIN * 2U));
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3U << (KEY1_PIN * 2U))) | (2U << (KEY1_PIN * 2U));
    GPIOC->MODER &= ~(3U << (KEY2_PIN * 2U));
    GPIOC->PUPDR = (GPIOC->PUPDR & ~(3U << (KEY2_PIN * 2U))) | (2U << (KEY2_PIN * 2U));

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

    uint32_t us = SERVO_CENTER_US;
    uint32_t k1_cnt = 0U, k2_cnt = 0U;
    int k1_latched = 0, k2_latched = 0;

    for (;;) {
        wait_frame();
        int k1 = (GPIOA->IDR & (1U << KEY1_PIN)) != 0U;
        int k2 = (GPIOC->IDR & (1U << KEY2_PIN)) != 0U;
        k1_cnt = k1 ? k1_cnt + 1U : 0U;
        k2_cnt = k2 ? k2_cnt + 1U : 0U;
        if (!k1) k1_latched = 0;
        if (!k2) k2_latched = 0;

        int32_t delta = 0;
        if (k1_cnt >= 3U && !k1_latched) { k1_latched = 1; delta = +(int32_t)TRIM_STEP_US; }
        if (k2_cnt >= 3U && !k2_latched) { k2_latched = 1; delta = -(int32_t)TRIM_STEP_US; }
        if (delta == 0) {
            continue;
        }

        int32_t next = (int32_t)us + delta;
        if (next < (int32_t)SERVO_MIN_US || next > (int32_t)SERVO_MAX_US) {
            led(1); hold(3); led(0); hold(3); led(1); hold(3); led(0);  /* limit: double blink */
            continue;
        }
        us = (uint32_t)next;
        TIM9->CCR1 = us;

        if (us == SERVO_CENTER_US) {
            led(1); hold(50); led(0);   /* back at 1500: long blink */
        } else {
            led(1); hold(5); led(0);    /* normal step: short blink */
        }
    }
}
