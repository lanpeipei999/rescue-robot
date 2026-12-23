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

/* The F407 SRAM1 and SRAM2 form a contiguous 128 KiB region. */
__attribute__((used, section("RESET"), aligned(512)))
const uintptr_t vector_table[16] = {
    SRAM1_BASE + 128U * 1024U,
    (uintptr_t)Reset_Handler,
    [2] = (uintptr_t)Fault_Handler, /* NMI */
    [3] = (uintptr_t)Fault_Handler, /* HardFault */
    [4] = (uintptr_t)Fault_Handler, /* MemManage */
    [5] = (uintptr_t)Fault_Handler, /* BusFault */
    [6] = (uintptr_t)Fault_Handler  /* UsageFault */
};

void Reset_Handler(void)
{
    __disable_irq();
    SCB->VTOR = FLASH_BASE;
    __DSB();
    __ISB();

    /* Use the internal 16 MHz oscillator and divide neither AHB nor APB2. */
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

    /* TIM9 channel 1, active-high PWM mode 1, one count per microsecond. */
    TIM9->CR1 = TIM_CR1_ARPE;
    TIM9->CCER = 0U;
    TIM9->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE;
    TIM9->PSC = HSI_HZ / TIMER_TICK_HZ - 1U;
    TIM9->ARR = SERVO_PERIOD_US - 1U;
    TIM9->CCR1 = SERVO_CENTER_US;
    TIM9->EGR = TIM_EGR_UG;
    TIM9->SR = 0U;
    /* Begin in the low phase so the first high pulse also has full width. */
    TIM9->CNT = SERVO_CENTER_US;

    /* Only PE5 is switched to an alternate function. PE6 is untouched. */
    const uint32_t af_shift = SERVO_PIN * 4U;
    GPIOE->AFR[0] = (GPIOE->AFR[0] & ~(0xFU << af_shift))
                  | (GPIO_AF_TIM9 << af_shift);
    GPIOE->OTYPER &= ~(1U << SERVO_PIN);
    GPIOE->PUPDR &= ~GPIO_PUPDR_PUPDR5;
    GPIOE->MODER = (GPIOE->MODER & ~GPIO_MODER_MODER5) | GPIO_MODER_MODER5_1;

    TIM9->CCER = TIM_CCER_CC1E;
    TIM9->CR1 |= TIM_CR1_CEN;

    for (;;) {
        __NOP();
    }
}
