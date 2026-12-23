/*
 * MG90S front-mechanism servo bench test on PE6 (TIM9_CH2), 50 Hz PWM.
 * Also keeps SG90 gimbal on PE5 (TIM9_CH1) parked safely at its calibrated home (1600 us),
 * and keeps motor driver STBY (PF12) LOW so motors stay stopped while D24A supplies 5V.
 *
 * Behavior:
 *   - After Reset: PE6 holds 1500 us (center). Green LED blinks slowly.
 *   - Press KEY1 (PA0): soft small-swing test on PE6:
 *       1500 -> 1400 (hold 1 s) -> 1500 (hold 1 s) -> 1600 (hold 1 s) -> 1500 (hold)
 *     Ramp: 5 us per 20 ms frame (100 us in 0.4 s). Hard clamp: 1400..1600 us.
 *   - Press RESET anytime to return immediately to 1500 us center.
 */
#include <stdint.h>
#if defined(SERVO_USE_LEGACY_DEVICE_HEADER)
#include "stm32f4xx.h"
#else
#include "stm32f407xx.h"
#endif

#include "board_pins.h"

enum {
    HSI_HZ          = 16000000U,
    TIMER_TICK_HZ   = 1000000U,
    SERVO_PERIOD_US = 20000U,
    SG90_HOME_US    = 1600U,   /* calibrated gimbal home on PE5 */
    MG90S_CENTER_US = 1500U,   /* initial center on PE6 */
    MG90S_MIN_US    = 1400U,   /* hard safety clamp for bench test */
    MG90S_MAX_US    = 1600U,
    RAMP_STEP_US    = 5U,      /* 5 us per 20 ms -> 100 us in 0.4 s */
    HOLD_FRAMES     = 50U      /* 50 * 20 ms = 1.0 s */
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

static void gpio_write(GPIO_TypeDef *port, uint32_t pin, int high)
{
#if defined(SERVO_USE_LEGACY_DEVICE_HEADER)
    if (high) {
        port->BSRRL = (uint16_t)(1U << pin);
    } else {
        port->BSRRH = (uint16_t)(1U << pin);
    }
#else
    port->BSRR = high ? (1U << pin) : (1U << (pin + 16U));
#endif
}

static void gpio_config_output(GPIO_TypeDef *port, uint32_t pin, int init_high)
{
    gpio_write(port, pin, init_high);
    port->OTYPER &= ~(1U << pin);
    port->PUPDR &= ~(3U << (pin * 2U));
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
}

static void gpio_config_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af)
{
    uint32_t reg_idx = pin >> 3U;
    uint32_t shift = (pin & 7U) * 4U;
    port->AFR[reg_idx] = (port->AFR[reg_idx] & ~(0xFU << shift)) | ((af & 0xFU) << shift);
    port->OTYPER &= ~(1U << pin);
    port->PUPDR &= ~(3U << (pin * 2U));
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
}

static void led_set(uint32_t pin, int on)
{
    gpio_write(LED_PORT, pin, on ? 0 : 1);
}

static int key1_down(void)
{
    return (KEY1_PORT->IDR & (1U << KEY1_PIN)) != 0U;
}

static void wait_frame(void)
{
    while ((TIM9->SR & TIM_SR_UIF) == 0U) {
    }
    TIM9->SR = ~TIM_SR_UIF;
}

static void hold_frames(uint32_t n)
{
    while (n-- > 0U) {
        wait_frame();
    }
}

static void mg90s_move_to(uint32_t target)
{
    uint32_t now = TIM9->CCR2;
    if (target < MG90S_MIN_US) target = MG90S_MIN_US;
    if (target > MG90S_MAX_US) target = MG90S_MAX_US;

    led_set(LED_B_PIN, 1);
    while (now != target) {
        if (now < target) {
            now = (target - now > RAMP_STEP_US) ? (now + RAMP_STEP_US) : target;
        } else {
            now = (now - target > RAMP_STEP_US) ? (now - RAMP_STEP_US) : target;
        }
        TIM9->CCR2 = now;
        wait_frame();
    }
    led_set(LED_B_PIN, 0);
}

static void wait_key1_press(void)
{
    uint32_t stable = 0U;
    uint32_t blink_t = 0U;
    while (stable < 3U) {
        wait_frame();
        blink_t++;
        led_set(LED_G_PIN, ((blink_t / 25U) & 1U) ? 1 : 0);
        stable = key1_down() ? 0U : (stable + 1U);
    }
    stable = 0U;
    while (stable < 3U) {
        wait_frame();
        blink_t++;
        led_set(LED_G_PIN, ((blink_t / 25U) & 1U) ? 1 : 0);
        stable = key1_down() ? (stable + 1U) : 0U;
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

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN |
                    RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOFEN |
                    RCC_AHB1ENR_GPIOGEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM9EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;

    /* Safety locks: SRAM CS & Flash CS HIGH; motor STBY LOW */
    gpio_config_output(SRAM_CS_PORT, SRAM_CS_PIN, 1);
    gpio_config_output(FLASH_CS_PORT, FLASH_CS_PIN, 1);
    gpio_config_output(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);

    /* RGB LEDs off & KEY1 pull-down */
    gpio_config_output(LED_PORT, LED_R_PIN, 1);
    gpio_config_output(LED_PORT, LED_G_PIN, 1);
    gpio_config_output(LED_PORT, LED_B_PIN, 1);
    KEY1_PORT->MODER &= ~(3U << (KEY1_PIN * 2U));
    KEY1_PORT->PUPDR = (KEY1_PORT->PUPDR & ~(3U << (KEY1_PIN * 2U))) | (2U << (KEY1_PIN * 2U));

    /* TIM9 CH1 (PE5 -> SG90 1600 us) & CH2 (PE6 -> MG90S 1500 us), 50 Hz */
    TIM9->CR1 = TIM_CR1_ARPE;
    TIM9->CCER = 0U;
    TIM9->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    TIM9->PSC = (HSI_HZ / TIMER_TICK_HZ) - 1U;
    TIM9->ARR = SERVO_PERIOD_US - 1U;
    TIM9->CCR1 = SG90_HOME_US;
    TIM9->CCR2 = MG90S_CENTER_US;
    TIM9->EGR = TIM_EGR_UG;
    TIM9->SR = 0U;
    TIM9->CNT = 0U;

    gpio_config_af(SERVO_GIMBAL_PORT, SERVO_GIMBAL_PIN, SERVO_GPIO_AF);
    gpio_config_af(SERVO_ARM_PORT, SERVO_ARM_PIN, SERVO_GPIO_AF);

    TIM9->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM9->CR1 |= TIM_CR1_CEN;

    for (;;) {
        wait_key1_press();
        led_set(LED_G_PIN, 1);
        mg90s_move_to(1400U);
        hold_frames(HOLD_FRAMES);
        mg90s_move_to(1500U);
        hold_frames(HOLD_FRAMES);
        mg90s_move_to(1600U);
        hold_frames(HOLD_FRAMES);
        mg90s_move_to(1500U);
        hold_frames(HOLD_FRAMES);
    }
}
