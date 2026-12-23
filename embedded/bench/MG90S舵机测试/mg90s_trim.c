/*
 * MG90S front-claw position finder on PE6 (TIM9_CH2), 50 Hz PWM.
 * Keeps SG90 gimbal (PE5) parked at 1600 us and motor STBY (PF12) LOW.
 *
 * Controls (standalone buttons OR optional USART1 115200 8N1):
 *   - Reset       -> hold 1500 us (center).
 *   - KEY1 (PA0)  -> +20 us (smooth ramp), short Green blink.
 *   - KEY2 (PC13) -> -20 us (smooth ramp), short Blue blink.
 *   - Serial (optional, 115200 8N1):
 *       '+' or '=' -> +10 us     '-' -> -10 us
 *       ']'        -> +50 us     '[' -> -50 us
 *       'c'        -> 1500 us    's' -> print current us
 *   - Hard clamp: 700..2300 us (Red double blink at boundary).
 *   - Landmark: returning to exact 1500 us gives a 0.6 s Green blink.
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
    SG90_HOME_US    = 1600U,
    MG90S_CENTER_US = 1500U,
    MG90S_MIN_US    = 700U,
    MG90S_MAX_US    = 2300U,
    KEY_STEP_US     = 20U,
    RAMP_STEP_US    = 5U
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

static void gpio_config_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af, uint32_t pupd)
{
    uint32_t reg_idx = pin >> 3U;
    uint32_t shift = (pin & 7U) * 4U;
    port->AFR[reg_idx] = (port->AFR[reg_idx] & ~(0xFU << shift)) | ((af & 0xFU) << shift);
    port->OTYPER &= ~(1U << pin);
    port->PUPDR = (port->PUPDR & ~(3U << (pin * 2U))) | ((pupd & 3U) << (pin * 2U));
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

static int key2_down(void)
{
    return (KEY2_PORT->IDR & (1U << KEY2_PIN)) != 0U;
}

static void uart1_putc(char c)
{
    while ((USART1->SR & USART_SR_TXE) == 0U) {
    }
    USART1->DR = (uint16_t)(uint8_t)c;
}

static void uart1_puts(const char *s)
{
    while (*s != '\0') {
        uart1_putc(*s++);
    }
}

static void uart1_put_u32(uint32_t v)
{
    char buf[12];
    int idx = 0;
    if (v == 0U) {
        uart1_putc('0');
        return;
    }
    while (v > 0U) {
        buf[idx++] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (idx > 0) {
        uart1_putc(buf[--idx]);
    }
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

static void print_pos(uint32_t us, int clamped)
{
    uart1_puts("MG90S (PE6) = ");
    uart1_put_u32(us);
    uart1_puts(" us");
    if (clamped) {
        uart1_puts(" [LIMIT]");
    }
    uart1_puts("\r\n");
}

static uint32_t mg90s_step(uint32_t cur, int32_t delta, uint32_t blink_led)
{
    int32_t next = (int32_t)cur + delta;
    int clamped = 0;
    if (next < (int32_t)MG90S_MIN_US) {
        next = (int32_t)MG90S_MIN_US;
        clamped = 1;
    } else if (next > (int32_t)MG90S_MAX_US) {
        next = (int32_t)MG90S_MAX_US;
        clamped = 1;
    }

    uint32_t target = (uint32_t)next;
    while (cur != target) {
        if (cur < target) {
            cur = (target - cur > RAMP_STEP_US) ? (cur + RAMP_STEP_US) : target;
        } else {
            cur = (cur - target > RAMP_STEP_US) ? (cur - RAMP_STEP_US) : target;
        }
        TIM9->CCR2 = cur;
        wait_frame();
    }

    print_pos(cur, clamped);

    if (clamped) {
        led_set(LED_R_PIN, 1); hold_frames(4); led_set(LED_R_PIN, 0); hold_frames(4);
        led_set(LED_R_PIN, 1); hold_frames(4); led_set(LED_R_PIN, 0);
    } else if (cur == MG90S_CENTER_US) {
        led_set(LED_G_PIN, 1); hold_frames(30); led_set(LED_G_PIN, 0);
    } else {
        led_set(blink_led, 1); hold_frames(5); led_set(blink_led, 0);
    }
    return cur;
}

void Reset_Handler(void)
{
    uint32_t cur_us = MG90S_CENTER_US;
    uint32_t k1_cnt = 0U;
    uint32_t k2_cnt = 0U;
    int k1_fired = 0;
    int k2_fired = 0;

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
                    RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIOEEN |
                    RCC_AHB1ENR_GPIOFEN | RCC_AHB1ENR_GPIOGEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM9EN | RCC_APB2ENR_USART1EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;

    /* Safety locks */
    gpio_config_output(SRAM_CS_PORT, SRAM_CS_PIN, 1);
    gpio_config_output(FLASH_CS_PORT, FLASH_CS_PIN, 1);
    gpio_config_output(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);

    /* LEDs & KEY1/KEY2 */
    gpio_config_output(LED_PORT, LED_R_PIN, 1);
    gpio_config_output(LED_PORT, LED_G_PIN, 1);
    gpio_config_output(LED_PORT, LED_B_PIN, 1);
    KEY1_PORT->MODER &= ~(3U << (KEY1_PIN * 2U));
    KEY1_PORT->PUPDR = (KEY1_PORT->PUPDR & ~(3U << (KEY1_PIN * 2U))) | (2U << (KEY1_PIN * 2U));
    KEY2_PORT->MODER &= ~(3U << (KEY2_PIN * 2U));
    KEY2_PORT->PUPDR = (KEY2_PORT->PUPDR & ~(3U << (KEY2_PIN * 2U))) | (2U << (KEY2_PIN * 2U));

    /* USART1 PA9/PA10 @ 115200 8N1 */
    gpio_config_af(DBG_UART_PORT, DBG_UART_TX_PIN, DBG_UART_AF, 1U);
    gpio_config_af(DBG_UART_PORT, DBG_UART_RX_PIN, DBG_UART_AF, 1U);
    USART1->CR1 = 0U;
    USART1->BRR = 139U;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    /* TIM9 CH1 (PE5 = 1600 us) & CH2 (PE6 = 1500 us) */
    TIM9->CR1 = TIM_CR1_ARPE;
    TIM9->CCER = 0U;
    TIM9->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    TIM9->PSC = (HSI_HZ / TIMER_TICK_HZ) - 1U;
    TIM9->ARR = SERVO_PERIOD_US - 1U;
    TIM9->CCR1 = SG90_HOME_US;
    TIM9->CCR2 = cur_us;
    TIM9->EGR = TIM_EGR_UG;
    TIM9->SR = 0U;
    TIM9->CNT = 0U;

    gpio_config_af(SERVO_GIMBAL_PORT, SERVO_GIMBAL_PIN, SERVO_GPIO_AF, 0U);
    gpio_config_af(SERVO_ARM_PORT, SERVO_ARM_PIN, SERVO_GPIO_AF, 0U);
    TIM9->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM9->CR1 |= TIM_CR1_CEN;

    uart1_puts("\r\n=== MG90S Claw Position Finder (PE6) ===\r\n");
    uart1_puts("KEY1: +20us | KEY2: -20us | RESET: 1500us\r\n");
    uart1_puts("UART: +/- (10us), ]/[ (50us), c (1500us), s (status)\r\n");
    print_pos(cur_us, 0);

    for (;;) {
        wait_frame();

        /* KEY1 -> +20 us */
        if (key1_down()) {
            if (k1_cnt < 20U) k1_cnt++;
            if (k1_cnt == 3U && !k1_fired) {
                k1_fired = 1;
                cur_us = mg90s_step(cur_us, (int32_t)KEY_STEP_US, LED_G_PIN);
            }
        } else {
            k1_cnt = 0U;
            k1_fired = 0;
        }

        /* KEY2 -> -20 us */
        if (key2_down()) {
            if (k2_cnt < 20U) k2_cnt++;
            if (k2_cnt == 3U && !k2_fired) {
                k2_fired = 1;
                cur_us = mg90s_step(cur_us, -(int32_t)KEY_STEP_US, LED_B_PIN);
            }
        } else {
            k2_cnt = 0U;
            k2_fired = 0;
        }

        /* Optional serial tuning */
        while ((USART1->SR & USART_SR_RXNE) != 0U) {
            char ch = (char)(USART1->DR & 0xFFU);
            if (ch == '+' || ch == '=') {
                cur_us = mg90s_step(cur_us, 10, LED_G_PIN);
            } else if (ch == '-') {
                cur_us = mg90s_step(cur_us, -10, LED_B_PIN);
            } else if (ch == ']') {
                cur_us = mg90s_step(cur_us, 50, LED_G_PIN);
            } else if (ch == '[') {
                cur_us = mg90s_step(cur_us, -50, LED_B_PIN);
            } else if (ch == 'c' || ch == 'C') {
                cur_us = mg90s_step(cur_us, (int32_t)MG90S_CENTER_US - (int32_t)cur_us, LED_G_PIN);
            } else if (ch == 's' || ch == 'S') {
                print_pos(cur_us, 0);
            }
        }
    }
}
