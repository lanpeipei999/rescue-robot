/*
 * Single-motor + quadrature encoder bench test (M1 / D24A Motor_A).
 *
 * Wiring (F407 Batianhu V2 <-> Wheeltec D24A):
 *   PC6  (TIM8_CH1) -> PWMA
 *   PF14            -> AIN1
 *   PF15            -> AIN2
 *   PF12            -> STBY
 *   PE9  (TIM1_CH1) -> E1A
 *   PE11 (TIM1_CH2) -> E1B
 *   GND             -> GND
 *
 * Behavior:
 *   - After Reset: motor is STOPPED (STBY=0, PWM=0). Green LED blinks slowly.
 *   - Spin shaft by hand: Blue LED toggles every 80 encoder counts (instant check).
 *   - Press KEY1 (PA0): runs a safe gentle sequence:
 *       1) Forward  25% PWM (ramped), hold 2.0 s -> stop 1.0 s
 *       2) Forward  50% PWM (ramped), hold 2.0 s -> stop 1.0 s
 *       3) Reverse  25% PWM (ramped), hold 2.0 s -> stop (STBY=0)
 *   - Press RESET anytime for immediate stop.
 *   - Optional USART1 (PA9, CH340 USB, 115200 8N1) prints live ENC & delta every 200 ms.
 */
#include <stdint.h>
#if defined(SERVO_USE_LEGACY_DEVICE_HEADER)
#include "stm32f4xx.h"
#else
#include "stm32f407xx.h"
#endif

#include "board_pins.h"

enum {
    HSI_HZ           = 16000000U,
    PWM_ARR          = 999U,       /* 16 MHz / 1000 = 16 kHz silent PWM */
    PWM_MAX_TEST     = 500U,       /* hard safety cap: 50% duty for bench test */
    PWM_RAMP_STEP    = 10U,        /* +1% per 10 ms -> 0..50% in 0.5 s */
    TICK_MS          = 10U,        /* TIM6 10 ms tick */
    BLUE_BLINK_STEP  = 80U         /* toggle blue LED every 80 encoder counts */
};

void Reset_Handler(void);

static void Fault_Handler(void)
{
    /* Fail-safe: force STBY low and PWM zero on any fault */
    TIM8->CCR1 = 0U;
    TIM8->BDTR = 0U;
#if defined(SERVO_USE_LEGACY_DEVICE_HEADER)
    MOTOR_STBY_PORT->BSRRH = (uint16_t)(1U << MOTOR_STBY_PIN);
#else
    MOTOR_STBY_PORT->BSRR = (1U << (MOTOR_STBY_PIN + 16U));
#endif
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
    port->OSPEEDR = (port->OSPEEDR & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
    port->PUPDR &= ~(3U << (pin * 2U));
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
}

static void gpio_config_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af, uint32_t pupd)
{
    uint32_t reg_idx = pin >> 3U;
    uint32_t shift = (pin & 7U) * 4U;
    port->AFR[reg_idx] = (port->AFR[reg_idx] & ~(0xFU << shift)) | ((af & 0xFU) << shift);
    port->OTYPER &= ~(1U << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
    port->PUPDR = (port->PUPDR & ~(3U << (pin * 2U))) | ((pupd & 3U) << (pin * 2U));
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
}

static void led_set(uint32_t pin, int on)
{
    gpio_write(LED_PORT, pin, on ? 0 : 1); /* Batianhu RGB LEDs are active LOW */
}

static int key1_down(void)
{
    return (KEY1_PORT->IDR & (1U << KEY1_PIN)) != 0U;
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

static void uart1_put_i32(int32_t v)
{
    char buf[12];
    int idx = 0;
    uint32_t uv;
    if (v < 0) {
        uart1_putc('-');
        uv = (uint32_t)(-(v + 1)) + 1U;
    } else {
        uv = (uint32_t)v;
    }
    if (uv == 0U) {
        uart1_putc('0');
        return;
    }
    while (uv > 0U) {
        buf[idx++] = (char)('0' + (uv % 10U));
        uv /= 10U;
    }
    while (idx > 0) {
        uart1_putc(buf[--idx]);
    }
}

typedef struct {
    uint16_t last_cnt;
    int32_t  total_cnt;
    int32_t  delta_200ms;
    int32_t  blue_accum;
    int      blue_state;
    uint32_t tick_count;
} enc_state_t;

static void wait_10ms(enc_state_t *st, const char *label, uint32_t pwm_val)
{
    while ((TIM6->SR & TIM_SR_UIF) == 0U) {
    }
    TIM6->SR = ~TIM_SR_UIF;

    uint16_t now = (uint16_t)TIM1->CNT;
    int16_t diff = (int16_t)(now - st->last_cnt);
    st->last_cnt = now;
    st->total_cnt += (int32_t)diff;
    st->delta_200ms += (int32_t)diff;

    int32_t abs_diff = (diff >= 0) ? (int32_t)diff : -(int32_t)diff;
    st->blue_accum += abs_diff;
    if (st->blue_accum >= (int32_t)BLUE_BLINK_STEP) {
        st->blue_accum %= (int32_t)BLUE_BLINK_STEP;
        st->blue_state = !st->blue_state;
        led_set(LED_B_PIN, st->blue_state);
    }

    st->tick_count++;
    if ((st->tick_count % 20U) == 0U) {
        uart1_puts(label);
        uart1_puts(" PWM=");
        uart1_put_i32((int32_t)pwm_val);
        uart1_puts(" ENC=");
        uart1_put_i32(st->total_cnt);
        uart1_puts(" d200ms=");
        uart1_put_i32(st->delta_200ms);
        uart1_puts("\r\n");
        st->delta_200ms = 0;
    }
}

static void motor1_stop(int disable_stby)
{
    TIM8->CCR1 = 0U;
    gpio_write(M1_IN1_PORT, M1_IN1_PIN, 0);
    gpio_write(M1_IN2_PORT, M1_IN2_PIN, 0);
    if (disable_stby) {
        gpio_write(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);
    }
    led_set(LED_R_PIN, 0);
}

static void motor1_run_step(enc_state_t *st, int dir, uint32_t target_pwm,
                            uint32_t hold_ticks, const char *label)
{
    if (target_pwm > PWM_MAX_TEST) {
        target_pwm = PWM_MAX_TEST;
    }

    gpio_write(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 1);
    if (dir > 0) {
        gpio_write(M1_IN1_PORT, M1_IN1_PIN, 1);
        gpio_write(M1_IN2_PORT, M1_IN2_PIN, 0);
    } else if (dir < 0) {
        gpio_write(M1_IN1_PORT, M1_IN1_PIN, 0);
        gpio_write(M1_IN2_PORT, M1_IN2_PIN, 1);
    } else {
        gpio_write(M1_IN1_PORT, M1_IN1_PIN, 0);
        gpio_write(M1_IN2_PORT, M1_IN2_PIN, 0);
    }

    led_set(LED_R_PIN, (dir != 0 && target_pwm > 0U) ? 1 : 0);

    uint32_t cur = TIM8->CCR1;
    while (cur != target_pwm) {
        if (cur < target_pwm) {
            cur = (target_pwm - cur > PWM_RAMP_STEP) ? (cur + PWM_RAMP_STEP) : target_pwm;
        } else {
            cur = (cur - target_pwm > PWM_RAMP_STEP) ? (cur - PWM_RAMP_STEP) : target_pwm;
        }
        TIM8->CCR1 = cur;
        wait_10ms(st, label, cur);
    }

    while (hold_ticks-- > 0U) {
        if (dir < 0) {
            led_set(LED_G_PIN, ((hold_ticks / 10U) & 1U) ? 1 : 0);
        } else if (dir > 0) {
            led_set(LED_G_PIN, 1);
        } else {
            led_set(LED_G_PIN, 0);
        }
        wait_10ms(st, label, cur);
    }
}

static void wait_key1_press(enc_state_t *st)
{
    uint32_t stable = 0U;
    while (stable < 5U) {
        led_set(LED_G_PIN, ((st->tick_count / 50U) & 1U) ? 1 : 0);
        wait_10ms(st, "IDLE", 0U);
        stable = key1_down() ? 0U : (stable + 1U);
    }
    stable = 0U;
    while (stable < 5U) {
        led_set(LED_G_PIN, ((st->tick_count / 50U) & 1U) ? 1 : 0);
        wait_10ms(st, "IDLE", 0U);
        stable = key1_down() ? (stable + 1U) : 0U;
    }
}

void Reset_Handler(void)
{
    __disable_irq();
    SCB->VTOR = FLASH_BASE;
    __DSB();
    __ISB();

    /* Use HSI 16 MHz, no prescalers (AHB = APB1 = APB2 = 16 MHz) */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
    }
    RCC->CFGR &= ~RCC_CFGR_SW;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {
    }
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);

    /* Enable GPIOA/B/C/E/F/G, TIM1, TIM8, TIM6, USART1 clocks */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN |
                    RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIOEEN |
                    RCC_AHB1ENR_GPIOFEN | RCC_AHB1ENR_GPIOGEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_TIM8EN | RCC_APB2ENR_USART1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;
    (void)RCC->APB1ENR;

    /* 1. Safety locks: keep unused external SRAM & SPI Flash deselected (Hi-Z) */
    gpio_config_output(SRAM_CS_PORT, SRAM_CS_PIN, 1);
    gpio_config_output(FLASH_CS_PORT, FLASH_CS_PIN, 1);

    /* 2. Motor M1 direction & STBY (all LOW = safe off) */
    gpio_config_output(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);
    gpio_config_output(M1_IN1_PORT, M1_IN1_PIN, 0);
    gpio_config_output(M1_IN2_PORT, M1_IN2_PIN, 0);

    /* 3. RGB LEDs off (active LOW) & KEY1 PA0 pull-down input */
    gpio_config_output(LED_PORT, LED_R_PIN, 1);
    gpio_config_output(LED_PORT, LED_G_PIN, 1);
    gpio_config_output(LED_PORT, LED_B_PIN, 1);

    KEY1_PORT->MODER &= ~(3U << (KEY1_PIN * 2U));
    KEY1_PORT->PUPDR = (KEY1_PORT->PUPDR & ~(3U << (KEY1_PIN * 2U))) | (2U << (KEY1_PIN * 2U));

    /* 4. USART1 TX on PA9 @ 115200 bps (16 MHz / 115200 = 138.89 -> 139) */
    gpio_config_af(DBG_UART_PORT, DBG_UART_TX_PIN, DBG_UART_AF, 1U);
    USART1->CR1 = 0U;
    USART1->BRR = 139U;
    USART1->CR1 = USART_CR1_TE | USART_CR1_UE;

    /* 5. TIM8_CH1 on PC6 -> 16 kHz PWM, duty 0 */
    TIM8->CR1 = TIM_CR1_ARPE;
    TIM8->CCER = 0U;
    TIM8->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE;
    TIM8->PSC = 0U;
    TIM8->ARR = PWM_ARR;
    TIM8->CCR1 = 0U;
    TIM8->BDTR = TIM_BDTR_MOE;
    TIM8->EGR = TIM_EGR_UG;
    TIM8->SR = 0U;
    gpio_config_af(MOTOR_PWM_PORT, M1_PWM_PIN, MOTOR_PWM_AF, 0U);
    TIM8->CCER = TIM_CCER_CC1E;
    TIM8->CR1 |= TIM_CR1_CEN;

    /* 6. TIM1 Encoder Mode 3 on PE9 (CH1) & PE11 (CH2), pull-up + digital filter */
    gpio_config_af(M1_ENC_PORT, M1_ENC_A_PIN, M1_ENC_AF, 1U);
    gpio_config_af(M1_ENC_PORT, M1_ENC_B_PIN, M1_ENC_AF, 1U);
    TIM1->CR1 = 0U;
    TIM1->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1; /* Encoder mode 3: both edges */
    TIM1->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 | (6U << 4U) | (6U << 12U);
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM1->PSC = 0U;
    TIM1->ARR = 0xFFFFU;
    TIM1->CNT = 0U;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0U;
    TIM1->CR1 |= TIM_CR1_CEN;

    /* 7. TIM6 10 ms tick (16 MHz / 16 = 1 MHz; ARR = 9999 -> 10 ms) */
    TIM6->CR1 = TIM_CR1_ARPE;
    TIM6->PSC = (HSI_HZ / 1000000U) - 1U;
    TIM6->ARR = (TICK_MS * 1000U) - 1U;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0U;
    TIM6->CR1 |= TIM_CR1_CEN;

    enc_state_t st;
    st.last_cnt = (uint16_t)TIM1->CNT;
    st.total_cnt = 0;
    st.delta_200ms = 0;
    st.blue_accum = 0;
    st.blue_state = 0;
    st.tick_count = 0U;

    uart1_puts("\r\n=== M1 (Motor_A) Bench Test Ready ===\r\n");
    uart1_puts("Spin shaft by hand to test TIM1 encoder (Blue LED blinks).\r\n");
    uart1_puts("Press KEY1 (PA0) to run Fwd 25% -> Fwd 50% -> Rev 25%.\r\n");

    for (;;) {
        motor1_stop(1);
        wait_key1_press(&st);

        uart1_puts("--- START SEQUENCE ---\r\n");
        motor1_run_step(&st, +1, 250U, 200U, "FWD_25");  /* 25% fwd, 2 s */
        motor1_run_step(&st,  0,   0U, 100U, "STOP_1");  /* stop 1 s */
        motor1_run_step(&st, +1, 500U, 200U, "FWD_50");  /* 50% fwd, 2 s */
        motor1_run_step(&st,  0,   0U, 100U, "STOP_2");  /* stop 1 s */
        motor1_run_step(&st, -1, 250U, 200U, "REV_25");  /* 25% rev, 2 s */
        motor1_run_step(&st,  0,   0U,  50U, "DONE  ");  /* stop 0.5 s */
        motor1_stop(1);
        uart1_puts("--- SEQUENCE DONE ---\r\n");
    }
}
