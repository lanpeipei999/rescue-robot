/*
 * 4-Wheel (M1..M4) Roll-Call Self-Test + Simultaneous Closed-Loop Speed PID
 * Target: WildFire STM32F407ZGT6 Batianhu V2 + Wheeltec D24A + 4x JGA25-370 (12V 169RPM 35.5:1)
 *
 * Calibrated defaults (from M1 bench tuning, 2026-12-09):
 *   50 Hz (20 ms) PI + Feedforward: Kp=0.60, Ki=0.15, Kff=0.70, PWM_LIMIT=980 (16 kHz TIM8).
 *   Also parks SG90 (PE5=1600 us) & MG90S (PE6=1500 us) on TIM9 if servos stay plugged in.
 *
 * Controls (standalone KEY1/KEY2 OR USART1 115200 8N1):
 *   - Reset        : ALL 4 motors STOPPED (STBY=0, PWM=0). Green LED slow blink.
 *   - KEY1 (1st)   : Sequential Roll-Call (M1 -> M2 -> M3 -> M4), +25% 0.5 s each,
 *                    auto-checks all 4 hardware encoders (TIM1/TIM4/TIM2/TIM3) & signs.
 *   - KEY1 (next)  : Toggle All-4 Closed-Loop PID @ 80 RPM <-> STOP.
 *   - KEY2 (PC13)  : Immediate ALL STOP / clear fault.
 *   - Serial (115200 8N1):
 *       'c' = run 4-wheel roll-call & calibrate signs
 *       '1'..'4' = run ONLY M1 / M2 / M3 / M4 at 80 RPM closed-loop
 *       'a' = ALL 4 wheels +80 RPM   'f' = ALL 4 wheels +110 RPM
 *       'r' = ALL 4 wheels -80 RPM   '0' = ALL STOP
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
    PWM_ARR         = 999U,         /* 16 kHz silent PWM on TIM8 */
    PWM_LIMIT       = 980,          /* 98% max closed-loop PWM */
    LOOP_MS         = 20U,          /* 50 Hz velocity PID */
    COUNTS_PER_REV  = 1562,         /* 11 PPR * 4 * 35.5 */
    RAMP_DRPM_STEP  = 30,           /* 150 RPM/s soft ramp */
    KP_Q100         = 60,
    KI_Q100         = 15,
    KFF_Q100        = 70,
    I_ACCUM_LIMIT   = 50000,
    STALL_TICKS_MAX = 50U,          /* 1.0 s stall / encoder loss protection */
    SG90_HOME_US    = 1600U,
    MG90S_CENTER_US = 1500U
};

void Reset_Handler(void);

static void Fault_Handler(void)
{
    TIM8->CCR1 = 0U;
    TIM8->CCR2 = 0U;
    TIM8->CCR3 = 0U;
    TIM8->CCR4 = 0U;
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

static void uart1_put_drpm(int32_t drpm)
{
    if (drpm < 0) {
        uart1_putc('-');
        drpm = -drpm;
    }
    uart1_put_i32(drpm / 10);
    uart1_putc('.');
    uart1_putc((char)('0' + (drpm % 10)));
}

static void wait_20ms(void)
{
    while ((TIM6->SR & TIM_SR_UIF) == 0U) {
    }
    TIM6->SR = ~TIM_SR_UIF;
}

static void config_encoder_timer(TIM_TypeDef *tim)
{
    tim->CR1 = 0U;
    tim->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1; /* Encoder mode 3: TI1 & TI2 */
    tim->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 | (6U << 4U) | (6U << 12U);
    tim->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    tim->PSC = 0U;
    tim->ARR = 0xFFFFU; /* 16-bit wrap for all 4 timers including TIM2 */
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
    gpio_write(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 1);
    /* Calibrated forward polarity (2026-12-09): pwm > 0 -> IN1=0, IN2=1 (car forward) */
    if (pwm > 0) {
        if (pwm > PWM_LIMIT) pwm = PWM_LIMIT;
        gpio_write(p1, pin1, 0);
        gpio_write(p2, pin2, 1);
        *ccr = (uint32_t)pwm;
    } else {
        pwm = -pwm;
        if (pwm > PWM_LIMIT) pwm = PWM_LIMIT;
        gpio_write(p1, pin1, 1);
        gpio_write(p2, pin2, 0);
        *ccr = (uint32_t)pwm;
    }
}

static void motors_all_disable(void)
{
    int i;
    for (i = 0; i < 4; i++) {
        motor_apply_pwm(i, 0);
    }
    gpio_write(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);
}

typedef struct {
    uint16_t last_cnt;
    int32_t  enc_sign;     /* 0=uncalibrated, +1 or -1 */
    int32_t  target_drpm;
    int32_t  ref_drpm;
    int32_t  meas_drpm;
    int32_t  i_accum;
    int32_t  last_pwm;
    uint32_t stall_ticks;
    int      ok;
} wheel_t;

typedef struct {
    wheel_t  w[4];
    int      calibrated;
    int      running;
    int      fault_wheel;  /* -1 = none, 0..3 = faulted motor index */
    uint32_t tick;
    int      k1_prev;
    int      k2_prev;
    uint32_t k1_hold;
    uint32_t k2_hold;
} quad_app_t;

static void stop_all(quad_app_t *app)
{
    int i;
    motors_all_disable();
    app->running = 0;
    app->fault_wheel = -1;
    for (i = 0; i < 4; i++) {
        app->w[i].target_drpm = 0;
        app->w[i].ref_drpm = 0;
        app->w[i].i_accum = 0;
        app->w[i].last_pwm = 0;
        app->w[i].stall_ticks = 0U;
    }
    uart1_puts("ALL STOP\r\n");
}

static int run_roll_call(quad_app_t *app)
{
    int i;
    int pass_cnt = 0;
    uint32_t k;

    stop_all(app);
    uart1_puts("\r\n=== 4-WHEEL ROLL-CALL (M1->M2->M3->M4, +25% 0.5s each) ===\r\n");

    for (i = 0; i < 4; i++) {
        uint16_t prev = read_enc_cnt(i);
        int32_t sum_d = 0;
        int32_t abs_d;

        led_set(LED_B_PIN, 1);
        led_set(LED_G_PIN, 0);
        led_set(LED_R_PIN, 0);
        motor_apply_pwm(i, 250);

        for (k = 0U; k < 25U; k++) { /* 25 * 20 ms = 500 ms */
            wait_20ms();
            uint16_t now = read_enc_cnt(i);
            int16_t d = (int16_t)(now - prev);
            prev = now;
            sum_d += (int32_t)d;
        }
        motor_apply_pwm(i, 0);
        gpio_write(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);
        led_set(LED_B_PIN, 0);

        abs_d = (sum_d >= 0) ? sum_d : -sum_d;
        uart1_puts("  M");
        uart1_put_i32(i + 1);
        if (abs_d >= 20) {
            app->w[i].enc_sign = (sum_d > 0) ? 1 : -1;
            app->w[i].ok = 1;
            pass_cnt++;
            led_set(LED_G_PIN, 1);
            uart1_puts(" PASS | raw_delta=");
            uart1_put_i32(sum_d);
            uart1_puts(" -> ENC_SIGN=");
            uart1_put_i32(app->w[i].enc_sign);
            uart1_puts("\r\n");
        } else {
            app->w[i].enc_sign = 0;
            app->w[i].ok = 0;
            led_set(LED_R_PIN, 1);
            uart1_puts(" FAIL | raw_delta=");
            uart1_put_i32(sum_d);
            uart1_puts(" (check motor/encoder wires!)\r\n");
        }

        /* 0.6 s pause between wheels so user sees each wheel clearly */
        for (k = 0U; k < 30U; k++) {
            wait_20ms();
            app->w[i].last_cnt = read_enc_cnt(i);
        }
        led_set(LED_G_PIN, 0);
        led_set(LED_R_PIN, 0);
    }

    for (i = 0; i < 4; i++) {
        app->w[i].last_cnt = read_enc_cnt(i);
    }
    app->calibrated = (pass_cnt == 4) ? 1 : 0;

    uart1_puts("=== ROLL-CALL DONE: ");
    uart1_put_i32(pass_cnt);
    uart1_puts("/4 PASS ===\r\n");
    if (pass_cnt == 4) {
        uart1_puts("Press KEY1 (or send 'a'/'r'/'1'..'4') to run closed-loop PID!\r\n");
    } else {
        uart1_puts("Fix failed wheel(s) and re-run roll-call ('c' or KEY1).\r\n");
    }
    return pass_cnt;
}

static void start_targets(quad_app_t *app, int32_t m1, int32_t m2, int32_t m3, int32_t m4)
{
    int32_t t[4];
    int i;
    t[0] = m1 * 10;
    t[1] = m2 * 10;
    t[2] = m3 * 10;
    t[3] = m4 * 10;

    app->fault_wheel = -1;
    for (i = 0; i < 4; i++) {
        if (t[i] != 0 && app->w[i].enc_sign == 0) {
            uart1_puts("Motor M");
            uart1_put_i32(i + 1);
            uart1_puts(" not calibrated! Running roll-call first...\r\n");
            if (run_roll_call(app) == 0 || app->w[i].enc_sign == 0) {
                return;
            }
            break;
        }
    }

    app->running = 0;
    for (i = 0; i < 4; i++) {
        app->w[i].target_drpm = t[i];
        app->w[i].stall_ticks = 0U;
        if (t[i] == 0) {
            app->w[i].ref_drpm = 0;
            app->w[i].i_accum = 0;
            motor_apply_pwm(i, 0);
        } else {
            app->running = 1;
        }
    }
    if (!app->running) {
        motors_all_disable();
    }
    uart1_puts("SET RPM: M1="); uart1_put_i32(m1);
    uart1_puts(" M2="); uart1_put_i32(m2);
    uart1_puts(" M3="); uart1_put_i32(m3);
    uart1_puts(" M4="); uart1_put_i32(m4);
    uart1_puts("\r\n");
}

static void handle_serial_rx(quad_app_t *app)
{
    while ((USART1->SR & USART_SR_RXNE) != 0U) {
        char ch = (char)(USART1->DR & 0xFFU);
        switch (ch) {
            case '0': stop_all(app); break;
            case 'c': case 'C': run_roll_call(app); break;
            case '1': start_targets(app, 80,  0,  0,  0); break;
            case '2': start_targets(app,  0, 80,  0,  0); break;
            case '3': start_targets(app,  0,  0, 80,  0); break;
            case '4': start_targets(app,  0,  0,  0, 80); break;
            case 'a': case 'A': start_targets(app,  80,  80,  80,  80); break;
            case 'f': case 'F': start_targets(app, 110, 110, 110, 110); break;
            case 'r': case 'R': start_targets(app, -80, -80, -80, -80); break;
            default: break;
        }
    }
}

void Reset_Handler(void)
{
    quad_app_t app;
    int i;

    __disable_irq();
    SCB->VTOR = FLASH_BASE;
    __DSB();
    __ISB();

    /* HSI 16 MHz */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
    }
    RCC->CFGR &= ~RCC_CFGR_SW;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {
    }
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN |
                    RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIODEN |
                    RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOFEN |
                    RCC_AHB1ENR_GPIOGEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_TIM8EN |
                    RCC_APB2ENR_TIM9EN | RCC_APB2ENR_USART1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN |
                    RCC_APB1ENR_TIM4EN | RCC_APB1ENR_TIM6EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;
    (void)RCC->APB1ENR;

    /* 1. Safety locks: SRAM CS & Flash CS HIGH; STBY LOW */
    gpio_config_output(SRAM_CS_PORT, SRAM_CS_PIN, 1);
    gpio_config_output(FLASH_CS_PORT, FLASH_CS_PIN, 1);
    gpio_config_output(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);

    /* 2. All 8 motor direction pins LOW */
    gpio_config_output(M1_IN1_PORT, M1_IN1_PIN, 0);
    gpio_config_output(M1_IN2_PORT, M1_IN2_PIN, 0);
    gpio_config_output(M2_IN1_PORT, M2_IN1_PIN, 0);
    gpio_config_output(M2_IN2_PORT, M2_IN2_PIN, 0);
    gpio_config_output(M3_IN1_PORT, M3_IN1_PIN, 0);
    gpio_config_output(M3_IN2_PORT, M3_IN2_PIN, 0);
    gpio_config_output(M4_IN1_PORT, M4_IN1_PIN, 0);
    gpio_config_output(M4_IN2_PORT, M4_IN2_PIN, 0);

    /* 3. RGB LEDs off & KEY1/KEY2 pull-down */
    gpio_config_output(LED_PORT, LED_R_PIN, 1);
    gpio_config_output(LED_PORT, LED_G_PIN, 1);
    gpio_config_output(LED_PORT, LED_B_PIN, 1);
    KEY1_PORT->MODER &= ~(3U << (KEY1_PIN * 2U));
    KEY1_PORT->PUPDR = (KEY1_PORT->PUPDR & ~(3U << (KEY1_PIN * 2U))) | (2U << (KEY1_PIN * 2U));
    KEY2_PORT->MODER &= ~(3U << (KEY2_PIN * 2U));
    KEY2_PORT->PUPDR = (KEY2_PORT->PUPDR & ~(3U << (KEY2_PIN * 2U))) | (2U << (KEY2_PIN * 2U));

    /* 4. USART1 PA9/PA10 @ 115200 8N1 */
    gpio_config_af(DBG_UART_PORT, DBG_UART_TX_PIN, DBG_UART_AF, 1U);
    gpio_config_af(DBG_UART_PORT, DBG_UART_RX_PIN, DBG_UART_AF, 1U);
    USART1->CR1 = 0U;
    USART1->BRR = 139U;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    /* 5. TIM8 CH1..4 on PC6..PC9 -> 16 kHz PWM */
    TIM8->CR1 = TIM_CR1_ARPE;
    TIM8->CCER = 0U;
    TIM8->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    TIM8->CCMR2 = TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3PE |
                  TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4PE;
    TIM8->PSC = 0U;
    TIM8->ARR = PWM_ARR;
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

    /* 6. TIM9 park SG90 (PE5=1600) & MG90S (PE6=1500) safely if plugged in */
    TIM9->CR1 = TIM_CR1_ARPE;
    TIM9->CCER = 0U;
    TIM9->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    TIM9->PSC = (HSI_HZ / 1000000U) - 1U;
    TIM9->ARR = 20000U - 1U;
    TIM9->CCR1 = SG90_HOME_US;
    TIM9->CCR2 = MG90S_CENTER_US;
    TIM9->EGR = TIM_EGR_UG;
    TIM9->SR = 0U;
    gpio_config_af(SERVO_GIMBAL_PORT, SERVO_GIMBAL_PIN, SERVO_GPIO_AF, 0U);
    gpio_config_af(SERVO_ARM_PORT, SERVO_ARM_PIN, SERVO_GPIO_AF, 0U);
    TIM9->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM9->CR1 |= TIM_CR1_CEN;

    /* 7. Four hardware quadrature encoders (all 5V-tolerant FT pins) */
    gpio_config_af(M1_ENC_PORT,   M1_ENC_A_PIN, M1_ENC_AF, 1U); /* PE9  TIM1_CH1 */
    gpio_config_af(M1_ENC_PORT,   M1_ENC_B_PIN, M1_ENC_AF, 1U); /* PE11 TIM1_CH2 */
    gpio_config_af(M2_ENC_PORT,   M2_ENC_A_PIN, M2_ENC_AF, 1U); /* PD12 TIM4_CH1 */
    gpio_config_af(M2_ENC_PORT,   M2_ENC_B_PIN, M2_ENC_AF, 1U); /* PD13 TIM4_CH2 */
    gpio_config_af(M3_ENC_A_PORT, M3_ENC_A_PIN, M3_ENC_AF, 1U); /* PA15 TIM2_CH1 */
    gpio_config_af(M3_ENC_B_PORT, M3_ENC_B_PIN, M3_ENC_AF, 1U); /* PB3  TIM2_CH2 */
    gpio_config_af(M4_ENC_PORT,   M4_ENC_A_PIN, M4_ENC_AF, 1U); /* PB4  TIM3_CH1 */
    gpio_config_af(M4_ENC_PORT,   M4_ENC_B_PIN, M4_ENC_AF, 1U); /* PB5  TIM3_CH2 */
    config_encoder_timer(TIM1);
    config_encoder_timer(TIM4);
    config_encoder_timer(TIM2);
    config_encoder_timer(TIM3);

    /* 8. TIM6 20 ms control loop tick (50 Hz) */
    TIM6->CR1 = TIM_CR1_ARPE;
    TIM6->PSC = (HSI_HZ / 1000000U) - 1U;
    TIM6->ARR = (LOOP_MS * 1000U) - 1U;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0U;
    TIM6->CR1 |= TIM_CR1_CEN;

    /* Explicit init (no C runtime .bss/.data startup) */
    app.calibrated  = 0;
    app.running     = 0;
    app.fault_wheel = -1;
    app.tick        = 0U;
    app.k1_prev     = 0;
    app.k2_prev     = 0;
    app.k1_hold     = 0U;
    app.k2_hold     = 0U;
    for (i = 0; i < 4; i++) {
        app.w[i].last_cnt    = read_enc_cnt(i);
        app.w[i].enc_sign    = 0;
        app.w[i].target_drpm = 0;
        app.w[i].ref_drpm    = 0;
        app.w[i].meas_drpm   = 0;
        app.w[i].i_accum     = 0;
        app.w[i].last_pwm    = 0;
        app.w[i].stall_ticks = 0U;
        app.w[i].ok          = 0;
    }

    uart1_puts("\r\n=== 4-Wheel Closed-Loop PID Bench Test Ready ===\r\n");
    uart1_puts("KEY1: 1st=Roll-Call M1..M4 | next=Toggle ALL 80 RPM\r\n");
    uart1_puts("KEY2: ALL STOP | UART: c=RollCall, 1..4=Single, a=All80, f=All110, r=Rev80, 0=Stop\r\n");

    for (;;) {
        wait_20ms();
        app.tick++;
        handle_serial_rx(&app);

        /* Debounced KEY1 */
        if (key1_down()) {
            if (app.k1_hold < 10U) app.k1_hold++;
            if (app.k1_hold == 3U && !app.k1_prev) {
                app.k1_prev = 1;
                if (!app.calibrated) {
                    run_roll_call(&app);
                } else if (!app.running) {
                    start_targets(&app, 80, 80, 80, 80);
                } else {
                    stop_all(&app);
                }
            }
        } else {
            app.k1_hold = 0U;
            app.k1_prev = 0;
        }

        /* Debounced KEY2: immediate stop / clear fault */
        if (key2_down()) {
            if (app.k2_hold < 10U) app.k2_hold++;
            if (app.k2_hold == 3U && !app.k2_prev) {
                app.k2_prev = 1;
                stop_all(&app);
            }
        } else {
            app.k2_hold = 0U;
            app.k2_prev = 0;
        }

        /* Read all 4 quadrature encoders */
        for (i = 0; i < 4; i++) {
            uint16_t now = read_enc_cnt(i);
            int16_t raw_d = (int16_t)(now - app.w[i].last_cnt);
            int32_t sgn = (app.w[i].enc_sign != 0) ? app.w[i].enc_sign : 1;
            app.w[i].last_cnt = now;
            app.w[i].meas_drpm = ((int32_t)raw_d * sgn * 30000) / COUNTS_PER_REV;
        }

        if (app.fault_wheel >= 0) {
            motors_all_disable();
            led_set(LED_G_PIN, 0);
            led_set(LED_R_PIN, ((app.tick / 5U) & 1U) ? 1 : 0);
            continue;
        }

        if (!app.running) {
            motors_all_disable();
            led_set(LED_R_PIN, 0);
            led_set(LED_G_PIN, ((app.tick / 25U) & 1U) ? 1 : 0);
            continue;
        }

        /* Run 50 Hz PI + Feedforward on all 4 wheels */
        for (i = 0; i < 4; i++) {
            wheel_t *w = &app.w[i];
            int32_t err, ff, p_term, i_term, unsat, pwm, abs_pwm, abs_meas;
            int sat_hi, sat_lo;

            if (w->target_drpm == 0) {
                w->ref_drpm = 0;
                w->i_accum = 0;
                w->last_pwm = 0;
                w->stall_ticks = 0U;
                motor_apply_pwm(i, 0);
                continue;
            }

            if (w->ref_drpm < w->target_drpm) {
                w->ref_drpm += RAMP_DRPM_STEP;
                if (w->ref_drpm > w->target_drpm) w->ref_drpm = w->target_drpm;
            } else if (w->ref_drpm > w->target_drpm) {
                w->ref_drpm -= RAMP_DRPM_STEP;
                if (w->ref_drpm < w->target_drpm) w->ref_drpm = w->target_drpm;
            }

            err = w->ref_drpm - w->meas_drpm;
            ff = (w->ref_drpm * KFF_Q100) / 100;
            p_term = (KP_Q100 * err) / 100;
            i_term = w->i_accum / 100;
            unsat = ff + p_term + i_term;

            sat_hi = (unsat >= PWM_LIMIT);
            sat_lo = (unsat <= -PWM_LIMIT);
            if ((!sat_hi || err < 0) && (!sat_lo || err > 0)) {
                w->i_accum += KI_Q100 * err;
                if (w->i_accum > I_ACCUM_LIMIT)  w->i_accum = I_ACCUM_LIMIT;
                if (w->i_accum < -I_ACCUM_LIMIT) w->i_accum = -I_ACCUM_LIMIT;
            }

            pwm = ff + p_term + (w->i_accum / 100);
            if (pwm > PWM_LIMIT)  pwm = PWM_LIMIT;
            if (pwm < -PWM_LIMIT) pwm = -PWM_LIMIT;
            w->last_pwm = pwm;

            abs_pwm = (pwm >= 0) ? pwm : -pwm;
            abs_meas = (w->meas_drpm >= 0) ? w->meas_drpm : -w->meas_drpm;
            if (abs_pwm > 350 && abs_meas < 40) {
                w->stall_ticks++;
                if (w->stall_ticks >= STALL_TICKS_MAX) {
                    app.fault_wheel = i;
                    app.running = 0;
                    motors_all_disable();
                    uart1_puts("FAULT: M");
                    uart1_put_i32(i + 1);
                    uart1_puts(" STALL OR ENC LOST! Press KEY2 or '0'.\r\n");
                    break;
                }
            } else {
                w->stall_ticks = 0U;
            }

            motor_apply_pwm(i, pwm);
        }

        if (app.fault_wheel < 0) {
            led_set(LED_G_PIN, 1);
            led_set(LED_R_PIN, 0);
            if ((app.tick % 10U) == 0U) { /* 5 Hz summary */
                uart1_puts("RPM: M1="); uart1_put_drpm(app.w[0].meas_drpm);
                uart1_puts(" M2=");     uart1_put_drpm(app.w[1].meas_drpm);
                uart1_puts(" M3=");     uart1_put_drpm(app.w[2].meas_drpm);
                uart1_puts(" M4=");     uart1_put_drpm(app.w[3].meas_drpm);
                uart1_puts(" | PWM:");
                uart1_put_i32(app.w[0].last_pwm); uart1_putc(',');
                uart1_put_i32(app.w[1].last_pwm); uart1_putc(',');
                uart1_put_i32(app.w[2].last_pwm); uart1_putc(',');
                uart1_put_i32(app.w[3].last_pwm);
                uart1_puts("\r\n");
            }
        }
    }
}
