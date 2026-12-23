/*
 * M1 (D24A Motor_A) Closed-Loop Speed PI + Feedforward Controller
 * Target: WildFire STM32F407ZGT6 Batianhu V2 + Wheeltec D24A + JGA25-370 (12V 169RPM 35.5:1)
 *
 * Pinout: same as motor_test.c / board_pins.h (7 wires + Motor_A 6P):
 *   PC6  (TIM8_CH1) -> PWMA (16 kHz)
 *   PF14            -> AIN1
 *   PF15            -> AIN2
 *   PF12            -> STBY
 *   PE9  (TIM1_CH1) -> E1A
 *   PE11 (TIM1_CH2) -> E1B
 *   GND             -> GND
 *   Optional USB-UART (CH340 USART1 PA9/PA10, 115200 8N1) for live telemetry & tuning.
 *
 * Controls:
 *   - Reset: motor STOPPED (STBY=0, PWM=0). Green LED blinks slowly.
 *   - KEY1 (PA0): cycle target RPM: 0 -> 60 -> 100 -> 140 -> -80 -> 0.
 *                 On very first start, runs a 0.4 s +25% kick to auto-detect encoder polarity.
 *   - KEY2 (PC13): immediate stop (0 RPM) / clear fault.
 *   - Serial (115200 8N1): '0'=0, '1'=60, '2'=100, '3'=140, '4'=-60, '5'=-100 RPM;
 *                          'p'/'P'=Kp-/+, 'i'/'I'=Ki-/+, 'f'/'F'=Kff-/+, 's'=show params.
 *
 * LEDs:
 *   - Green: slow blink=IDLE, solid=FWD PID, fast blink=REV PID
 *   - Blue:  toggles every 80 encoder counts
 *   - Red:   lights while |speed error| > 15 RPM (load disturbance); fast blink=FAULT (stall/enc lost)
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
    PWM_ARR         = 999U,         /* 16 MHz / 1000 = 16 kHz silent PWM */
    PWM_LIMIT       = 980,          /* 98% max closed-loop PWM */
    LOOP_MS         = 20U,          /* 50 Hz velocity PID loop */
    COUNTS_PER_REV  = 1562,         /* 11 PPR * 4 (quadrature) * 35.5 gear ratio */
    RAMP_DRPM_STEP  = 30,           /* 3.0 RPM per 20 ms = 150 RPM/s soft ramp */
    I_ACCUM_LIMIT   = 50000,        /* +/- 500 PWM integral clamp (Q100) */
    STALL_TICKS_MAX = 50U,          /* 50 * 20 ms = 1.0 s stall/enc-loss cutoff */
    BLUE_BLINK_STEP = 80
};

void Reset_Handler(void);

static void Fault_Handler(void)
{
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
    gpio_write(LED_PORT, pin, on ? 0 : 1); /* Active LOW */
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

/* Print value in tenths (e.g., -125 -> "-12.5") */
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

static void motor1_apply_pwm(int32_t pwm)
{
    if (pwm == 0) {
        TIM8->CCR1 = 0U;
        gpio_write(M1_IN1_PORT, M1_IN1_PIN, 0);
        gpio_write(M1_IN2_PORT, M1_IN2_PIN, 0);
        return;
    }
    gpio_write(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 1);
    if (pwm > 0) {
        if (pwm > PWM_LIMIT) pwm = PWM_LIMIT;
        gpio_write(M1_IN1_PORT, M1_IN1_PIN, 1);
        gpio_write(M1_IN2_PORT, M1_IN2_PIN, 0);
        TIM8->CCR1 = (uint32_t)pwm;
    } else {
        pwm = -pwm;
        if (pwm > PWM_LIMIT) pwm = PWM_LIMIT;
        gpio_write(M1_IN1_PORT, M1_IN1_PIN, 0);
        gpio_write(M1_IN2_PORT, M1_IN2_PIN, 1);
        TIM8->CCR1 = (uint32_t)pwm;
    }
}

static void motor1_disable(void)
{
    TIM8->CCR1 = 0U;
    gpio_write(M1_IN1_PORT, M1_IN1_PIN, 0);
    gpio_write(M1_IN2_PORT, M1_IN2_PIN, 0);
    gpio_write(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);
}

static void wait_20ms(void)
{
    while ((TIM6->SR & TIM_SR_UIF) == 0U) {
    }
    TIM6->SR = ~TIM_SR_UIF;
}

typedef struct {
    uint16_t last_cnt;
    int32_t  total_cnt;
    int32_t  enc_sign;       /* 0 = uncalibrated, +1 or -1 */
    int32_t  target_drpm;    /* desired speed in 0.1 RPM */
    int32_t  ref_drpm;       /* ramped reference in 0.1 RPM */
    int32_t  i_accum;        /* integral accumulator in Q100 PWM */
    int32_t  kp_q100;        /* proportional gain (PWM / 0.1RPM * 100) */
    int32_t  ki_q100;        /* integral gain per 20ms tick (Q100) */
    int32_t  kff_q100;       /* feedforward gain (PWM / 0.1RPM * 100) */
    int32_t  blue_accum;
    int      blue_state;
    uint32_t stall_ticks;
    int      fault;
    uint32_t preset_idx;
    uint32_t tick;
    int      key1_prev;
    int      key2_prev;
    uint32_t key1_hold;
    uint32_t key2_hold;
} pid_app_t;

static void print_params(const pid_app_t *app)
{
    uart1_puts("PARAMS: Kp=");
    uart1_put_i32(app->kp_q100);
    uart1_puts(" Ki=");
    uart1_put_i32(app->ki_q100);
    uart1_puts(" Kff=");
    uart1_put_i32(app->kff_q100);
    uart1_puts(" (all x0.01) ENC_SIGN=");
    uart1_put_i32(app->enc_sign);
    uart1_puts("\r\n");
}

/* Auto-detect encoder sign with a gentle 0.4 s +25% kick before closing loop */
static int calibrate_encoder_sign(pid_app_t *app)
{
    uart1_puts("CAL: gentle +25% kick to detect encoder sign...\r\n");
    led_set(LED_R_PIN, 0);
    led_set(LED_G_PIN, 1);

    app->last_cnt = (uint16_t)TIM1->CNT;
    int32_t sum_delta = 0;
    uint32_t k;

    motor1_apply_pwm(250);
    for (k = 0U; k < 20U; k++) { /* 20 * 20 ms = 400 ms */
        wait_20ms();
        uint16_t now = (uint16_t)TIM1->CNT;
        int16_t d = (int16_t)(now - app->last_cnt);
        app->last_cnt = now;
        sum_delta += (int32_t)d;
    }
    motor1_disable();

    int32_t abs_sum = (sum_delta >= 0) ? sum_delta : -sum_delta;
    if (abs_sum < 15) {
        uart1_puts("FAULT: NO ENCODER SIGNAL during cal (delta=");
        uart1_put_i32(sum_delta);
        uart1_puts(")! Check E1A/E1B.\r\n");
        app->fault = 1;
        app->target_drpm = 0;
        app->ref_drpm = 0;
        app->preset_idx = 0U;
        return 0;
    }

    app->enc_sign = (sum_delta > 0) ? 1 : -1;
    uart1_puts("CAL OK: raw_delta=");
    uart1_put_i32(sum_delta);
    uart1_puts(" -> ENC_SIGN=");
    uart1_put_i32(app->enc_sign);
    uart1_puts("\r\n");

    /* Pause 200 ms so shaft settles slightly before starting closed-loop */
    for (k = 0U; k < 10U; k++) {
        wait_20ms();
        app->last_cnt = (uint16_t)TIM1->CNT;
    }
    return 1;
}

static void set_target_rpm(pid_app_t *app, int32_t rpm)
{
    app->fault = 0;
    app->stall_ticks = 0U;
    app->target_drpm = rpm * 10;
    uart1_puts("SET TARGET = ");
    uart1_put_i32(rpm);
    uart1_puts(" RPM\r\n");
    if (rpm != 0 && app->enc_sign == 0) {
        if (!calibrate_encoder_sign(app)) {
            return;
        }
    }
    if (rpm == 0) {
        app->ref_drpm = 0;
        app->i_accum = 0;
        motor1_disable();
    }
}

static void handle_serial_rx(pid_app_t *app)
{
    while ((USART1->SR & USART_SR_RXNE) != 0U) {
        char ch = (char)(USART1->DR & 0xFFU);
        switch (ch) {
            case '0': app->preset_idx = 0U; set_target_rpm(app, 0); break;
            case '1': app->preset_idx = 1U; set_target_rpm(app, 60); break;
            case '2': app->preset_idx = 2U; set_target_rpm(app, 100); break;
            case '3': app->preset_idx = 3U; set_target_rpm(app, 120); break;
            case '4': app->preset_idx = 4U; set_target_rpm(app, -60); break;
            case '5': app->preset_idx = 4U; set_target_rpm(app, -100); break;
            case 'p': if (app->kp_q100 >= 10) app->kp_q100 -= 10; print_params(app); break;
            case 'P': if (app->kp_q100 <= 300) app->kp_q100 += 10; print_params(app); break;
            case 'i': if (app->ki_q100 >= 5) app->ki_q100 -= 5; print_params(app); break;
            case 'I': if (app->ki_q100 <= 150) app->ki_q100 += 5; print_params(app); break;
            case 'f': if (app->kff_q100 >= 5) app->kff_q100 -= 5; print_params(app); break;
            case 'F': if (app->kff_q100 <= 100) app->kff_q100 += 5; print_params(app); break;
            case 's': case 'S': print_params(app); break;
            default: break;
        }
    }
}

void Reset_Handler(void)
{
    __disable_irq();
    SCB->VTOR = FLASH_BASE;
    __DSB();
    __ISB();

    /* HSI 16 MHz, AHB = APB1 = APB2 = 16 MHz */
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
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_TIM8EN | RCC_APB2ENR_USART1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;
    (void)RCC->APB1ENR;

    /* 1. Safety locks: keep unused external SRAM & SPI Flash deselected */
    gpio_config_output(SRAM_CS_PORT, SRAM_CS_PIN, 1);
    gpio_config_output(FLASH_CS_PORT, FLASH_CS_PIN, 1);

    /* 2. Motor M1 outputs all safe LOW */
    gpio_config_output(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);
    gpio_config_output(M1_IN1_PORT, M1_IN1_PIN, 0);
    gpio_config_output(M1_IN2_PORT, M1_IN2_PIN, 0);

    /* 3. LEDs off & KEY1 (PA0) / KEY2 (PC13) pull-down input */
    gpio_config_output(LED_PORT, LED_R_PIN, 1);
    gpio_config_output(LED_PORT, LED_G_PIN, 1);
    gpio_config_output(LED_PORT, LED_B_PIN, 1);

    KEY1_PORT->MODER &= ~(3U << (KEY1_PIN * 2U));
    KEY1_PORT->PUPDR = (KEY1_PORT->PUPDR & ~(3U << (KEY1_PIN * 2U))) | (2U << (KEY1_PIN * 2U));
    KEY2_PORT->MODER &= ~(3U << (KEY2_PIN * 2U));
    KEY2_PORT->PUPDR = (KEY2_PORT->PUPDR & ~(3U << (KEY2_PIN * 2U))) | (2U << (KEY2_PIN * 2U));

    /* 4. USART1 PA9(TX) + PA10(RX) @ 115200 8N1 */
    gpio_config_af(DBG_UART_PORT, DBG_UART_TX_PIN, DBG_UART_AF, 1U);
    gpio_config_af(DBG_UART_PORT, DBG_UART_RX_PIN, DBG_UART_AF, 1U);
    USART1->CR1 = 0U;
    USART1->BRR = 139U; /* 16 MHz / 115200 = 138.89 */
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    /* 5. TIM8_CH1 on PC6 -> 16 kHz PWM */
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

    /* 6. TIM1 Encoder Mode 3 on PE9 / PE11 */
    gpio_config_af(M1_ENC_PORT, M1_ENC_A_PIN, M1_ENC_AF, 1U);
    gpio_config_af(M1_ENC_PORT, M1_ENC_B_PIN, M1_ENC_AF, 1U);
    TIM1->CR1 = 0U;
    TIM1->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
    TIM1->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 | (6U << 4U) | (6U << 12U);
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM1->PSC = 0U;
    TIM1->ARR = 0xFFFFU;
    TIM1->CNT = 0U;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0U;
    TIM1->CR1 |= TIM_CR1_CEN;

    /* 7. TIM6 20 ms control loop tick (1 MHz / 20000 = 50 Hz) */
    TIM6->CR1 = TIM_CR1_ARPE;
    TIM6->PSC = (HSI_HZ / 1000000U) - 1U;
    TIM6->ARR = (LOOP_MS * 1000U) - 1U;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0U;
    TIM6->CR1 |= TIM_CR1_CEN;

    const int32_t presets[5] = { 0, 60, 100, 120, -80 };

    pid_app_t app;
    app.last_cnt    = (uint16_t)TIM1->CNT;
    app.total_cnt   = 0;
    app.enc_sign    = 0;     /* auto-calibrate on first start */
    app.target_drpm = 0;
    app.ref_drpm    = 0;
    app.i_accum     = 0;
    app.kp_q100     = 60;    /* Kp = 0.60 PWM / 0.1 RPM */
    app.ki_q100     = 15;    /* Ki = 0.15 PWM / 0.1 RPM per 20 ms tick */
    app.kff_q100    = 70;    /* Kff = 0.70 PWM / 0.1 RPM (calibrated 2026-12-09) */
    app.blue_accum  = 0;
    app.blue_state  = 0;
    app.stall_ticks = 0U;
    app.fault       = 0;
    app.preset_idx  = 0U;
    app.tick        = 0U;
    app.key1_prev   = 0;
    app.key2_prev   = 0;
    app.key1_hold   = 0U;
    app.key2_hold   = 0U;

    uart1_puts("\r\n=== M1 Velocity PI+FF Closed-Loop Ready ===\r\n");
    uart1_puts("KEY1: 0->60->100->140->-80->0 RPM | KEY2: STOP\r\n");
    uart1_puts("UART: 0..5=speed, p/P=Kp, i/I=Ki, f/F=Kff, s=status\r\n");
    print_params(&app);

    for (;;) {
        wait_20ms();
        app.tick++;

        /* Poll UART commands */
        handle_serial_rx(&app);

        /* Debounced KEY1 (PA0): cycle preset speeds */
        if (key1_down()) {
            if (app.key1_hold < 10U) app.key1_hold++;
            if (app.key1_hold == 3U && !app.key1_prev) {
                app.key1_prev = 1;
                app.preset_idx = (app.preset_idx + 1U) % 5U;
                set_target_rpm(&app, presets[app.preset_idx]);
            }
        } else {
            app.key1_hold = 0U;
            app.key1_prev = 0;
        }

        /* Debounced KEY2 (PC13): immediate stop / fault clear */
        if (key2_down()) {
            if (app.key2_hold < 10U) app.key2_hold++;
            if (app.key2_hold == 3U && !app.key2_prev) {
                app.key2_prev = 1;
                app.preset_idx = 0U;
                set_target_rpm(&app, 0);
            }
        } else {
            app.key2_hold = 0U;
            app.key2_prev = 0;
        }

        /* Read quadrature encoder delta over 20 ms */
        uint16_t now_cnt = (uint16_t)TIM1->CNT;
        int16_t raw_diff = (int16_t)(now_cnt - app.last_cnt);
        app.last_cnt = now_cnt;

        int32_t sign = (app.enc_sign != 0) ? app.enc_sign : 1;
        int32_t signed_diff = (int32_t)raw_diff * sign;
        app.total_cnt += signed_diff;

        int32_t abs_diff = (raw_diff >= 0) ? (int32_t)raw_diff : -(int32_t)raw_diff;
        app.blue_accum += abs_diff;
        if (app.blue_accum >= BLUE_BLINK_STEP) {
            app.blue_accum %= BLUE_BLINK_STEP;
            app.blue_state = !app.blue_state;
            led_set(LED_B_PIN, app.blue_state);
        }

        /* Convert 20 ms counts -> 0.1 RPM: counts * 60 * 50 * 10 / 1562 */
        int32_t meas_drpm = (signed_diff * 30000) / COUNTS_PER_REV;

        if (app.fault) {
            motor1_disable();
            led_set(LED_G_PIN, 0);
            led_set(LED_R_PIN, ((app.tick / 5U) & 1U) ? 1 : 0);
            continue;
        }

        if (app.target_drpm == 0) {
            app.ref_drpm = 0;
            app.i_accum = 0;
            app.stall_ticks = 0U;
            motor1_disable();
            led_set(LED_R_PIN, 0);
            led_set(LED_G_PIN, ((app.tick / 25U) & 1U) ? 1 : 0); /* 1 Hz idle blink */
            if ((app.tick % 50U) == 0U) {
                uart1_puts("IDLE MEAS=");
                uart1_put_drpm(meas_drpm);
                uart1_puts(" ENC=");
                uart1_put_i32(app.total_cnt);
                uart1_puts("\r\n");
            }
            continue;
        }

        /* Soft ramp reference speed */
        if (app.ref_drpm < app.target_drpm) {
            app.ref_drpm += RAMP_DRPM_STEP;
            if (app.ref_drpm > app.target_drpm) app.ref_drpm = app.target_drpm;
        } else if (app.ref_drpm > app.target_drpm) {
            app.ref_drpm -= RAMP_DRPM_STEP;
            if (app.ref_drpm < app.target_drpm) app.ref_drpm = app.target_drpm;
        }

        /* Velocity PI + Feedforward with conditional anti-windup */
        int32_t err = app.ref_drpm - meas_drpm;
        int32_t ff  = (app.ref_drpm * app.kff_q100) / 100;
        int32_t p_term = (app.kp_q100 * err) / 100;
        int32_t i_term = app.i_accum / 100;
        int32_t unsat_pwm = ff + p_term + i_term;

        int sat_hi = (unsat_pwm >= PWM_LIMIT);
        int sat_lo = (unsat_pwm <= -PWM_LIMIT);
        if ((!sat_hi || err < 0) && (!sat_lo || err > 0)) {
            app.i_accum += app.ki_q100 * err;
            if (app.i_accum > I_ACCUM_LIMIT)  app.i_accum = I_ACCUM_LIMIT;
            if (app.i_accum < -I_ACCUM_LIMIT) app.i_accum = -I_ACCUM_LIMIT;
        }

        int32_t pwm_cmd = ff + p_term + (app.i_accum / 100);
        if (pwm_cmd > PWM_LIMIT)  pwm_cmd = PWM_LIMIT;
        if (pwm_cmd < -PWM_LIMIT) pwm_cmd = -PWM_LIMIT;

        /* Stall / encoder disconnect safety check */
        int32_t abs_pwm = (pwm_cmd >= 0) ? pwm_cmd : -pwm_cmd;
        if (abs_pwm > 350 && abs_diff < 2) {
            app.stall_ticks++;
            if (app.stall_ticks >= STALL_TICKS_MAX) {
                app.fault = 1;
                app.target_drpm = 0;
                app.ref_drpm = 0;
                app.i_accum = 0;
                app.preset_idx = 0U;
                motor1_disable();
                uart1_puts("FAULT: STALL OR ENCODER LOST! Press KEY2 or RESET.\r\n");
                continue;
            }
        } else {
            app.stall_ticks = 0U;
        }

        motor1_apply_pwm(pwm_cmd);

        /* LED status: Green solid=FWD, fast blink=REV; Red ON when |err| > 15 RPM */
        if (app.target_drpm > 0) {
            led_set(LED_G_PIN, 1);
        } else {
            led_set(LED_G_PIN, ((app.tick / 5U) & 1U) ? 1 : 0);
        }
        int32_t abs_err = (err >= 0) ? err : -err;
        led_set(LED_R_PIN, (abs_err > 150) ? 1 : 0);

        /* Print live telemetry every 100 ms (10 Hz) */
        if ((app.tick % 5U) == 0U) {
            uart1_puts("TGT=");
            uart1_put_drpm(app.target_drpm);
            uart1_puts(" MEAS=");
            uart1_put_drpm(meas_drpm);
            uart1_puts(" PWM=");
            uart1_put_i32(pwm_cmd);
            uart1_puts(" ERR=");
            uart1_put_drpm(err);
            uart1_puts("\r\n");
        }
    }
}
