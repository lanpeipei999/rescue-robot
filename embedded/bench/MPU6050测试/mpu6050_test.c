/*
 * Onboard MPU6050 Gyro/Accel Test on WildFire STM32F407 Batianhu V2 (PB6=SCL, PB7=SDA).
 * Zero external wiring needed! Keeps motor STBY (PF12) LOW and servos parked safely.
 *
 * Features:
 *   - Robust Open-Drain software I2C on PB6/PB7 with 9-clock bus recovery + full bus scan.
 *   - Auto-detects MPU6050 (0x68 / 0x69), prints WHO_AM_I.
 *   - Configures +/-500 dps (65.5 LSB/(deg/s)), 100 Hz sample rate, 44 Hz DLPF.
 *   - Automatic 2.0 s static zero-bias calibration at boot (keep board still!).
 *   - 100 Hz integer Yaw integration, prints YAW & raw accel/gyro to USART1 (115200 8N1) at 5 Hz.
 *   - KEY1 (PA0): zero Yaw to 0.0 deg (great for 90 deg hand-turn check!).
 *   - KEY2 (PC13): re-run 2.0 s zero-bias calibration.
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
    TICK_MS         = 10U,         /* 100 Hz TIM6 tick */
    I2C_SCL_PIN     = 8U,          /* PB8 (Batianhu V2 I2C1_SCL) */
    I2C_SDA_PIN     = 9U,          /* PB9 (Batianhu V2 I2C1_SDA) */
    CAL_SAMPLES     = 200,         /* 2.0 s @ 100 Hz */
    GYRO_DEADBAND_Q = 400          /* 4.00 LSB (~0.06 deg/s) static deadband (Q100) */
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
    port->OSPEEDR = (port->OSPEEDR & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
    port->PUPDR &= ~(3U << (pin * 2U));
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
}

static void gpio_config_od(GPIO_TypeDef *port, uint32_t pin)
{
    gpio_write(port, pin, 1); /* release high first */
    port->OTYPER |= (1U << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
    port->PUPDR = (port->PUPDR & ~(3U << (pin * 2U))) | (1U << (pin * 2U)); /* pull-up */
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

static void uart1_put_hex8(uint8_t v)
{
    const char hex[16] = "0demo00009ABCDEF";
    uart1_puts("0x");
    uart1_putc(hex[(v >> 4U) & 0x0FU]);
    uart1_putc(hex[v & 0x0FU]);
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

/* Print value in tenths with explicit sign (e.g. +90.4 / -12.3) */
static void uart1_put_tenths(int32_t v)
{
    if (v < 0) {
        uart1_putc('-');
        v = -v;
    } else {
        uart1_putc('+');
    }
    uart1_put_i32(v / 10);
    uart1_putc('.');
    uart1_putc((char)('0' + (v % 10)));
}

/* --- Software Open-Drain I2C on PB6 (SCL) / PB7 (SDA), ~150 kHz @ 16 MHz HSI --- */
static void i2c_delay(void)
{
    volatile uint32_t n = 12U;
    while (n-- > 0U) {
        __NOP();
    }
}

static void scl_set(int high) { gpio_write(GPIOB, I2C_SCL_PIN, high); }
static void sda_set(int high) { gpio_write(GPIOB, I2C_SDA_PIN, high); }
static int  sda_read(void)    { return (GPIOB->IDR & (1U << I2C_SDA_PIN)) != 0U; }

static void i2c_stop(void)
{
    sda_set(0);
    i2c_delay();
    scl_set(1);
    i2c_delay();
    sda_set(1);
    i2c_delay();
}

static void i2c_bus_recover(void)
{
    int i;
    sda_set(1);
    scl_set(1);
    i2c_delay();
    for (i = 0; i < 9; i++) {
        scl_set(0);
        i2c_delay();
        scl_set(1);
        i2c_delay();
    }
    i2c_stop();
}

static void i2c_start(void)
{
    sda_set(1);
    scl_set(1);
    i2c_delay();
    sda_set(0);
    i2c_delay();
    scl_set(0);
    i2c_delay();
}

static int i2c_write_byte(uint8_t b)
{
    int i;
    int ack;
    for (i = 7; i >= 0; i--) {
        sda_set((b >> i) & 1U);
        i2c_delay();
        scl_set(1);
        i2c_delay();
        scl_set(0);
    }
    sda_set(1); /* release SDA for ACK */
    i2c_delay();
    scl_set(1);
    i2c_delay();
    ack = !sda_read();
    scl_set(0);
    i2c_delay();
    return ack;
}

static uint8_t i2c_read_byte(int send_ack)
{
    int i;
    uint8_t b = 0U;
    sda_set(1);
    for (i = 7; i >= 0; i--) {
        i2c_delay();
        scl_set(1);
        i2c_delay();
        if (sda_read()) {
            b |= (uint8_t)(1U << i);
        }
        scl_set(0);
    }
    sda_set(send_ack ? 0 : 1);
    i2c_delay();
    scl_set(1);
    i2c_delay();
    scl_set(0);
    sda_set(1);
    return b;
}

static int i2c_probe(uint8_t addr7)
{
    int ack;
    i2c_start();
    ack = i2c_write_byte((uint8_t)(addr7 << 1U));
    i2c_stop();
    return ack;
}

static int mpu_write_reg(uint8_t addr7, uint8_t reg, uint8_t val)
{
    int ok;
    i2c_start();
    ok = i2c_write_byte((uint8_t)(addr7 << 1U));
    if (ok) ok = i2c_write_byte(reg);
    if (ok) ok = i2c_write_byte(val);
    i2c_stop();
    return ok;
}

static int mpu_read_regs(uint8_t addr7, uint8_t reg, uint8_t *buf, int len)
{
    int ok;
    int i;
    i2c_start();
    ok = i2c_write_byte((uint8_t)(addr7 << 1U));
    if (ok) ok = i2c_write_byte(reg);
    if (!ok) {
        i2c_stop();
        return 0;
    }
    i2c_start();
    ok = i2c_write_byte((uint8_t)((addr7 << 1U) | 1U));
    if (!ok) {
        i2c_stop();
        return 0;
    }
    for (i = 0; i < len; i++) {
        buf[i] = i2c_read_byte(i < (len - 1));
    }
    i2c_stop();
    return 1;
}

static void wait_10ms(void)
{
    while ((TIM6->SR & TIM_SR_UIF) == 0U) {
    }
    TIM6->SR = ~TIM_SR_UIF;
}

static int16_t be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8U) | (uint16_t)p[1]);
}

static int32_t calibrate_gz_bias_q100(uint8_t addr7)
{
    int i;
    int32_t sum = 0;
    uint8_t raw[6];

    uart1_puts("Calibrating GZ zero bias (2.0 s) - KEEP BOARD STILL...\r\n");
    for (i = 0; i < CAL_SAMPLES; i++) {
        wait_10ms();
        led_set(LED_B_PIN, ((i / 5) & 1) ? 1 : 0);
        led_set(LED_G_PIN, ((i / 5) & 1) ? 0 : 1);
        if (mpu_read_regs(addr7, 0x43U, raw, 6)) {
            sum += (int32_t)be16(&raw[4]); /* GZ */
        }
    }
    led_set(LED_B_PIN, 0);
    led_set(LED_G_PIN, 1);

    /* bias_q100 = sum * 100 / 200 = sum / 2 */
    int32_t bias_q100 = (sum * 100) / CAL_SAMPLES;
    uart1_puts("CAL DONE: GZ_bias=");
    uart1_put_i32(bias_q100 / 100);
    uart1_puts(".");
    int32_t frac = bias_q100 % 100;
    if (frac < 0) frac = -frac;
    if (frac < 10) uart1_putc('0');
    uart1_put_i32(frac);
    uart1_puts(" LSB\r\n");
    return bias_q100;
}

void Reset_Handler(void)
{
    uint8_t addr;
    uint8_t mpu_addr = 0U;
    uint8_t who = 0U;
    int found_cnt = 0;
    int32_t gz_bias_q100 = 0;
    int32_t yaw_rem_num = 0; /* exact remainder for 655 denominator -> millideg */
    int32_t yaw_mdeg = 0;
    uint32_t ticks = 0U;
    int k1_prev = 0, k2_prev = 0;
    uint32_t k1_hold = 0U, k2_hold = 0U;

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
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN | RCC_APB2ENR_TIM9EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;
    (void)RCC->APB1ENR;

    /* 1. Safety locks: SRAM CS, Flash CS HIGH; motor STBY LOW */
    gpio_config_output(SRAM_CS_PORT, SRAM_CS_PIN, 1);
    gpio_config_output(FLASH_CS_PORT, FLASH_CS_PIN, 1);
    gpio_config_output(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);

    /* Park servos safely if plugged in */
    TIM9->CR1 = TIM_CR1_ARPE;
    TIM9->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    TIM9->PSC = (HSI_HZ / 1000000U) - 1U;
    TIM9->ARR = 20000U - 1U;
    TIM9->CCR1 = 1600U;
    TIM9->CCR2 = 1500U;
    TIM9->EGR = TIM_EGR_UG;
    TIM9->SR = 0U;
    gpio_config_af(SERVO_GIMBAL_PORT, SERVO_GIMBAL_PIN, SERVO_GPIO_AF, 0U);
    gpio_config_af(SERVO_ARM_PORT, SERVO_ARM_PIN, SERVO_GPIO_AF, 0U);
    TIM9->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM9->CR1 |= TIM_CR1_CEN;

    /* 2. LEDs & KEY1/KEY2 */
    gpio_config_output(LED_PORT, LED_R_PIN, 1);
    gpio_config_output(LED_PORT, LED_G_PIN, 1);
    gpio_config_output(LED_PORT, LED_B_PIN, 1);
    KEY1_PORT->MODER &= ~(3U << (KEY1_PIN * 2U));
    KEY1_PORT->PUPDR = (KEY1_PORT->PUPDR & ~(3U << (KEY1_PIN * 2U))) | (2U << (KEY1_PIN * 2U));
    KEY2_PORT->MODER &= ~(3U << (KEY2_PIN * 2U));
    KEY2_PORT->PUPDR = (KEY2_PORT->PUPDR & ~(3U << (KEY2_PIN * 2U))) | (2U << (KEY2_PIN * 2U));

    /* 3. USART1 PA9/PA10 @ 115200 8N1 */
    gpio_config_af(DBG_UART_PORT, DBG_UART_TX_PIN, DBG_UART_AF, 1U);
    gpio_config_af(DBG_UART_PORT, DBG_UART_RX_PIN, DBG_UART_AF, 1U);
    USART1->CR1 = 0U;
    USART1->BRR = 139U;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    /* 4. TIM6 10 ms (100 Hz) */
    TIM6->CR1 = TIM_CR1_ARPE;
    TIM6->PSC = (HSI_HZ / 1000000U) - 1U;
    TIM6->ARR = (TICK_MS * 1000U) - 1U;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0U;
    TIM6->CR1 |= TIM_CR1_CEN;

    /* 5. I2C PB6/PB7 Open-Drain + bus recovery + scan */
    gpio_config_od(GPIOB, I2C_SCL_PIN);
    gpio_config_od(GPIOB, I2C_SDA_PIN);
    i2c_bus_recover();

    uart1_puts("\r\n=== Batianhu V2 Onboard MPU6050 Test (PB8=SCL, PB9=SDA) ===\r\n");
    uart1_puts("Scanning I2C bus:");
    for (addr = 0x08U; addr <= 0x77U; addr++) {
        if (i2c_probe(addr)) {
            uart1_putc(' ');
            uart1_put_hex8(addr);
            found_cnt++;
            if (addr == 0x68U || addr == 0x69U) {
                mpu_addr = addr;
            }
        }
    }
    if (found_cnt == 0) {
        uart1_puts(" (none)");
    }
    uart1_puts("\r\n");

    if (mpu_addr == 0U || !mpu_read_regs(mpu_addr, 0x75U, &who, 1)) {
        uart1_puts("ERROR: MPU6050 not found at 0x68/0x69! Check I2C jumpers on PB6/PB7.\r\n");
        for (;;) {
            wait_10ms();
            ticks++;
            led_set(LED_R_PIN, ((ticks / 15U) & 1U) ? 1 : 0);
        }
    }

    uart1_puts("MPU6050 detected at ");
    uart1_put_hex8(mpu_addr);
    uart1_puts(", WHO_AM_I=");
    uart1_put_hex8(who);
    uart1_puts("\r\n");

    /* Wake up & configure MPU6050 */
    mpu_write_reg(mpu_addr, 0x6BU, 0x01U); /* PWR_MGMT_1: PLL X gyro */
    for (ticks = 0U; ticks < 10U; ticks++) wait_10ms();
    mpu_write_reg(mpu_addr, 0x19U, 0x09U); /* SMPLRT_DIV: 100 Hz */
    mpu_write_reg(mpu_addr, 0x1AU, 0x03U); /* CONFIG: DLPF 44 Hz */
    mpu_write_reg(mpu_addr, 0x1BU, 0x08U); /* GYRO_CONFIG: +/-500 dps (65.5 LSB/dps) */
    mpu_write_reg(mpu_addr, 0x1CU, 0x00U); /* ACCEL_CONFIG: +/-2g */

    gz_bias_q100 = calibrate_gz_bias_q100(mpu_addr);
    uart1_puts("KEY1 (or 'z'): Zero Yaw | KEY2 (or 'c'): Re-calibrate\r\n");

    ticks = 0U;
    for (;;) {
        uint8_t raw[14];
        int16_t ax = 0, ay = 0, az = 0, gz = 0;
        int32_t gz_corr_q100;
        int32_t gz_tdps;

        wait_10ms();
        ticks++;

        /* Poll UART single-key commands */
        while ((USART1->SR & USART_SR_RXNE) != 0U) {
            char ch = (char)(USART1->DR & 0xFFU);
            if (ch == 'z' || ch == 'Z') {
                yaw_mdeg = 0;
                yaw_rem_num = 0;
                uart1_puts(">> YAW ZEROED\r\n");
            } else if (ch == 'c' || ch == 'C') {
                gz_bias_q100 = calibrate_gz_bias_q100(mpu_addr);
                yaw_mdeg = 0;
                yaw_rem_num = 0;
            }
        }

        /* KEY1 -> zero Yaw */
        if (key1_down()) {
            if (k1_hold < 10U) k1_hold++;
            if (k1_hold == 4U && !k1_prev) {
                k1_prev = 1;
                yaw_mdeg = 0;
                yaw_rem_num = 0;
                uart1_puts(">> YAW ZEROED (KEY1)\r\n");
            }
        } else {
            k1_hold = 0U;
            k1_prev = 0;
        }

        /* KEY2 -> re-calibrate */
        if (key2_down()) {
            if (k2_hold < 10U) k2_hold++;
            if (k2_hold == 4U && !k2_prev) {
                k2_prev = 1;
                gz_bias_q100 = calibrate_gz_bias_q100(mpu_addr);
                yaw_mdeg = 0;
                yaw_rem_num = 0;
            }
        } else {
            k2_hold = 0U;
            k2_prev = 0;
        }

        if (mpu_read_regs(mpu_addr, 0x3BU, raw, 14)) {
            ax = be16(&raw[0]);
            ay = be16(&raw[2]);
            az = be16(&raw[4]);
            gz = be16(&raw[12]);

            gz_corr_q100 = ((int32_t)gz * 100) - gz_bias_q100;
            if (gz_corr_q100 > -GYRO_DEADBAND_Q && gz_corr_q100 < GYRO_DEADBAND_Q) {
                gz_corr_q100 = 0;
            }

            /*
             * delta_deg  = (gz_corr_q100 / 100) / 65.5 * 0.01 s = gz_corr_q100 / 655000
             * delta_mdeg = delta_deg * 1000                     = gz_corr_q100 / 655
             * Keep exact remainder so slow turns never lose precision!
             */
            yaw_rem_num += gz_corr_q100;
            int32_t step_mdeg = yaw_rem_num / 655;
            yaw_rem_num -= step_mdeg * 655;
            yaw_mdeg += step_mdeg;

            /* gz in 0.1 deg/s = gz_corr_q100 / 655 */
            gz_tdps = gz_corr_q100 / 655;

            /* Green ON when steady, Blue ON when turning (>2 deg/s) */
            led_set(LED_G_PIN, 1);
            led_set(LED_B_PIN, (gz_tdps > 20 || gz_tdps < -20) ? 1 : 0);
            led_set(LED_R_PIN, 0);

            if ((ticks % 20U) == 0U) { /* 5 Hz print */
                uart1_puts("YAW=");
                uart1_put_tenths(yaw_mdeg / 100);
                uart1_puts(" deg | GZ=");
                uart1_put_tenths(gz_tdps);
                uart1_puts(" dps | ACC=(");
                uart1_put_i32(ax); uart1_putc(',');
                uart1_put_i32(ay); uart1_putc(',');
                uart1_put_i32(az); uart1_puts(")\r\n");
            }
        } else {
            led_set(LED_R_PIN, 1);
            if ((ticks % 50U) == 0U) {
                uart1_puts("WARN: I2C read failed\r\n");
            }
        }
    }
}
