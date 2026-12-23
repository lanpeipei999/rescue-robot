/* MPU6050 yaw integration over software open-drain I2C on PB8/PB9. */
#include "drv_imu.h"
#include "drv_k230.h"
#include "bsp_core.h"
#include "board_pins.h"
#include "car_config.h"

enum { IMU_CAL_SAMPLES = 200, IMU_BOOT_ATTEMPTS = 6, IMU_CAL_ATTEMPTS = 8,
       IMU_FAILURE_LIMIT = 20,
       IMU_CAL_MAX_SPREAD = 160 /* LSB at 65.5 LSB/dps ~= 2.4 dps */ };

static imu_state_t g_imu;

static void i2c_delay(void)
{
    volatile uint32_t n = 10U;
    while (n-- > 0U) __NOP();
}

static void scl_set(int high) { gpio_write(MPU_I2C_PORT, MPU_SCL_PIN, high); }
static void sda_set(int high) { gpio_write(MPU_I2C_PORT, MPU_SDA_PIN, high); }
static int  sda_read(void)    { return (MPU_I2C_PORT->IDR & (1U << MPU_SDA_PIN)) != 0U; }

static void i2c_stop(void)
{
    sda_set(0); i2c_delay();
    scl_set(1); i2c_delay();
    sda_set(1); i2c_delay();
}

static void i2c_start(void)
{
    sda_set(1); scl_set(1); i2c_delay();
    sda_set(0); i2c_delay();
    scl_set(0); i2c_delay();
}

static void i2c_bus_recover(void)
{
    int i;
    sda_set(1); scl_set(1); i2c_delay();
    for (i = 0; i < 9; i++) {
        scl_set(0); i2c_delay();
        scl_set(1); i2c_delay();
    }
    i2c_stop();
}

static int i2c_write_byte(uint8_t b)
{
    int i, ack;
    for (i = 7; i >= 0; i--) {
        sda_set((b >> i) & 1U); i2c_delay();
        scl_set(1); i2c_delay();
        scl_set(0);
        /* The soft I2C transaction outlasts multiple 115200-baud characters.
           Service the polled camera link with SCL low, between bits. */
        k230_poll_rx();
    }
    sda_set(1); i2c_delay();
    scl_set(1); i2c_delay();
    ack = !sda_read();
    scl_set(0); i2c_delay();
    return ack;
}

static uint8_t i2c_read_byte(int send_ack)
{
    int i;
    uint8_t b = 0U;
    sda_set(1);
    for (i = 7; i >= 0; i--) {
        i2c_delay();
        scl_set(1); i2c_delay();
        if (sda_read()) b |= (uint8_t)(1U << i);
        scl_set(0);
        k230_poll_rx();
    }
    sda_set(send_ack ? 0 : 1); i2c_delay();
    scl_set(1); i2c_delay();
    scl_set(0);
    sda_set(1);
    return b;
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
    int ok, i;
    i2c_start();
    ok = i2c_write_byte((uint8_t)(addr7 << 1U));
    if (ok) ok = i2c_write_byte(reg);
    if (!ok) { i2c_stop(); return 0; }
    i2c_start();
    ok = i2c_write_byte((uint8_t)((addr7 << 1U) | 1U));
    if (!ok) { i2c_stop(); return 0; }
    for (i = 0; i < len; i++) {
        buf[i] = i2c_read_byte(i < (len - 1));
    }
    i2c_stop();
    return 1;
}

static int16_t be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8U) | (uint16_t)p[1]);
}

int imu_init_and_calibrate(void)
{
    uint8_t who = 0U;
    uint8_t raw[14];
    int32_t acc[3] = {0, 0, 0};
    int i;
    int32_t sum = 0;
    int samples = 0;
    int attempt;
    int16_t gz_min, gz_max, gz_now;

    mem_zero(&g_imu, sizeof(g_imu));
    gpio_config_od(MPU_I2C_PORT, MPU_SCL_PIN);
    gpio_config_od(MPU_I2C_PORT, MPU_SDA_PIN);
    /* The MPU may not answer at power-up. Retry only at boot, before
       enabling the start key. Never auto-start a previously held mission. */
    for (i = 0; i < IMU_BOOT_ATTEMPTS; i++) {
        int delay;
        uint8_t addr;
        if (i != 0) {
            for (delay = 0; delay < 10; delay++) hal_wait_10ms();
        }
        i2c_bus_recover();
        for (addr = 0x68U; addr <= 0x69U; addr++) {
            if (mpu_read_regs(addr, 0x75U, &who, 1) && who == 0x68U) break;
        }
        if (addr > 0x69U || !mpu_write_reg(addr, 0x6BU, 0x01U)) continue;
        for (delay = 0; delay < 10; delay++) hal_wait_10ms();
        if (!mpu_write_reg(addr, 0x19U, 0x09U) || /* 100 Hz */
            !mpu_write_reg(addr, 0x1AU, 0x03U) || /* DLPF 44 Hz */
            !mpu_write_reg(addr, 0x1BU, 0x08U) || /* +/-500 dps */
            !mpu_write_reg(addr, 0x1CU, 0x00U)) continue;
        g_imu.addr = addr;
        g_imu.who_am_i = who;
        break;
    }
    if (i == IMU_BOOT_ATTEMPTS) return 0;

    /* 2.0 s static bias calibration (keep robot still!). A reset while the
       chassis is still coasting bakes the turn rate into the bias, so a
       window with gyro spread above ~2.4 dps is discarded and repeated. */
    for (attempt = 0; attempt < IMU_CAL_ATTEMPTS; attempt++) {
        acc[0] = acc[1] = acc[2] = 0;
        sum = 0;
        samples = 0;
        gz_min = 32767;
        gz_max = -32768;
        for (i = 0; i < IMU_CAL_SAMPLES; i++) {
            hal_wait_10ms();
            hal_led_set(LED_B_PIN, ((i / 5) & 1) ? 1 : 0);
            hal_led_set(LED_G_PIN, ((i / 5) & 1) ? 0 : 1);
            if (mpu_read_regs(g_imu.addr, 0x3BU, raw, 14)) {
                acc[0] += be16(&raw[0]);
                acc[1] += be16(&raw[2]);
                acc[2] += be16(&raw[4]);
                gz_now = be16(&raw[12]);
                if (gz_now < gz_min) gz_min = gz_now;
                if (gz_now > gz_max) gz_max = gz_now;
                sum += (int32_t)gz_now;
                samples++;
            }
        }
        if (samples < IMU_CAL_SAMPLES * 95 / 100 ||
            (int32_t)gz_max - (int32_t)gz_min <= IMU_CAL_MAX_SPREAD) break;
    }
    hal_led_set(LED_B_PIN, 0);
    hal_led_set(LED_G_PIN, 0);

    if (attempt == IMU_CAL_ATTEMPTS || samples < IMU_CAL_SAMPLES * 95 / 100) return 0;
    for (i = 0; i < 3; i++) g_imu.level[i] = (int16_t)(acc[i] / samples);
    g_imu.online = 1;
    g_imu.gz_bias_q100 = (sum * 100) / samples;
    g_imu.yaw_mdeg = 0;
    g_imu.yaw_rem_num = 0;
    return 1;
}

void imu_update_10ms(void)
{
    uint8_t raw[14];
    int16_t gz;
    int32_t gz_corr_q100, step_mdeg;

    g_imu.sample_valid = 0;
    if (!g_imu.online) return;
    if (!mpu_read_regs(g_imu.addr, 0x3BU, raw, 14)) {
        if (++g_imu.read_failures >= IMU_FAILURE_LIMIT) g_imu.online = 0;
        return;
    }

    g_imu.read_failures = 0;
    g_imu.sample_valid = 1;
    g_imu.ax = be16(&raw[0]);
    g_imu.ay = be16(&raw[2]);
    g_imu.az = be16(&raw[4]);
    gz       = be16(&raw[12]);

    gz_corr_q100 = ((int32_t)gz * 100) - g_imu.gz_bias_q100;
    if (gz_corr_q100 > -MPU_GYRO_DEADBAND_Q100 && gz_corr_q100 < MPU_GYRO_DEADBAND_Q100) {
        gz_corr_q100 = 0;
    }

    g_imu.yaw_rem_num += gz_corr_q100;
    step_mdeg = g_imu.yaw_rem_num / MPU_YAW_DIV_10MS_Q100;
    g_imu.yaw_rem_num -= step_mdeg * MPU_YAW_DIV_10MS_Q100;
    g_imu.yaw_mdeg += step_mdeg;
    g_imu.gz_tdps = gz_corr_q100 / MPU_YAW_DIV_10MS_Q100;
}

void imu_zero_yaw(void)
{
    g_imu.yaw_mdeg = 0;
    g_imu.yaw_rem_num = 0;
}

int32_t imu_get_yaw_tdeg(void)
{
    return g_imu.yaw_mdeg / 100;
}

const imu_state_t *imu_get_state(void)
{
    return &g_imu;
}
