/* Feed address ACKs and WHO_AM_I bits to the real bit-banged IMU driver. */
#include <assert.h>
#include <stdint.h>
#include <string.h>
#define BSP_CORE_H
#define __NOP() ((void)0)
#define gpio_config_od(port,pin) ((void)0)
#define gpio_write(port,pin,high) ((void)(high))
#define hal_led_set(pin,on) ((void)0)
#define mem_zero(ptr,n) memset(ptr,0,n)
static unsigned ticks, reads, first_ack, identity, disconnect;
static void hal_wait_10ms(void) { ticks++; }
void k230_poll_rx(void) {}

typedef struct { unsigned IDR; } pins_t;
static pins_t *sample(void)
{
    static pins_t pins;
    unsigned i = reads++;
    unsigned bit = i < first_ack || (disconnect && ticks > 10);
    if (i >= first_ack + 3 && i < first_ack + 11)
        bit = (identity >> (first_ack + 10 - i)) & 1U;
    pins.IDR = bit << 9;
    return &pins;
}
#define GPIOB sample()
#include "drv_imu.c"

static void check(unsigned missed, unsigned who, unsigned lost, int ok, unsigned duration)
{
    reads = ticks = 0;
    first_ack = missed;
    identity = who;
    disconnect = lost;
    assert(imu_init_and_calibrate() == ok);
    assert(imu_get_state()->online == ok && ticks == duration);
    if (ok) assert(imu_get_state()->addr == 0x68 + (int)(missed % 2));
}
int main(void)
{
    check(0, 0x68, 0, 1, 210);
    check(1, 0x68, 0, 1, 210);
    check(10, 0x68, 0, 1, 260);
    check(12, 0x68, 0, 0, 50);
    check(0, 0xff, 0, 0, 50);
    check(0, 0x68, 1, 0, 210);
    return 0;
}
