/* Exercise the production mixer, timer deltas, PI and cutoff without hardware. */
#include <assert.h>
#include <stdint.h>
#include <string.h>
#define HAL_LOWLEVEL_H
#include "../board_pins.h"
#include "../car_config.h"
typedef struct {
    uint32_t CR1, SMCR, CCMR1, CCMR2, CCER, PSC, ARR, CNT, EGR, SR;
    uint32_t CCR1, CCR2, CCR3, CCR4, BDTR;
} TIM_TypeDef;
static TIM_TypeDef left, right, pwm_regs;
#define TIM1 (&left)
#define TIM3 (&right)
#define TIM8 (&pwm_regs)
#define TIM_BDTR_MOE 1U
#define TIM_CCER_CC1E 1U
#define TIM_CCER_CC2E 16U
#define TIM_CCER_CC4E 4096U
#define TIM_CCMR1_CC1S_0 1U
#define TIM_CCMR1_CC2S_0 1U
#define TIM_CCMR1_OC1M_1 1U
#define TIM_CCMR1_OC1M_2 1U
#define TIM_CCMR1_OC1PE 1U
#define TIM_CCMR1_OC2M_1 1U
#define TIM_CCMR1_OC2M_2 1U
#define TIM_CCMR1_OC2PE 1U
#define TIM_CCMR2_OC3M_1 1U
#define TIM_CCMR2_OC3M_2 1U
#define TIM_CCMR2_OC3PE 1U
#define TIM_CCMR2_OC4M_1 1U
#define TIM_CCMR2_OC4M_2 1U
#define TIM_CCMR2_OC4PE 1U
#define TIM_CR1_ARPE 1U
#define TIM_CR1_CEN 1U
#define TIM_EGR_UG 1U
#define TIM_SMCR_SMS_0 1U
#define TIM_SMCR_SMS_1 1U
#define TIM_T 1U

typedef uint32_t GPIO_TypeDef;
static GPIO_TypeDef pins[7];
#define GPIOB (pins+1)
#define GPIOC (pins+2)
#define GPIOE (pins+4)
#define GPIOF (pins+5)
#define GPIOG (pins+6)
static void gpio_write(GPIO_TypeDef *p, unsigned n, int v) {
    if (v) *p |= 1U << n;
    else *p &= ~(1U << n);
}
#define gpio_config_output gpio_write
#define gpio_config_af(port,pin,af,pull) ((void)0)
#define mem_zero(p,n) memset(p,0,n)
#define dbg_puts(s) ((void)0)
#define dbg_put_i32(n) ((void)0)
#define hal_buzzer_beep_ms(n) ((void)0)
static struct { int online; } imu;
#define imu_get_state() (&imu)
#define imu_heading_error_tdeg(t) (t)
#define imu_get_yaw_tdeg() 0
#include "../chassis_ctrl.c"

static void tick(int l, int r) {
    left.CNT = (uint16_t)(left.CNT - l);
    right.CNT = (uint16_t)(right.CNT + r);
    chassis_update_20ms();
    assert(!pwm_regs.CCR2 && !pwm_regs.CCR3);
    assert(!g_ch.tel.meas_drpm[1] && !g_ch.tel.meas_drpm[2]);
}
static void stopped(void) {
    assert(!pwm_regs.CCR1 && !pwm_regs.CCR4 && !g_ch.tel.running);
    assert(!(*MOTOR_STBY_PORT & (1U << MOTOR_STBY_PIN)));
}
static void lost(int slot) {
    int i;
    chassis_init();
    chassis_set_vw(60, 0);
    for (i=0; i<100 && g_ch.tel.fault_wheel<0; ++i)
        tick(slot==0 ? 0 : 31, slot==3 ? 0 : 31);
    assert(g_ch.tel.fault_wheel==slot && g_ch.w[slot].stall_ticks==50);
    stopped();
    chassis_set_vw(30, 0);
    tick(0,0);
    stopped();
    chassis_clear_fault();
    assert(g_ch.tel.fault_wheel==-1);
}
int main(void) {
    int i;
    chassis_init();
    stopped();
    assert(pwm_regs.CCER==(TIM_CCER_CC1E | TIM_CCER_CC4E));
    chassis_set_vw(60,0);
    tick(0,0);
    assert(pwm_regs.CCR1 && pwm_regs.CCR4);
    for(i=0;i<142;i++) tick(11,11);
    assert(chassis_get_odom_mm()==204 && g_ch.tel.fault_wheel==-1);
    chassis_zero_odom();
    tick(-1562,-1562);
    assert(chassis_get_odom_mm()==-204);
    chassis_stop();
    stopped();
    chassis_zero_odom();
    chassis_set_vw(0,30);
    tick(0,0);
    assert(g_ch.tel.last_pwm[0]<0 && g_ch.tel.last_pwm[3]>0);
    tick(-16,16);
    assert(g_ch.tel.odom_counts==0);
    chassis_set_vw(100,-50);
    assert(g_ch.w[0].target_drpm==1100 && g_ch.w[3].target_drpm==500);
    chassis_set_vw(0,0);
    stopped();
    lost(0);
    lost(3);
    return 0;
}
