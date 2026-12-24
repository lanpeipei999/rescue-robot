/* Replay Python-generated packets through the real UART, CLI, servo and mission code.
   The host provides mock registers, encoders and a deterministic 20 ms clock. */
#include "mock_uart.h"
#include "chassis_ctrl.h"
#include "drv_imu.h"
#include "drv_vbat.h"

static chassis_telemetry_t chassis;
static vbat_state_t battery;
static imu_state_t imu;
static int yaw, zero_count, heading_goal, beep, beep_count, retry_limit;
static int leds, turn_ticks;
static int linear, turn;
static const char *keys;

/* Keep servo_init(), the slew limiter and both PWM outputs under test. */
static struct {
    uint32_t CR1, CCER, CCMR1, PSC, ARR, CCR1, CCR2, EGR, SR;
} mock_timer;
#define TIM9 (&mock_timer)
enum {
    BSP_HSI_HZ = 16000000U, TIM_CR1_ARPE = 128U, TIM_CR1_CEN = 1U,
    TIM_CCMR1_OC1M_2 = 64U, TIM_CCMR1_OC1M_1 = 32U, TIM_CCMR1_OC1PE = 8U,
    TIM_CCMR1_OC2M_2 = 16384U, TIM_CCMR1_OC2M_1 = 8192U, TIM_CCMR1_OC2PE = 2048U,
    TIM_CCER_CC1E = 1U, TIM_CCER_CC2E = 16U, TIM_EGR_UG = 1U
};
#include "drv_servo.c"

static char hold_reason[128];
static int next_reason;
static void dbg_puts(const char *s)
{
    if (next_reason) {
        snprintf(hold_reason, sizeof hold_reason, "%s", s);
        next_reason = 0;
    }
    if (!strcmp(s, "[HOLD] ") || !strcmp(s, "[RECHECK] ")) next_reason = 1;
    if (!strcmp(s, "retry limit")) retry_limit++;
}
static void dbg_put_i32(int32_t x) { (void)x; }
static void dbg_putc(char x) { (void)x; }
static void dbg_put_tenths(int32_t x, int sign) { (void)x; (void)sign; }
static int dbg_getc_nonblock(char *c)
{
    if (!*keys) return 0;
    *c = *keys++;
    return 1;
}
static void hal_buzzer_beep_ms(uint32_t t) { beep = (int)t; beep_count++; }
static void hal_led_set(uint32_t pin, int on)
{
    int mask = pin == LED_R_PIN ? 1 : pin == LED_B_PIN ? 2 : 4;
    if (on) leds |= mask;
    else leds &= ~mask;
}
#ifdef SHOPB_CORNER_BENCH
#include "corner.h"
#endif
#include "mission_core.c"
#include "mission_search.c"
#include "mission_capture.c"
#include "mission_delivery.c"
#include "mission_actions.c"
#include "drv_wifi.h"
static const char *wireless_keys = "";
static int wifi_queries;
int wifi_getc_nonblock(char *c)
{
    if (!*wireless_keys) return 0;
    *c = *wireless_keys++;
    return 1;
}
void wifi_get_status(wifi_status_t *s)
{
    wifi_queries++;
    memset(s, 0, sizeof(*s));
    s->state = "INIT";
}
#include "cli_telemetry.c"

void chassis_stop(void) { linear = turn = turn_ticks = chassis.running = 0; }
void chassis_clear_fault(void) { chassis_stop(); chassis.fault_wheel = -1; }
void chassis_zero_odom(void) { chassis.odom_mm = 0; }
void chassis_set_vw(int32_t v, int32_t w) { linear = v; turn = w; chassis.running = v || w; }
int32_t chassis_get_odom_mm(void) { return chassis.odom_mm; }
const chassis_telemetry_t *chassis_get_telemetry(void) { return &chassis; }
void chassis_drive_heading(int32_t v, int32_t y)
{
    int32_t correction = imu_heading_error_tdeg(y) * HEADING_KP_Q100 / 100;
    heading_goal = y;
    chassis_set_vw(v, clamp_i32(correction, -HEADING_MAX_TURN_RPM, HEADING_MAX_TURN_RPM));
}
int chassis_turn_to_yaw(int32_t angle)
{
    int32_t error = angle - yaw;
    heading_goal = angle;
    if (magnitude(error) <= TURN_TOL_TDEG) {
        chassis_set_vw(0, 0);
        return ++turn_ticks >= 8;
    }
    turn_ticks = 0;
    chassis_set_vw(0, error > 0 ? TURN_MIN_RPM : -TURN_MIN_RPM);
    return 0;
}
void imu_zero_yaw(void) { yaw = 0; zero_count++; }
int32_t imu_get_yaw_tdeg(void) { return yaw; }
const imu_state_t *imu_get_state(void) { return &imu; }
const vbat_state_t *vbat_get_state(void) { return &battery; }

static void advance_servos(int stall_claw)
{
    uint32_t goal = g_servo.claw_tgt;
    if (stall_claw) servo_set_claw_target(servo_get_claw_us());
    for (int i=0; i<2; ++i) {
        uint32_t pitch = servo_get_gimbal_us(), guard = servo_get_claw_us();
        servo_update_10ms();
        assert(pitch == servo_get_gimbal_us() || guard == servo_get_claw_us());
    }
    if (stall_claw) servo_set_claw_target(goal);
    assert(TIM9->CCR1 == servo_get_gimbal_us() && TIM9->CCR2 == servo_get_claw_us());
}

static void check_navigation(void)
{
    mission_vision_t v;
    memset(&v, 0, sizeof v);
    imu.online = 1;
    assert(nav_sine(0) == 0 && nav_sine(90) == 1024 && nav_sine(-450) == -1024);
    assert(nav_sine(210) == -512 && nav_sine(540) == 0);
    chassis.odom_mm = 20;
    integrate_travel();
    assert(trip.x_q10 == 0 && trip.y_q10 == 20 * 1024);
    trip.previous_mm = 20;
    yaw = 900;
    chassis.odom_mm = 11;
    integrate_travel();
    assert(trip.x_q10 == -9 * 1024 && trip.y_q10 == 20 * 1024);
    trip.scattered = 1;
    scan_turn(-22, 100);
    scan_turn(-22, 699);
    assert(turn == -30 && !stage.delivery.escape);
    scan_turn(-22, 700);
    assert(stage.delivery.escape && !turn && !linear);
    v.rx_tick_ms = 720;
    assert(coarse_return(&v, 720) && linear == -30 && !turn);
    chassis.odom_mm = -70;
    assert(coarse_return(&v, 740) && !stage.delivery.escape && !linear);
    stage.delivery.homing = 1;
    trip.x_q10 = BAY_LAUNCH_X_MM * 1024;
    trip.y_q10 = (BAY_LAUNCH_Y_MM - 1200) * 1024;
    yaw = 0;
    assert(coarse_return(&v, 760) && linear > 0);
    trip.y_q10 += 250 * 1024;
    assert(!coarse_return(&v, 780) && !stage.delivery.homing);
    stage.delivery.homing = 1;
    trip.y_q10 -= 250 * 1024;
    v.flags = MV_ZONE;
    assert(!coarse_return(&v, 800) && !stage.delivery.homing);
    chassis.odom_mm = 100;
    integrate_travel();
    assert(trip.nav_lost);
}

int main(int argc, char **argv)
{
    int ms, delta, yaw_input, stall_claw;
    char command[64], packet[128];
    if (argc == 2 && !strcmp(argv[1], "--check-navigation")) {
        check_navigation();
        return 0;
    }
    servo_init();
    assert(TIM9->CCR2 == CLAW_OPEN_US && g_servo.claw_tgt == CLAW_OPEN_US);
    mission_init();
    keys = "";
    g_app.mode = MODE_AUTO_MISSION;
    wireless_keys = "1egwW";
    cli_poll_commands();
    assert(*wireless_keys == 'e');
    while (*wireless_keys) cli_poll_commands();
    assert(g_app.mode == MODE_AUTO_MISSION && g_app.gimbal_track_en);
    assert(g_servo.claw_tgt == CLAW_OPEN_US && wifi_queries == 2);
    mission_init();
    k230_init();
    imu.online = 1;
    chassis_clear_fault();
    while (scanf("%d%d%d%63s%127s", &ms, &delta, &yaw_input, command, packet) == 5) {
        reply[0] = 0;
        reply_len = 0;
        heading_goal = INT32_MAX;
        if (yaw_input != INT32_MAX) yaw = yaw_input;
        stall_claw = !strcmp(command, "STALL_CLAW");
        if (stall_claw) assert(mission_get_ctx()->mstep == MS_VERIFY_SEAT);
#ifdef SHOPB_CORNER_BENCH
        else if (visual_command(command)) { /* Consumed by the host controller. */ }
#endif
        else if (!strcmp(command, "KEY1")) mission_handle_keys(1, 0);
        else if (!strcmp(command, "KEY2")) mission_handle_keys(0, 1);
        else if (!strcmp(command, "NO_IMU")) imu.online = 0;
        else if (!strcmp(command, "WRAP")) tick = UINT32_MAX - 1500U;
        else {
            keys = command;
            if (command[0] == '!') chassis.fault_wheel = DRIVE_LEFT;
            cli_poll_commands();
        }
        assert(ms >= 20 && ms % 20 == 0);
        while (ms > 0) {
            tick += 20;
            ms -= 20;
            advance_servos(stall_claw);
            if (!ms) {
                chassis.odom_mm += delta;
                if (packet[0] == '$') { feed(packet); feed("\n"); }
            }
            mission_step_20ms();
            if (mission_get_ctx()->mode == MODE_IDLE) mission_idle_leds(tick / 10U);
        }
        reply[strcspn(reply, "\n")] = 0;
        printf("%s %s %d %d %u %u %d %d %d %d %u %d %d %d %d %d %u %u %u %s|%d|%s\n",
               mission_mode_name(mission_get_ctx()->mode), mission_step_name(),
               linear, turn, g_servo.claw_tgt, g_servo.gimbal_tgt, yaw, zero_count, heading_goal,
               beep, mission_delivered(), retry_limit, beep_count, leds,
               mission_get_ctx()->team, chassis.fault_wheel,
               tick - mission_get_ctx()->mission_start_ms,
               TIM9->CCR1, TIM9->CCR2, reply,
               g_app.mstep == MS_HOLD && step_ctx.hold_recheck,
               g_app.mstep == MS_HOLD ? hold_reason : "");
        fflush(stdout);
    }
    return 0;
}
