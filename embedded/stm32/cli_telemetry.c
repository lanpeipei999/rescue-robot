/* USART1 command dispatch and operator telemetry. */
#include "cli_telemetry.h"
#include "bsp_core.h"
#include "car_config.h"
#include "chassis_ctrl.h"
#include "drv_imu.h"
#include "drv_k230.h"
#include "drv_wifi.h"
#include "drv_servo.h"
#include "drv_vbat.h"
#include "mission_ctrl.h"

void cli_print_boot_banner(void)
{
    dbg_puts("\r\n================================================\r\n");
    dbg_puts("  RescueBot R01 Unified Firmware (F407 + K230)  \r\n");
    dbg_puts("================================================\r\n");
    dbg_puts("Calibrating onboard MPU6050 (2.0 s, keep still)...\r\n");
}

void cli_print_help(int detailed)
{
    dbg_puts("IDLE: KEY2 cycles DIR/RED/BLUE, KEY1 starts | running: either key stops\r\n");
    dbg_puts("UART: 0=STOP 1=VISION 2=HEADING 3=TURN90 4=START 180s w=WiFi\r\n");
    dbg_puts("START: search green directly | IDLE: n/r/b select DIR/RED/BLUE");
    if (detailed) {
        dbg_puts("\r\no/e=claw open/escort u/d/h=gimbal up/down/home g=track v=vbat z=zero ?=help\r\n");
    } else {
        dbg_puts(" | o/e u/d/h g v=vbat z=zero\r\n");
    }
}

void cli_print_vbat_detail(void)
{
    const vbat_state_t *b = vbat_get_state();
    uint32_t v_cV = (b->vbat_mv + 5U) / 10U; /* centi-volts, e.g. 1182 -> 11.82V */
    dbg_puts(">> BAT=");
    dbg_put_i32((int32_t)(v_cV / 100U));
    dbg_putc('.');
    dbg_putc((char)('0' + ((v_cV / 10U) % 10U)));
    dbg_putc((char)('0' + (v_cV % 10U)));
    dbg_puts("V (raw=");
    dbg_put_i32((int32_t)b->raw_adc);
    dbg_puts(" pin=");
    dbg_put_i32((int32_t)b->pin_mv);
    dbg_puts("mV div=");
    dbg_put_i32((int32_t)(VBAT_DIV_Q100 / 100U));
    dbg_putc('.');
    dbg_putc((char)('0' + ((VBAT_DIV_Q100 / 10U) % 10U)));
    dbg_putc((char)('0' + (VBAT_DIV_Q100 % 10U)));
    dbg_puts("x");
    if (!b->connected) {
        dbg_puts(" [OFF/UNPLUGGED]");
    } else if (b->crit_warn) {
        dbg_puts(" [CRIT LOW!]");
    } else if (b->low_warn) {
        dbg_puts(" [LOW WARN]");
    } else {
        dbg_puts(" [OK]");
    }
    dbg_puts(")\r\n");
}

void cli_print_dashboard(void)
{
    const app_ctx_t *app = mission_get_ctx();
    const chassis_telemetry_t *ch = chassis_get_telemetry();
    const vision_state_t *v = k230_get_state();
    const vbat_state_t *b = vbat_get_state();
    int i;

    dbg_puts("["); dbg_puts(mission_mode_name(app->mode)); dbg_puts("] ");
    dbg_puts("Y="); dbg_put_tenths(imu_get_yaw_tdeg(), 1);
    dbg_puts(" D="); dbg_put_i32(ch->odom_mm);
    dbg_puts(" BAT=");
    if (b->connected) {
        dbg_put_tenths((int32_t)((b->vbat_mv + 50U) / 100U), 0);
        dbg_putc('V');
        if (b->crit_warn) dbg_puts("!!");
        else if (b->low_warn) dbg_putc('!');
    } else {
        dbg_puts("OFF");
    }
    dbg_puts(" | ");

    if (app->mode == MODE_IDLE || app->mode == MODE_AUTO_MISSION) {
        dbg_puts(app->team == TEAM_RED ? "RED " : app->team == TEAM_BLUE ? "BLUE " : "DIR ");
    }
    if (app->mode == MODE_AUTO_MISSION) {
        const mission_vision_t *m = k230_get_mission();
        dbg_puts(mission_step_name());
        dbg_puts(" sent="); dbg_put_i32((int32_t)mission_delivered());
        if (mission_is_fresh()) {
            dbg_puts(" flags="); dbg_put_i32(m->flags);
            dbg_puts(" dx="); dbg_put_i32(m->dx);
            if (app->mstep == MS_VERIFY_SEAT || app->mstep == MS_PROBE ||
                app->mstep == MS_BREAK_CLUSTER ||
                (app->team == TEAM_UNSET && app->mstep == MS_ESCORT_PUSH)) {
                dbg_puts(" dy="); dbg_put_i32(m->dy);
                dbg_puts(" px="); dbg_put_i32(m->pixels);
            }
            if (app->team != TEAM_UNSET) {
                dbg_puts(" zone="); dbg_put_i32(m->zone_dx);
            }
        } else dbg_puts(" K:WAIT");
    } else if (k230_is_fresh()) {
        dbg_puts("K:c"); dbg_put_i32(v->cls);
        dbg_puts(" f"); dbg_put_i32(v->found);
        dbg_puts(" dx="); dbg_put_i32(v->dx);
        dbg_puts(" a="); dbg_put_i32(v->area);
    } else {
        dbg_puts("K:WAIT");
    }

    dbg_puts(" | R:");
    for (i = 0; i < 4; i++) {
        if (i > 0) dbg_putc(',');
        dbg_put_i32(ch->meas_drpm[i] / 10);
    }
    dbg_puts(" | S:");
    dbg_put_i32((int32_t)servo_get_gimbal_us());
    dbg_putc('/');
    dbg_put_i32((int32_t)servo_get_claw_us());
    dbg_puts("\r\n");
}

static void print_wifi(void)
{
    wifi_status_t s;
    wifi_get_status(&s);
    dbg_puts("WiFi "); dbg_puts(s.state);
    dbg_puts(" id="); dbg_put_i32(s.link);
    dbg_puts(" TX="); dbg_put_i32(s.tx);
    dbg_puts(" RX="); dbg_put_i32(s.rx);
    dbg_puts(" drop="); dbg_put_i32(s.dropped);
    dbg_puts(" AT="); dbg_put_i32(s.step);
    dbg_puts(" ERR="); dbg_put_i32(s.uart_errors);
    dbg_puts(" OVR="); dbg_put_i32(s.uart_overflow);
    dbg_puts("\r\n");
}

void cli_poll_commands(void)
{
    char pc_ch;

    int wireless = 0;

    /* Preserve USB priority. Bound synchronous replies to a wireless burst. */
    while (!wireless) {
        if (!dbg_getc_nonblock(&pc_ch)) {
            if (!wifi_getc_nonblock(&pc_ch)) break;
            wireless = 1;
        }
        if (mission_get_ctx()->mode == MODE_AUTO_MISSION &&
            pc_ch != '0' && pc_ch != '?' && pc_ch != 'v' && pc_ch != 'V' &&
            pc_ch != 'w' && pc_ch != 'W') continue;
        switch (pc_ch) {
            case 'n': case 'N': mission_select_team(TEAM_UNSET); break;
            case 'r': case 'R': mission_select_team(TEAM_RED); break;
            case 'b': case 'B': mission_select_team(TEAM_BLUE); break;
            case '0': mission_enter_mode(MODE_IDLE); break;
            case '1': mission_enter_mode(MODE_VISION_TRACK); break;
            case '2': mission_enter_mode(MODE_HEADING_HOLD); break;
            case '3': mission_enter_mode(MODE_TURN_90); break;
            case '4': mission_enter_mode(MODE_AUTO_MISSION); break;
            case 'o': case 'O': servo_set_claw_target(CLAW_OPEN_US); break;
            case 'e': case 'E': servo_set_claw_target(CLAW_ESCORT_US); break;
            case 'u': case 'U': servo_set_gimbal_target(servo_get_gimbal_us() - 50U); break;
            case 'd': case 'D': servo_set_gimbal_target(servo_get_gimbal_us() + 50U); break;
            case 'h': case 'H': servo_set_gimbal_target(GIMBAL_HOME_US); break;
            case 'g': case 'G':
                mission_toggle_gimbal_track();
                dbg_puts(mission_get_ctx()->gimbal_track_en ? ">> Gimbal dy track ON\r\n" : ">> Gimbal dy track OFF\r\n");
                break;
            case 'v': case 'V':
                cli_print_vbat_detail();
                break;
            case 'z': case 'Z':
                imu_zero_yaw();
                chassis_zero_odom();
                dbg_puts(">> Yaw & Odom zeroed\r\n");
                break;
            case 'w': case 'W': print_wifi(); break;
            case '?': cli_print_help(1); break;
            default: break;
        }
    }
}
