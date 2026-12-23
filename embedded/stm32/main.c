/* RescueBot R01 reset entry point and cooperative scheduler. */
#include "hal_lowlevel.h"
#include "chassis_ctrl.h"
#include "cli_telemetry.h"
#include "mission_ctrl.h"

void Reset_Handler(void);

static void Fault_Handler(void)
{
    TIM8->CCR1 = 0U;
    TIM8->CCR2 = 0U;
    TIM8->CCR3 = 0U;
    TIM8->CCR4 = 0U;
    TIM8->BDTR = 0U;
    gpio_write(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);
    for (;;) {
        __NOP();
    }
}

__attribute__((used, section("RESET"), aligned(512)))
const uintptr_t vector_table[16 + UART4_IRQn + 1] = {
    SRAM1_BASE + 128U * 1024U,
    (uintptr_t)Reset_Handler,
    [2] = (uintptr_t)Fault_Handler,
    [3] = (uintptr_t)Fault_Handler,
    [4] = (uintptr_t)Fault_Handler,
    [5] = (uintptr_t)Fault_Handler,
    [6] = (uintptr_t)Fault_Handler,
    [16 + UART4_IRQn] = (uintptr_t)UART4_IRQHandler
};

static void update_battery_alarm(uint32_t tick10)
{
    const vbat_state_t *b;

    vbat_update_100ms();
    b = vbat_get_state();
    if (b->crit_warn) {
        if ((tick10 % 200U) == 0U) {
            hal_buzzer_beep_ms(120U);
        }
        if ((tick10 % 400U) == 0U) {
            dbg_puts("!! CRITICAL LOW BATTERY (<9.8V) !!\r\n");
        }
    } else if (b->low_warn) {
        if ((tick10 % 400U) == 0U) {
            hal_buzzer_beep_ms(70U);
        }
    }
}

static void update_status_leds(uint32_t tick10)
{
    robot_mode_t mode = mission_get_ctx()->mode;

    if (chassis_get_telemetry()->fault_wheel >= 0) {
        hal_led_set(LED_G_PIN, 0);
        hal_led_set(LED_B_PIN, 0);
        hal_led_set(LED_R_PIN, ((tick10 / 10U) & 1U) ? 1 : 0);
    } else if (mode == MODE_AUTO_MISSION) {
        int fresh = mission_is_fresh();
        int halted = mission_get_ctx()->mstep == MS_HOLD;
        int done = mission_get_ctx()->mstep == MS_DONE;
        hal_led_set(LED_R_PIN, !done && (halted || !fresh));
        hal_led_set(LED_G_PIN, done || (!halted && fresh));
        hal_led_set(LED_B_PIN, fresh && (k230_get_mission()->flags & MV_TARGET));
    } else if (mode == MODE_IDLE) {
        mission_idle_leds(tick10);
    } else {
        hal_led_set(LED_G_PIN, 1);
        hal_led_set(LED_B_PIN, (k230_is_fresh() && k230_get_state()->found > 0) ? 1 : 0);
        hal_led_set(LED_R_PIN, (mode == MODE_VISION_TRACK && !k230_is_fresh()) ? 1 : 0);
    }
}

void Reset_Handler(void)
{
    uint32_t tick10 = 0U;
    int imu_ok;

    __disable_irq();
    SCB->VTOR = FLASH_BASE;
    __DSB();
    __ISB();

    hal_init_core();
    servo_init();
    k230_init();
    wifi_init();
    chassis_init();
    vbat_init();

    mission_init();
    __enable_irq();
    cli_print_boot_banner();
    imu_ok = imu_init_and_calibrate();
    if (imu_ok) {
        dbg_puts("MPU6050 OK (PB8/PB9, addr=0x68).\r\n");
    } else {
        dbg_puts("WARN: MPU6050 not detected; heading-hold disabled.\r\n");
    }
    cli_print_vbat_detail();
    hal_buzzer_beep_ms(70U);

    cli_print_help(0);

    for (;;) {
        int k1 = 0, k2 = 0;

        hal_wait_10ms();
        tick10++;

        /* 100 Hz IMU, servos, buttons and debug commands. */
        imu_update_10ms();
        servo_update_10ms();
        hal_ui_poll_10ms(&k1, &k2);
        mission_handle_keys(k1, k2);
        wifi_poll_10ms();
        cli_poll_commands();

        /* 50 Hz mission and wheel speed control. */
        if ((tick10 & 1U) == 0U) {
            mission_step_20ms();
            k230_poll_rx();
            chassis_update_20ms();
            k230_poll_rx();
        }

        if ((tick10 % 10U) == 0U) {
            update_battery_alarm(tick10);
        }
        update_status_leds(tick10);
        if ((tick10 % 25U) == 0U) {
            cli_print_dashboard();
        }
    }
}
