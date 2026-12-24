/* Compile against the same simulated chassis and IMU as the UART tests. */
#include <assert.h>
#define main uart_replay_main
#include "test_green_trip.c"
#undef main

static void start_turn(int heading, int sign)
{
    mission_init();
    enter_step(MS_FIND_ZONE);
    imu.online = 1;
    trip.scattered = 1;
    trip.x_q10 = 200 * 1024;
    trip.y_q10 = 500 * 1024;
    yaw = heading;
    chassis_stop();
    stage.delivery.homing = 2;
    stage.delivery.turn_active = sign;
}

int main(void)
{
    mission_vision_t v = {0};
    v.flags = MV_HAZARD;
    start_turn(800, 1);
    assert(coarse_return(&v, 10) && !linear && turn > 0);
    start_turn(1700, 1);
    assert(coarse_return(&v, 10) && !linear && turn < 0);
    start_turn(-800, -1);
    trip.x_q10 = -400 * 1024;
    assert(coarse_return(&v, 10) && !linear && turn < 0);

    start_turn(1680, -1);
    stage.delivery.detour = 1;
    stage.delivery.detours = 2;
    stage.delivery.return_yaw_tdeg = 1540;
    v.flags = MV_ZONE | MV_HAZARD;
    assert(coarse_return(&v, 10) && !linear && stage.delivery.homing);
    v.flags = MV_ZONE | MV_OPPONENT;
    assert(coarse_return(&v, 20) && !linear && stage.delivery.homing);
    v.flags = MV_ZONE;
    v.zone_dx = BAY_STEER_LIMIT_PX + 1;
    assert(coarse_return(&v, 30) && !linear && stage.delivery.homing);
    v.zone_dx = BAY_STEER_LIMIT_PX;
    assert(!coarse_return(&v, 40) && !stage.delivery.homing && !stage.delivery.detour);
    assert(g_app.mstep == MS_FIND_ZONE);
    /* Far from home a clear detour is short and homeward only. */
    start_turn(1400, 0);
    v.flags = 0;
    trip.y_q10 = 1000 * 1024;
    stage.delivery.detour = 2;
    stage.delivery.return_yaw_tdeg = 1400;
    chassis.odom_mm = 159;
    assert(coarse_return(&v, 10) && linear == 58 && !turn);
    chassis.odom_mm = 160;
    assert(coarse_return(&v, 20) && !stage.delivery.detour && !linear);
    yaw = 700;
    stage.delivery.detour = 2;
    chassis.odom_mm = 0;
    assert(coarse_return(&v, 30) && !stage.delivery.detour && !linear);
    v.flags = MV_ZONE;
    v.zone_dx = 0;
    assert(coarse_return(&v, 40) && linear == 58);
    v.flags |= MV_HAZARD;
    assert(coarse_return(&v, 50) && !linear);
    start_turn(1800, 0);
    v.flags = MV_ZONE;
    chassis.odom_mm = 1101;
    assert(!coarse_return(&v, 60) && !stage.delivery.homing);
    start_turn(1800, 0);
    chassis.odom_mm = 0;
    v.flags |= MV_WAIT;
    assert(!coarse_return(&v, 70) && !linear && !stage.delivery.homing);

    /* A single unclear frame stops the second pivot without advancing.
     * Reacquire on clear evidence, or stop safely on a persistent blockage. */
    start_turn(1750, -1);
    stage.delivery.detour = 1;
    stage.delivery.detours = 2;
    stage.delivery.return_yaw_tdeg = 1350;
    v.flags = MV_WAIT;
    assert(coarse_return(&v, 10) && !linear && !turn);
    assert(step_ctx.misses == 1 && g_app.mstep == MS_FIND_ZONE);
    v.flags = 0;
    assert(coarse_return(&v, 20) && !linear && turn < 0 && !step_ctx.misses);
    v.flags = MV_WAIT;
    for (int i = 0; i < DROP_FRAMES; i++)
        assert(coarse_return(&v, 30) && !linear && !turn);
    assert(g_app.mstep == MS_HOLD);
    start_turn(1800, 0);

    /* No extra search or alignment time. Only finish a confirmed stroke. */
    g_app.team = TEAM_RED;
    enter_step(MS_ESCORT_PUSH);
    stage.delivery.delivery_start_ms = 0;
    stage.delivery.delivery_yaw_tdeg = yaw;
    stage.delivery.bay_phase = BAY_CROSS;
    stage.delivery.phase_ms = DELIVERY_LIMIT_MS - 500;
    tick = DELIVERY_LIMIT_MS;
    v.flags = 0;
    v.view = MV_VIEW_ZONE;
    v.rx_tick_ms = tick;
    servo_init();
    deliver(&v, 1);
    assert(g_app.mstep == MS_ESCORT_PUSH && linear == 55);
    chassis.odom_mm = ZONE_FIRST_PUSH_MM - 35;
    deliver(&v, 1);
    assert(g_app.mstep == MS_ESCORT_PUSH && linear == 40);
    stage.delivery.delivery_yaw_tdeg = yaw = 1600;
    deliver(&v, 1);
    assert(g_app.mstep == MS_ESCORT_PUSH && linear == 55);
    tick = stage.delivery.phase_ms + 3500;
    v.rx_tick_ms = tick;
    deliver(&v, 1);
    assert(g_app.mstep == MS_HOLD && !linear);
    return 0;
}
