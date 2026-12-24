/* Exercise the native controller with the same fake UART and IMU as test_green_trip. */
#include <assert.h>
#define main uart_replay_main
#include "test_green_trip.c"
#undef main

static void lost_lock(int range, int misses, mission_step_t next, int pivot)
{
    enter_step(MS_ALIGN_APPROACH);
    trip.rim = 1;
    stage.capture.pick_mode = 3;
    stage.capture.range = range;
    step_ctx.misses = misses;
    begin_recovery(next, "test");
    assert(stage.recover.phase == (pivot ? PIVOT_AWAY : BACK_UP));
}

int main(void)
{
    mission_vision_t v = {0};
    mission_init();
    g_app.team = TEAM_RED;
    trip.scattered = 1;
    v.flags = MV_CLUSTER | MV_SCATTER;
    v.dy = -200;
    trip.cuts = 4;
    assert(!inspect_rim(&v));
    trip.cuts = 5;
    assert(inspect_rim(&v));
    v.dy = 165;
    assert(!inspect_rim(&v));
    trip.cut_retreats = 1;
    assert(inspect_rim(&v));
    v.dy = 140;
    assert(!inspect_rim(&v));
    trip.cut_retreats = 2;
    trip.same_sector = 3;
    assert(inspect_rim(&v));
    v.flags = MV_HAZARD;
    assert(!inspect_rim(&v));

    lost_lock(400, 3, MS_RELOCATE, 1);
    lost_lock(400, 1, MS_RELOCATE, 0);
    lost_lock(150, 3, MS_RELOCATE, 0);
    lost_lock(400, 3, MS_UNSTICK, 0);

    /* A real observed jump which passed the old 85/120 mm tolerances. */
    enter_step(MS_ALIGN_APPROACH);
    stage.capture.pick_mode = 3;
    stage.capture.pick_x = -40;
    stage.capture.pick_y = 207;
    v.flags = MV_TARGET | MV_PICK | MV_PICK_NEAR;
    v.dx = 14;
    v.dy = 281;
    v.rx_tick_ms = hal_millis();
    pickup_approach(&v, 1, 0);
    assert(g_app.mstep == MS_RELOCATE && !linear && !turn);
    return 0;
}
