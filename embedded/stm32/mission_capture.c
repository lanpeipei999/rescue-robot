/* Approach, seat verification, probing and pair separation. */
#include "mission_internal.h"

void step_vision_track(void)
{
    const vision_state_t *v = k230_get_state();
    int32_t rpm = VISION_APPROACH_RPM;

    if (!k230_is_fresh() || v->found <= 0 || v->cls != 1) {
        chassis_stop();
        servo_set_claw_target(CLAW_OPEN_US);
        if (hal_millis() - g_app.vision_last_seen_ms > 1500U)
            servo_set_gimbal_target(GIMBAL_HOME_US);
        return;
    }
    g_app.vision_last_seen_ms = hal_millis();
    if (v->area >= VISION_CLOSE_AREA_PX) {
        rpm = VISION_ESCORT_RPM;
        servo_set_claw_target(CLAW_ESCORT_US);
    } else {
        if (magnitude(v->dx) > 120) rpm = 15;
        servo_set_claw_target(CLAW_OPEN_US);
    }
    if (g_app.gimbal_track_en) gimbal_track_dy_on_new_frame(v->dy, v->ok_cnt);
    chassis_set_vw(rpm, vision_dx_to_turn_rpm(v->dx));
}

static void begin_pair(void)
{
    if (trip.pair_attempts >= PAIR_LIMIT || trip.cluster_breaks >= MAX_CLUSTER_BREAKS ||
        !imu_get_state()->online) {
        relocate("pair limit or no IMU");
        return;
    }
    enter_step(MS_SEPARATE);
    trip.pair_attempts++;
    trip.cluster_breaks++;
    stage.capture.separated = trip.low_scan = 1;
    stage.capture.pair_phase = PAIR_BACK;
    trip.last_motion_ms = hal_millis();
    chassis_zero_odom();
    servo_set_gimbal_target(GIMBAL_LOOK_NEAR_US);
    servo_set_claw_target(CLAW_OPEN_US);
    dbg_puts("[PAIR] back\r\n");
}

/* Never mix seat evidence with pair evidence. */
static int confirm_multi(const mission_vision_t *v, int new_frame)
{
    if (!(v->flags & MV_MULTI)) {
        if (new_frame) step_ctx.multi_frames = 0U;
        return 0;
    }
    chassis_stop();
    step_ctx.evidence = step_ctx.misses = 0U;
    stage.capture.lost = 0;
    if (new_frame && ++step_ctx.multi_frames >= CONFIRM_FRAMES) begin_pair();
    return 1;
}

/* One diagonal shift, short wing push, back off and reacquire.
 * These distances must be calibrated before enabling on hardware. */
static void flank_row(const mission_vision_t *v, int new_frame, uint32_t age)
{
    mission_capture_t *c = &stage.capture;
    int32_t outbound = c->row_heading + c->row_side * 450;
    int32_t mm = chassis_get_odom_mm();
    if (age >= 12000U || mm < -380 || mm > 620 || servo_get_claw_us() != CLAW_OPEN_US) {
        chassis_stop();
        start_search();
        return;
    }
    if (hal_millis() - v->rx_tick_ms >= PUSH_FRAME_MS) {
        chassis_stop();
        return;
    }
    switch (c->row_phase) {
    case 1:
        if (!chassis_turn_to_yaw(outbound)) return;
        break;
    case 2:
        if (mm < c->row_shift) { chassis_drive_heading(45, outbound); return; }
        break;
    case 3:
        if (!chassis_turn_to_yaw(c->row_heading)) return;
        servo_set_gimbal_target(GIMBAL_LOOK_NEAR_US);
        k230_send_cmd(c->row_side < 0 ? "LEFT" : "RIGHT", trip.session);
        c->row_yaw = c->row_heading;
        break;
    case 4:
        /* The last visible bottom edge precedes contact. Finish by encoder. */
        if (new_frame && servo_get_gimbal_us() == GIMBAL_LOOK_NEAR_US &&
            v->flags == MV_WING && v->dy > 75 && v->dx*c->row_side > 0 &&
            (!c->row_seen || magnitude(mm + v->dy + 235 - c->row_stop) < 42)) {
            int error = v->dx - c->row_side*41;
            c->row_stop = mm + v->dy + 235;
            c->row_seen = 1;
            c->row_yaw = c->row_heading - clamp_i32(error*2, -45, 45);
        } else if (new_frame && c->row_stop-mm > 365) {
            c->row_seen = 0;
        }
        if (!c->row_seen) {
            chassis_stop();
            return;
        }
        if (mm < c->row_stop) { chassis_drive_heading(46,c->row_yaw); return; }
        break;
    case 5:
        if (mm > -315) { chassis_drive_heading(-45, c->row_heading); return; }
        break;
    default:
        if (chassis_turn_to_yaw(c->row_heading - c->row_side * (c->row_shift > 110 ? 15 : 35))) start_search();
        return;
    }
    chassis_stop();
    chassis_zero_odom();
    c->row_phase++;
}

/* The edge is measured at a stationary, calibrated pitch. Stop for the
 * view change, and close only on repeated live, centred near measurements. */
static void pickup_approach(const mission_vision_t *v, int fresh, uint32_t age)
{
    mission_capture_t *c = &stage.capture;
    int32_t w, rpm, dx = v->dx, mm = v->dy;
    if (age > 8500U || hal_millis() - v->rx_tick_ms >= PUSH_FRAME_MS) {
        chassis_stop();
        if (age > 8500U) relocate("pick timeout");
        return;
    }
    if (!fresh) return;
    if (c->pick_mode == 2) {
        chassis_stop();
        if (servo_get_gimbal_us() == CLUSTER_SCAN_PITCH_US) {
            k230_send_cmd(trip.rim ? "TIP" : "PAD", trip.session);
            c->pick_mode = 3;
        }
        return;
    }
    if (v->flags != (MV_TARGET | MV_PICK | (c->pick_mode == 3 ? MV_PICK_NEAR : 0))) {
        if (c->pick_mode == 3 && v->flags == (MV_TARGET | MV_PICK))
            k230_send_cmd(trip.rim ? "TIP" : "PAD", trip.session);
        chassis_stop();
        step_ctx.evidence = 0;
        if (++step_ctx.misses >= 3U) relocate("pickup edge lost");
        return;
    }
    step_ctx.misses = 0;
    c->range = mm;
    if (c->pick_mode == 1 && mm < 245 && magnitude(dx)<48) {
        chassis_stop();
        c->pick_x = dx;
        c->pick_y = mm;
        c->pick_mode = 2;
        if (trip.rim) k230_send_cmd("KEEP", trip.session);
        servo_set_gimbal_target(CLUSTER_SCAN_PITCH_US);
        return;
    }
    if (c->pick_mode == 3 && c->pick_y) {
        /* Wheels are stopped during handoff. The 12 degree image clips
         * a close lower edge at about 185 mm, so allow inward motion only. */
        if (magnitude(dx-c->pick_x)>22 || mm-c->pick_y>25 ||
            c->pick_y-mm>(c->pick_y<=186 ? 120:25)) {
            relocate("pickup changed at pitch switch");
            return;
        }
        c->pick_y = 0;
    }
    if (servo_get_claw_us() != CLAW_OPEN_US || (c->pick_mode == 3 &&
        servo_get_gimbal_us() != CLUSTER_SCAN_PITCH_US)) {
        chassis_stop();
        step_ctx.evidence = 0;
        return;
    }
    w = clamp_i32(-95*dx/(mm+72),-40,40);
    if (magnitude(dx)>7 && magnitude(w)<9) w = dx>0 ? -9 : 9;
    /* At the 32 degree lower crop the reported edge bottoms out near
     * 84 mm. Leave more centring margin for a partially visible face. */
    if (c->pick_mode==3 && mm<=93 && magnitude(dx)<=(mm<=85 ? 8 : 11)) {
        chassis_stop();
        if (confirmed(1, fresh)) {
            enter_step(MS_VERIFY_SEAT);
            k230_send_cmd("DEEP", trip.session);
            servo_set_gimbal_target(GIMBAL_DN_MAX_US);
            servo_set_claw_target(CLAW_ESCORT_US);
        }
        return;
    }
    step_ctx.evidence = 0;
    rpm = mm > 280 ? 70 : mm > 160 ? 45 : mm > 114 ? 28 : 16;
    if (magnitude(dx)*5 > mm+55 || mm <= 93) rpm = 0;
    chassis_set_vw(rpm,w);
}

/* Before GUIDE, TARGET|MULTI identifies one measured face. Limit travel even across interruptions. */
void approach(const mission_vision_t *v, int new_frame, uint32_t age)
{
    approach_action_t *action = &stage.capture.approach;
    approach_result_t result;
    if (stage.capture.pick_mode) {
        pickup_approach(v,new_frame,age);
        return;
    }
    if (v->flags & MV_PICK) {
        hold_capture("unexpected pickup mode");
        return;
    }
    if (stage.capture.row_phase) {
        flank_row(v, new_frame, age);
        return;
    }
    result = approach_step(action, v, new_frame, age, g_app.team != TEAM_UNSET);
    if (action->near) trip.low_scan = 1;
    if (action->search_side) trip.search_dir = action->search_side;
    switch (result) {
    case APPROACH_SEATED:
        enter_step(MS_VERIFY_SEAT);
        if (deep_view()) {
            k230_send_cmd("DEEP", trip.session);
            servo_set_gimbal_target(GIMBAL_DN_MAX_US);
        } else servo_set_gimbal_target(GIMBAL_LOOK_NEAR_US);
        servo_set_claw_target(CLAW_ESCORT_US);
        break;
    case APPROACH_PAIR_AT_MOUTH:
        dbg_puts("[PAIR] entry -> check\r\n");
        begin_mouth_check();
        break;
    case APPROACH_PAIR_IN_GUIDE:
        begin_pair();
        break;
    case APPROACH_TIMEOUT:
        if (action->near || at_claw()) retry_capture("guide timeout");
        else relocate("approach limit");
        break;
    case APPROACH_LOCK_EXPIRED: {
        uint32_t pitch = servo_get_gimbal_us();
        if (!trip.dipped && !action->near && pitch >= 2050U && pitch < MOUTH_MIN_PITCH_US) {
            trip.dipped = 1;
            start_low_search();
            dbg_puts("[PAIR] inspect low\r\n");
        } else if (!at_claw() && pitch >= 1980U && ++trip.claw_jams >= 2U) {
            relocate("approach jammed");
        } else retry_capture("lock expired");
        break;
    }
    case APPROACH_TRAVEL_LIMIT:
        retry_capture("outside guide");
        break;
    case APPROACH_PAIR_LIMIT:
        hold_capture("pair entry not confirmed");
        break;
    case APPROACH_PAIR_LOST:
        hold_capture("pair view lost");
        break;
    case APPROACH_RUNNING:
        break;
    }
}

/* Switch to a settled, independent close view before verifying the seat. */
void begin_mouth_check(void)
{
    enter_step(MS_CHECK_MOUTH);
    stage.capture.approach.front_push = 0;
    stage.capture.check_phase = 0;
    servo_set_claw_target(CLAW_OPEN_US);
    servo_set_gimbal_target(GIMBAL_LOOK_NEAR_US);
}

void separate_blocks(const mission_vision_t *v, int new_frame, uint32_t age)
{
    int mm = chassis_get_odom_mm();
    if (age >= SEPARATE_MS || !imu_get_state()->online ||
        mm < -PAIR_BACK_MM - 30 || mm > PAIR_PUSH_MM + 30) {
        recheck_jam("separation limit");
        return;
    }
    if (stage.capture.pair_phase == PAIR_PUSH && mm >= PAIR_PUSH_MM) {
        begin_mouth_check();
        return;
    }
    /* The IMU turn needs 8 consecutive 20 ms ticks to settle. Its link
     * watchdog is mission_is_fresh(); the shorter limit gates translation. */
    if (servo_get_gimbal_us() != GIMBAL_LOOK_NEAR_US ||
        (stage.capture.pair_phase != PAIR_TURN && hal_millis() - v->rx_tick_ms >= PUSH_FRAME_MS)) {
        chassis_stop();
        return;
    }
    if (stage.capture.pair_phase == PAIR_BACK) {
        if (servo_get_claw_us() != CLAW_OPEN_US) { chassis_stop(); return; }
        if (seated(v)) {
            chassis_stop();
            if (confirmed(1, new_frame)) begin_mouth_check();
            return;
        }
        step_ctx.evidence = 0;
        if (mm > -PAIR_BACK_MM) {
            chassis_set_vw(-PAIR_BACK_RPM, 0);
            return;
        }
        chassis_stop();
        g_app.hold_yaw_tdeg = imu_get_yaw_tdeg() +
            (trip.pair_attempts == 1 ? PAIR_OFFSET_TDEG : -PAIR_OFFSET_TDEG);
        stage.capture.pair_phase = PAIR_TURN;
        dbg_puts("[PAIR] turn\r\n");
    } else if (stage.capture.pair_phase == PAIR_TURN) {
        if (!chassis_turn_to_yaw(g_app.hold_yaw_tdeg)) return;
        chassis_zero_odom();
        servo_set_claw_target(mission_claw_us(CLUSTER_CLAW_US));
        stage.capture.pair_phase = PAIR_PUSH;
        dbg_puts("[PAIR] push ready\r\n");
    } else if (servo_get_claw_us() != mission_claw_us(CLUSTER_CLAW_US)) {
        chassis_stop();
    } else if (seated(v)) {
        chassis_stop();
        if (confirmed(1, new_frame)) begin_mouth_check();
    } else {
        step_ctx.evidence = 0;
        if (v->flags & MV_MULTI) chassis_drive_heading(PAIR_PUSH_RPM, g_app.hold_yaw_tdeg);
        else chassis_stop();
    }
}

#define INSPECT_US (deep_view() ? GIMBAL_DN_MAX_US : GIMBAL_LOOK_NEAR_US)
static int inspect_seated(const mission_vision_t *v)
{
    if (!deep_view()) return seated(v);
    return v->flags == (MV_TARGET | MV_SEATED | MV_DEEP) && v->track &&
           servo_get_gimbal_us() == INSPECT_US && servo_get_claw_us() == CLAW_ESCORT_US;
}

void check_seat(const mission_vision_t *v, int new_frame, uint32_t age)
{
    chassis_stop();
    if (age > 3500U) {
        relocate("not single in claw");
        return;
    }
    if (age < 800U || servo_get_claw_us() != CLAW_ESCORT_US ||
        servo_get_gimbal_us() != INSPECT_US || !new_frame) return;
    if (hal_millis() - v->rx_tick_ms >= PUSH_FRAME_MS) {
        step_ctx.evidence = step_ctx.multi_frames = stage.capture.lost = 0;
        return;
    }
    if (confirm_multi(v, new_frame)) return;
    if (v->flags & MV_WAIT) {
        /* Occlusion is not an empty guide. Allow the existing deadline. */
        step_ctx.evidence = stage.capture.lost = 0;
        return;
    }
    if (!(v->flags & MV_TARGET)) {
        if (++stage.capture.lost >= DROP_FRAMES) {
            relocate("not single in claw");
            return;
        }
    } else stage.capture.lost = 0;
    if (!inspect_seated(v)) {
        step_ctx.evidence = 0U;
        return;
    }
    if (confirmed(1, new_frame)) {
        stage.capture.ref_dx = v->dx;
        stage.capture.ref_dy = v->dy;
        stage.capture.ref_pixels = v->pixels;
        stage.capture.probe_weak = 0;
        chassis_zero_odom();
        enter_step(MS_PROBE);
        dbg_puts("[PROBE] ref dx="); dbg_put_i32(stage.capture.ref_dx);
        dbg_puts(" dy="); dbg_put_i32(stage.capture.ref_dy);
        dbg_puts(" px="); dbg_put_i32(stage.capture.ref_pixels);
        dbg_puts("\r\n");
    }
}

/* Use the stationary reference to reject a different or drifting block. */
static int probe_geometry(const mission_vision_t *v)
{
    return v->track == 1 && (v->flags & MV_TARGET) &&
           !(v->flags & (MV_WAIT | MV_MULTI | MV_OPPONENT)) &&
           servo_get_gimbal_us() >= MOUTH_MIN_PITCH_US &&
           servo_get_claw_us() == CLAW_ESCORT_US &&
           (deep_view() ?
            (inspect_seated(v) && magnitude(v->dy - stage.capture.ref_dy) <= 70) :
            (guide_alignment(v, 0) && v->dy > 0)) &&
           v->pixels >= VISION_CLOSE_AREA_PX &&
           magnitude(v->dx - stage.capture.ref_dx) <= 55 &&
           /* A cube starting high in the open mouth can slide onto the push plate
              during the 24 mm probe; still reject upward loss or >70 px jumps
              once already seated low. */
           (v->dy >= stage.capture.ref_dy ? (v->dy <= 155 || v->dy - stage.capture.ref_dy <= 70)
                                 : (stage.capture.ref_dy - v->dy <= 70)) &&
           magnitude(v->pixels - stage.capture.ref_pixels) * 100 <= stage.capture.ref_pixels * 35;
}

void probe(const mission_vision_t *v, int new_frame, uint32_t age)
{
    const chassis_telemetry_t *ch = chassis_get_telemetry();
    /* The small ShopB face reaches the image edge before a 24 mm probe.
     * Keep the same stop-and-recheck requirement with a shorter travel. */
    int compact = stage.capture.ref_pixels >= 12000 && stage.capture.ref_pixels <= 21000 &&
                  stage.capture.ref_dy >= 95 && stage.capture.ref_dy <= 125 &&
                  magnitude(stage.capture.ref_dx) <= 35;
    int moving = chassis_get_odom_mm() < (compact ? 16 : PROBE_MM);
    int strict = inspect_seated(v);
    int i;
    /* Near the lower edge leave room for the braking distance. */
    if (deep_view()) moving = chassis_get_odom_mm() < ((stage.capture.ref_dy > 20 || stage.capture.ref_pixels >= 17500) ? 9 : 16);
    if (age > 2500U) {
        recheck_jam("probe timeout");
        return;
    }
    if (confirm_multi(v, new_frame)) return;

    /* Only bridge one fresh weak frame during uninterrupted motion. */
    if (new_frame) {
        if (strict) stage.capture.probe_weak = 0;
        else if (stage.capture.probe_weak < 2) stage.capture.probe_weak++;
    }
    if (!moving) {
        chassis_stop();
        if (!new_frame) return;
        for (i = 0; i < 4; i++) {
            if (DRIVE_ACTIVE(i) && magnitude(ch->meas_drpm[i]) > 30) {
                step_ctx.evidence = 0;
                return;
            }
        }
    }
    if (!probe_geometry(v) || hal_millis() - v->rx_tick_ms >= PUSH_FRAME_MS ||
        (!strict && !(moving && ch->running && stage.capture.probe_weak == 1))) {
        chassis_stop();
        step_ctx.evidence = 0;
        if (v->flags & MV_TARGET) step_ctx.misses = 0;
        else if (new_frame && ++step_ctx.misses >= DROP_FRAMES && !at_claw())
            retry_capture("probe lost");
        return;
    }
    step_ctx.misses = 0;
    if (moving) {
        step_ctx.evidence = 0;
        chassis_set_vw(CREEP_RPM, 0);
    } else if (confirmed(1, new_frame)) delivery_begin();
}

/* Acquire new evidence only after the close view settles. */
int check_position(uint32_t now)
{
    chassis_stop();
    if (now - g_app.step_start_ms >= CHECK_TIMEOUT_MS) {
        start_low_search();
        return 0;
    }
    if (servo_get_gimbal_us() != GIMBAL_LOOK_NEAR_US || servo_get_claw_us() != CLAW_OPEN_US) {
        stage.capture.check_phase = 0;
        step_ctx.multi_frames = 0U;
        step_ctx.evidence = step_ctx.misses = 0U;
        return 0;
    }
    if (stage.capture.check_phase == 2) return 1;
    if (!stage.capture.check_phase) {
        stage.capture.check_phase = 1;
        stage.capture.approach.view.gaze_ms = now;
    }
    if (now - stage.capture.approach.view.gaze_ms < GUIDE_SETTLE_MS) return 0;
    stage.capture.check_phase = 2;
    renew_session();
    return 0;
}

void check_mouth(const mission_vision_t *v, int new_frame, uint32_t now)
{
    if (!new_frame) return;
    if (now - v->rx_tick_ms >= PUSH_FRAME_MS || (v->flags & MV_OPPONENT)) {
        step_ctx.multi_frames = 0U;
        step_ctx.evidence = step_ctx.misses = 0U;
        return;
    }
    if (confirm_multi(v, new_frame)) return;
    if (confirmed(seated(v), 1)) {
        stage.capture.approach.close_seen = 1;
        trip.last_motion_ms = now;
        enter_step(MS_VERIFY_SEAT);
        if (deep_view()) k230_send_cmd("DEEP", trip.session);
        servo_set_gimbal_target(INSPECT_US);
        servo_set_claw_target(CLAW_ESCORT_US);
    } else if (v->flags || v->track) {
        step_ctx.misses = 0U;
    } else if (++step_ctx.misses >= CONFIRM_FRAMES) {
        start_low_search();
    }
}
