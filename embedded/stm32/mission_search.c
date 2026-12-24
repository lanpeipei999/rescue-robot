/* Target search, cluster handling and relocation. */
#include "mission_internal.h"

static void search_from_pitch(uint32_t pitch_us)
{
    if (g_app.mstep == MS_RELOCATE || g_app.mstep == MS_UNSTICK)
        trip.dipped = trip.pair_attempts = trip.cluster_breaks = trip.local_relooks = 0;
    enter_step(MS_SEARCH_GREEN);
    low_scan_start(&stage.search.scan, pitch_us);
    stage.search.scan.quick_scan = trip.scattered;
    renew_session();
}

void start_low_search(void)
{
    trip.low_scan = 1;
    search_from_pitch(CLUSTER_SCAN_PITCH_US);
}

void start_search(void)
{
    search_from_pitch(trip.low_scan ? CLUSTER_SCAN_PITCH_US : GIMBAL_HOME_US);
}

void begin_recovery(mission_step_t step, const char *reason)
{
    int near = stage_kind == STAGE_CAPTURE && stage.capture.approach.near;
    /* A lost distant rim lock does not justify another 140 mm reverse.
     * Preserve the normal withdrawal for mouth, jam and unstick recovery. */
    int pivot = trip.rim && stage_kind == STAGE_CAPTURE && stage.capture.pick_mode &&
        g_app.mstep == MS_ALIGN_APPROACH && stage.capture.range >= 330 &&
        step_ctx.misses >= 3U && step == MS_RELOCATE;
    trip.guard_escape = 0;
    chassis_stop();
    dbg_puts(step == MS_UNSTICK ? "[UNSTICK] " : "[RELOCATE] ");
    dbg_puts(reason);
    dbg_puts(" from ");
    dbg_puts(mission_step_name());
    dbg_puts("\r\n");
    dbg_snapshot();
    trip.low_scan = 1;
    enter_step(step);
    trip.claw_jams = 0U;
    if (near) k230_send_cmd("LOOK", trip.session);
    servo_set_claw_target(CLAW_OPEN_US);
    servo_set_gimbal_target(trip.scattered ? GIMBAL_HOME_US : CLUSTER_SCAN_PITCH_US);
    chassis_zero_odom();
    stage.recover.phase = pivot ? PIVOT_AWAY : BACK_UP;
    stage.recover.phase_ms = hal_millis();
    if (trip.link_paused) trip.link_lost_ms = stage.recover.phase_ms;
    trip.retries = 0U;
}

void recover(int opponent)
{
    uint32_t now = hal_millis();
    uint32_t age = now - stage.recover.phase_ms;
    int unstick = g_app.mstep == MS_UNSTICK;
    if (stage.recover.phase == BACK_UP) {
        if (servo_get_claw_us() != CLAW_OPEN_US) {
            chassis_stop();
            stage.recover.phase_ms = now;
            return;
        }
        /* Do not reverse towards the far bay after repeated relocations.
         * Leave room for the pivot as well as encoder and heading error. */
        if (trip.scattered && !trip.nav_lost && BAY_LAUNCH_Y_MM < 0 &&
            trip.y_q10/1024 - BAY_LAUNCH_Y_MM > 1680 &&
            nav_sine(imu_get_yaw_tdeg()/10+90) < 0) {
            hold_capture("far bay behind recovery");
            return;
        }
        if (chassis_get_odom_mm() > -140 && age < 900U) {
            chassis_set_vw(-35, 0);
            return;
        }
        stage.recover.phase = PIVOT_AWAY;
        stage.recover.phase_ms = now;
        age = 0U;
    }
    if (stage.recover.phase == PIVOT_AWAY) {
        if (opponent && age >= 2200U) {
            hold_capture("recovery view still blocked");
            return;
        }
        if (age < (unstick ? 500U : 700U) || opponent) {
            chassis_set_vw(0, PIVOT_MAX_RPM);
            return;
        }
        if (trip.scattered) {
            trip.low_scan = 0;
            start_search();
            return;
        }
        if (unstick) {
            start_low_search();
            return;
        }
        chassis_zero_odom();
        stage.recover.phase = ADVANCE;
        stage.recover.phase_ms = now;
        age = 0U;
    }
    if (opponent) relocate("opponent ahead");
    else if (chassis_get_odom_mm() >= 240 || age >= 1200U) start_low_search();
    else chassis_set_vw(VISION_APPROACH_RPM, 0);
}

static void local_relook(void)
{
    if (++trip.local_relooks > 2) {
        relocate("local search exhausted");
        return;
    }
    start_low_search();
    dbg_puts("[LOCAL] reacquire\r\n");
}

void retry_capture(const char *reason)
{
    if (g_app.team == TEAM_UNSET && g_app.mstep == MS_ESCORT_PUSH &&
        chassis_get_odom_mm() > 0) {
        hold_capture("DIRECT escort lost after forward travel");
        return;
    }
    /* Require fresh vision before abandoning a close lock. */
    if (at_claw()) {
        recheck_jam(reason);
        return;
    }
    if (trip.cluster_breaks && g_app.mstep == MS_ALIGN_APPROACH) {
        if (g_app.team == TEAM_UNSET && trip.nudged) local_relook();
        else relocate("lost target after cluster");
        return;
    }
    trip.retries++;
    if (trip.retries > MAX_RETRIES) {
        relocate("retry limit");
        return;
    }
    chassis_stop();
    dbg_puts("[RETRY] ");
    dbg_put_i32((int32_t)trip.retries);
    dbg_puts(" ");
    dbg_puts(reason);
    dbg_puts(" from ");
    dbg_puts(mission_step_name());
    dbg_puts("\r\n");
    dbg_snapshot();
    enter_step(MS_RETRY_BACKOFF);
    trip.last_motion_ms = hal_millis();
    servo_set_claw_target(CLAW_OPEN_US);
    chassis_zero_odom();
}

void recheck(const char *why)
{
    mission_vision_t snapshot = *k230_get_mission();
    const mission_vision_t *v = &snapshot;
    chassis_stop();
    dbg_puts("[RECHECK] ");
    dbg_puts(why);
    dbg_puts(" from ");
    dbg_puts(mission_step_name());
    dbg_puts(" ev="); dbg_put_i32((int32_t)step_ctx.evidence);
    dbg_puts(" fage="); dbg_put_i32((int32_t)(hal_millis() - v->rx_tick_ms));
    dbg_puts(" seq="); dbg_put_i32(v->seq);
    dbg_puts("\r\n");
    dbg_snapshot();
    enter_step(MS_HOLD);
    step_ctx.hold_recheck = 1;
    trip.link_paused = 0;
    trip.count = v->ok_cnt;
    trip.seq = v->seq;
}

void recheck_jam(const char *reason)
{
    int separated = stage_kind == STAGE_CAPTURE && stage.capture.separated;
    trip.claw_jams++;
    recheck(reason);
    step_ctx.hold_after_pair = separated;
    step_ctx.change_view = separated || trip.cluster_breaks || trip.claw_jams >= 2U;
    if (step_ctx.change_view) servo_set_claw_target(CLAW_OPEN_US);
}

void recheck_step(const mission_vision_t *v, int new_frame, uint32_t now, uint32_t age)
{
    chassis_stop();
    if (!new_frame) return;
    if (step_ctx.change_view) {
        if (confirmed(age >= 500U && servo_get_claw_us() == CLAW_OPEN_US &&
                      now - v->rx_tick_ms < PUSH_FRAME_MS, new_frame)) {
            if (step_ctx.hold_after_pair && seated(v) && !(v->flags & MV_OPPONENT)) {
                begin_mouth_check();
            } else {
                relocate(step_ctx.hold_after_pair ? "pair not separated" : "claw jammed");
            }
        }
    } else if (confirmed(age >= ((v->flags & MV_WAIT) ? 2000U : 500U) &&
                         now - v->rx_tick_ms < PUSH_FRAME_MS, new_frame)) {
        retry_capture("fresh vision after pause");
    }
}

void retry_backoff(uint32_t age)
{
    if (age > 5000U) relocate("retry backoff timeout");
    else if (age < 500U || servo_get_claw_us() != CLAW_OPEN_US) chassis_stop();
    else if (trip.guard_escape && trip.scattered && trip.guard_retries >= 2) {
        /* A second blocked close needs a different bearing and stand-off. */
        if (chassis_get_odom_mm() > -210) chassis_set_vw(-42, 0);
        else if (chassis_turn_to_yaw(g_app.hold_yaw_tdeg + 220 * trip.search_dir)) {
            trip.guard_escape = 0;
            trip.low_scan = 0;
            start_search();
        }
    }
    else if (trip.guard_escape && chassis_get_odom_mm() <= -100) {
        if (chassis_turn_to_yaw(g_app.hold_yaw_tdeg)) {
            trip.guard_escape = 0;
            trip.low_scan = 0;
            start_search();
        }
    }
    else if (chassis_get_odom_mm() <= -RETRY_BACKOFF_MM) search_from_pitch(trip.low_scan ? CLUSTER_SCAN_PITCH_US : LOOK_MID_US);
    else chassis_set_vw(-CREEP_RPM, 0);
}

void gimbal_track_dy_on_new_frame(int32_t dy, uint32_t count)
{
    follow_gimbal(dy, count, &g_app.last_gimbal_ok_cnt,
                  g_app.mode == MODE_AUTO_MISSION ? GIMBAL_LOOK_NEAR_US : GIMBAL_DN_MAX_US);
}

static void remember_search_side(int32_t dx)
{
    if (dx > VISION_DX_DEADBAND_PX) trip.search_dir = -1;
    else if (dx < -VISION_DX_DEADBAND_PX) trip.search_dir = 1;
}

static int inspect_rim(const mission_vision_t *v)
{
    int range_mm;
    if (trip.cuts < 5 || !deep_view() || !(v->flags & MV_SCATTER)) return 0;
    range_mm = 2 * magnitude(v->dy);
    if (range_mm >= 400) return 1;
    if (trip.cut_retreats >= 2) return trip.same_sector % 3 != 1;
    if (trip.cut_retreats && range_mm >= 300) return 1;
    return !trip.nav_lost && BAY_LAUNCH_Y_MM < 0 &&
        trip.y_q10/1024 - BAY_LAUNCH_Y_MM > 1500 &&
        nav_sine(imu_get_yaw_tdeg()/10+90) < 0;
}

void search_green(const mission_vision_t *v, int new_frame, uint32_t age)
{
    switch (low_scan_step(&stage.search.scan, v, new_frame, age, trip.search_dir, !trip.dipped)) {
    case SCAN_TIMEOUT:
        relocate("search limit");
        break;
    case SCAN_TARGET:
        if (v->flags & MV_PICK) {
            if (!stage.search.mix_requested || !trip.scattered || !deep_view() ||
                ((v->flags & MV_PICK_NEAR) ? CLUSTER_SCAN_PITCH_US : GIMBAL_HOME_US) != servo_get_gimbal_us()) {
                hold_capture("unexpected ground target");
                return;
            }
            remember_search_side(v->dx);
            enter_step(MS_ALIGN_APPROACH);
            approach_start(&stage.capture.approach);
            stage.capture.pick_mode = servo_get_gimbal_us()==GIMBAL_HOME_US ? 1 : 3;
            return;
        }
        if (stage.search.mix_requested) k230_send_cmd("TRACK", trip.session);
        remember_search_side(v->dx);
        enter_step(MS_ALIGN_APPROACH);
        approach_start(&stage.capture.approach);
        if ((v->flags & MV_ROW_END) && trip.row_attempts < 3 && g_app.team != TEAM_UNSET &&
            servo_get_gimbal_us() == GIMBAL_HOME_US && imu_get_state()->online) {
            trip.row_attempts++;
            trip.row_tried = 1;
            stage.capture.row_phase = 1;
            stage.capture.row_side = v->dx > 0 ? -1 : 1;
            stage.capture.row_heading = imu_get_yaw_tdeg();
            /* dx at 12 deg corresponds to about 0.83 mm/px here.
             * 45 degree diagonal to place the short wing against the end. */
            stage.capture.row_shift = (magnitude(v->dx) * 83 / 100 + 47) * 141 / 100;
            chassis_zero_odom();
        }
        break;
    case SCAN_CLUSTER:
        if ((v->flags & MV_SCATTER) && (!stage.search.mix_requested ||
            servo_get_gimbal_us() != GIMBAL_HOME_US || !imu_get_state()->online ||
            g_app.team == TEAM_UNSET)) {
            hold_capture("unexpected scatter");
            break;
        }
        /* A local recovery must not reset the scatter budget. A repeated
         * bearing at the same position needs a new view, not another run-up. */
        if (trip.scattered && (trip.cuts >= 5 ||
            (!trip.nav_lost && trip.cuts && magnitude(trip.x_q10/1024-trip.last_cut_x)<130 &&
             magnitude(trip.y_q10/1024-trip.last_cut_y)<130 &&
             magnitude(imu_heading_error_tdeg(trip.last_cut_yaw))<180))) {
            trip.same_sector++;
            trip.search_dir = trip.last_cut_sign ? trip.last_cut_sign : (v->dx > 0 ? -1 : 1);
            stage.search.scan.cluster_frames = 0;
            /* Keep the low look between short changes of bearing. Once
             * the pile recedes, inspect its ends from here instead. */
            if (inspect_rim(v)) {
                trip.rim = 1;
                k230_send_cmd("RIM", trip.session);
            } else if (trip.cuts >= 5 && trip.same_sector % 3 == 1) {
                start_low_search();
            } else {
                if (trip.cuts >= 5) trip.cut_retreats++;
                relocate("repeated cut");
            }
            return;
        }
        /* Heading and image centre approximate the last push corridor. */
        if (g_app.team != TEAM_UNSET && trip.nudged && !(v->flags & MV_SCATTER) && magnitude(v->dx) <= 70 &&
            (!imu_get_state()->online ||
             magnitude(imu_heading_error_tdeg(trip.nudge_yaw_tdeg)) <= 150)) {
            relocate("cluster still ahead");
        } else if (trip.cluster_breaks >= MAX_CLUSTER_BREAKS) {
            relocate("cluster limit");
        } else {
            trip.cluster_breaks++;
            stage.search.cluster_phase = CLUSTER_TRACK;
            if (v->flags & MV_SCATTER) {
                trip.scattered = 1;
                stage.search.cluster_phase = CUT_AIM;
                stage.search.cut_far = magnitude(v->dy) > 225 &&
                                       magnitude(v->dx) > 220;
            }
            stage.search.cluster_phase_ms = hal_millis();
            stage.search.cluster_lost = 0;
            servo_set_claw_target(mission_claw_us(CLUSTER_CLAW_US));
            enter_step(MS_BREAK_CLUSTER);
            dbg_puts("[CLUSTER] break\r\n");
        }
        break;
    case SCAN_DIPPED:
        trip.dipped = 1;
        renew_session();
        break;
    case SCAN_PITCH_CHANGED:
        if (stage.search.mix_requested) {
            k230_send_cmd("TRACK", trip.session);
            stage.search.mix_requested = 0;
        }
        trip.low_scan = 1;
        break;
    case SCAN_RUNNING:
        break;
    }
}

static void start_nudge(uint32_t now)
{
    chassis_stop();
    chassis_zero_odom();
    trip.nudged = trip.low_scan = 1;
    stage.search.cluster_phase = CLUSTER_PUSH;
    stage.search.cluster_phase_ms = now;
    trip.nudge_yaw_tdeg = imu_get_yaw_tdeg();
}

static void cut_phase(int phase, uint32_t now)
{
    chassis_stop();
    chassis_zero_odom();
    stage.search.cluster_phase = phase;
    stage.search.cluster_phase_ms = now;
}

static void cut_cluster(const mission_vision_t *v, int fresh, uint32_t now, uint32_t age)
{
    int32_t heading = trip.nudge_yaw_tdeg, aim;
    if (!imu_get_state()->online || servo_get_claw_us() != CLAW_OPEN_US ||
        now - v->rx_tick_ms >= PUSH_FRAME_MS || age > 3200U) {
        hold_capture("scatter guard");
        return;
    }
    if (deep_view() && (stage.search.cluster_phase == CUT_PUSH ||
                        stage.search.cluster_phase == CUT_SWEEP) &&
        !(v->flags & MV_HAZARD) && (!stage.search.cut_near || v->flags != MV_CUT_CLEAR)) {
        chassis_stop();
        if (stage.search.cut_near == 2 || age > 1500U) {
            cut_phase(CUT_BACK, now);
        } else if (fresh && servo_get_gimbal_us() == CLUSTER_SCAN_PITCH_US) {
            stage.search.cut_near = 1;
            k230_send_cmd("CUT", trip.session);
        }
        return;
    }
    /* A cut may not keep pushing the pile into the opposite half.
     * Only use the launch envelope when a field reference is configured. */
    if (((v->flags & MV_HAZARD) ||
         (!trip.nav_lost && BAY_LAUNCH_Y_MM < 0 &&
          trip.y_q10/1024 > 1740 + BAY_LAUNCH_Y_MM &&
          nav_sine(imu_get_yaw_tdeg()/10+90) > 0)) &&
        (stage.search.cluster_phase == CUT_PUSH || stage.search.cluster_phase == CUT_SWEEP)) {
        if ((v->flags & MV_HAZARD) && stage.search.cluster_phase == CUT_PUSH)
            trip.cut_vetoes++;
        trip.nudge_yaw_tdeg = imu_get_yaw_tdeg();
        cut_phase(CUT_BACK, now);
        return;
    }
    switch (stage.search.cluster_phase) {
    case CUT_AIM:
        if (age > 2200U) { relocate("unstable cut target"); return; }
        if (!fresh) return;
        if (!(v->flags & MV_SCATTER)) { start_search(); return; }
        /* If every stroke was vetoed, try the other sight lines.
         * At the far image edge, centre first to avoid losing the target.
         * CUT still vetoes blue. */
        aim = v->dx;
        if (trip.cut_vetoes >= 2 && trip.cut_vetoes == trip.cuts && deep_view() &&
            !stage.search.cut_far)
            aim += (v->dy > 0 ? 1 : -1) * (trip.cuts == 2 ? 85 : -55);
        if (magnitude(aim) > 20) {
            chassis_set_vw(0, aim > 0 ? -22 : 22);
            return;
        }
        trip.last_cut_x = trip.x_q10/1024;
        trip.last_cut_y = trip.y_q10/1024;
        trip.last_cut_yaw = imu_get_yaw_tdeg();
        trip.cuts++;
        stage.search.cut_sign = v->dy > 0 ? 1 : -1;
        trip.last_cut_sign = stage.search.cut_sign;
        trip.nudge_yaw_tdeg = imu_get_yaw_tdeg();
        trip.nudged = 1;
        /* Close the visible range before the 210 mm spreading stroke. */
        stage.search.cut_mm = magnitude(v->dy) * 2 + 210;
        if (deep_view()) servo_set_gimbal_target(CLUSTER_SCAN_PITCH_US);
        cut_phase(CUT_PUSH, now);
        break;
    case CUT_PUSH:
        if (stage.search.cut_near == 1) {
            stage.search.cut_near = 2;
            stage.search.cluster_phase_ms = now;
            age = 0;
        }
        if (age >= 3100U || chassis_get_odom_mm() >= stage.search.cut_mm) cut_phase(CUT_SWEEP, now);
        else chassis_drive_heading(90, heading);
        break;
    case CUT_SWEEP:
        trip.cut_vetoes = 0;
        heading += stage.search.cut_sign * 460;
        if (age >= 900U || stage.search.cut_sign * imu_heading_error_tdeg(heading) < 25) {
            trip.nudge_yaw_tdeg = imu_get_yaw_tdeg();
            cut_phase(CUT_BACK, now);
        } else chassis_set_vw(10, imu_heading_error_tdeg(heading)>0 ? 52 : -52);
        break;
    case CUT_BACK:
        if (deep_view()) servo_set_gimbal_target(GIMBAL_HOME_US);
        if (chassis_get_odom_mm() <= (deep_view() ? -300 : -270)) cut_phase(CUT_SETTLE, now);
        else chassis_drive_heading(-80, heading);
        break;
    case CUT_SETTLE:
        if (age >= 220U) { trip.low_scan = 0; start_search(); }
        break;
    default: hold_capture("scatter phase"); break;
    }
}

void break_cluster(const mission_vision_t *v, int new_frame)
{
    uint32_t now = hal_millis();
    uint32_t phase_age = now - stage.search.cluster_phase_ms;
    uint32_t pitch;
    if (stage.search.cluster_phase >= CUT_AIM) {
        cut_cluster(v, new_frame, now, phase_age);
        return;
    }
    if (stage.search.cluster_phase == CLUSTER_TRACK) {
        if (phase_age >= CLUSTER_APPROACH_MS) {
            if (g_app.team == TEAM_UNSET && trip.nudged) local_relook();
            else relocate("cluster timeout");
            return;
        }
        if (servo_get_claw_us() != mission_claw_us(CLUSTER_CLAW_US)) { chassis_stop(); return; }
        if (!new_frame) return;
        pitch = servo_get_gimbal_us();
        if ((v->flags & (MV_TARGET | MV_MULTI)) == MV_TARGET) {
            chassis_stop();
            stage.search.cluster_lost = 0;
            if (confirmed(1, new_frame)) {
                dbg_puts("[CLUSTER] single found\r\n");
                if (trip.low_scan) start_low_search();
                else search_from_pitch(pitch >= LOOK_MID_US ? LOOK_MID_US : GIMBAL_HOME_US);
            }
            return;
        }
        step_ctx.evidence = 0;

        if (v->flags & MV_CLUSTER) {
            stage.search.cluster_lost = 0;
            gimbal_track_dy_on_new_frame(v->dy, v->ok_cnt);
            if (((pitch >= CLUSTER_NEAR_PITCH_US && v->dy >= 20) ||
                 (pitch >= CLUSTER_FALLBACK_PITCH_US && v->pixels >= CLUSTER_FALLBACK_PX && v->dy >= 60)) &&
                magnitude(v->dx) <= 45) {
                start_nudge(now);
                return;
            }
            if (magnitude(v->dx) > 70) chassis_set_vw(0, pivot(v->dx));
            else if (v->dy > 65 && pitch < GIMBAL_LOOK_NEAR_US)
                chassis_set_vw(0, magnitude(v->dx) > 45 ? pivot(v->dx) : 0);
            else if (pitch >= 1980U) chassis_set_vw(CREEP_RPM, vision_dx_to_turn_rpm(v->dx));
            else if (pitch >= 1880U) chassis_set_vw(VISION_ESCORT_RPM, vision_dx_to_turn_rpm(v->dx));
            else chassis_set_vw(VISION_APPROACH_RPM, vision_dx_to_turn_rpm(v->dx));
            return;
        }
        chassis_stop();
        if (!stage.search.cluster_lost) { stage.search.cluster_lost = 1; stage.search.cluster_lost_ms = now; }
        if (now - stage.search.cluster_lost_ms >= CLUSTER_LOST_MS) {
            if (g_app.team == TEAM_UNSET && trip.nudged) local_relook();
            else relocate("cluster lost");
            return;
        }
    } else if (stage.search.cluster_phase == CLUSTER_PUSH) {
        const push_action_t push = {CLUSTER_NUDGE_RPM, trip.nudge_yaw_tdeg,
                                    CLUSTER_NUDGE_MM, INT32_MIN};
        if (phase_age >= CLUSTER_NUDGE_MS || push_step(&push, 1) == PUSH_REACHED)
            start_low_search();
    }
}

#if ENABLE_TILT_GUARD
enum { BAD_SAMPLE, LEVEL, SLOPE, CLIMB, EXTREME };

static int inclination(const imu_state_t *m)
{
    int x = m->ax / 32, y = m->ay / 32, z = m->az / 32;
    int a = m->level[0] / 32, b = m->level[1] / 32, c = m->level[2] / 32;
    int n = x*x + y*y + z*z, ref = a*a + b*b + c*c;
    int dot = x*a + y*b + z*c;
    int64_t scale = (int64_t)n * ref;
    int64_t score = (int64_t)dot * dot * 10000;
    if (!m->online || !m->sample_valid || ref < 460*460 || ref > 564*564 ||
        n < 410*410 || n > 614*614) return BAD_SAMPLE;
    if (dot <= 0 || score <= 7500 * scale) return EXTREME; /* >=30 deg */
    if (score <= 9494 * scale) return CLIMB; /* cos^2(13 deg) */
    return score >= 9806 * scale ? LEVEL : SLOPE; /* <=8 deg */
}

int guard_delivery(uint32_t now)
{
    mission_step_t s = g_app.mstep;
    int tilt;
    if (s != MS_ALIGN_DELIVERY && s != MS_FIND_ZONE && s != MS_ESCORT_PUSH &&
        s != MS_TILT_ESCAPE) return 0;
    tilt = inclination(imu_get_state());
    if (tilt == EXTREME) {
        hold_capture("extreme inclination");
        return 1;
    }
    if (tilt == BAD_SAMPLE) {
        chassis_stop();
        step_ctx.tilt_ticks = 0;
        if (s == MS_TILT_ESCAPE) stage.recover.level_ticks = 0;
        if (++step_ctx.invalid_ticks >= 5) hold_capture("IMU unavailable");
        return 1;
    }
    step_ctx.invalid_ticks = 0;
    if (s != MS_TILT_ESCAPE) {
        if (tilt != CLIMB) {
            step_ctx.tilt_ticks = 0;
            return 0;
        }
        chassis_stop();
        if (++step_ctx.tilt_ticks >= 5) {
            enter_step(MS_TILT_ESCAPE);
            servo_set_claw_target(CLAW_OPEN_US);
            servo_set_gimbal_target(GIMBAL_HOME_US);
            chassis_zero_odom();
            stage.recover.phase = BACK_UP;
            stage.recover.level_ticks = 0;
            trip.link_paused = 0;
            dbg_puts("[TILT] release and retreat\r\n");
        }
        return 1;
    }
    if (now - g_app.step_start_ms >= 5000U) {
        hold_capture("tilt escape timeout");
        return 1;
    }
    if (!camera_ready(now)) {
        stage.recover.level_ticks = 0;
        return 1;
    }
    if (stage.recover.phase == BACK_UP) {
        if (servo_get_claw_us() != CLAW_OPEN_US || now - g_app.step_start_ms < 400U) {
            chassis_stop();
        } else if (chassis_get_odom_mm() > -100) {
            chassis_set_vw(-CREEP_RPM, 0);
        } else {
            chassis_stop();
            if (tilt != LEVEL) stage.recover.level_ticks = 0;
            else if (++stage.recover.level_ticks >= 5) {
                stage.recover.phase = PIVOT_AWAY;
                stage.recover.phase_ms = now;
            }
        }
    } else if (tilt != LEVEL) {
        hold_capture("tilt during pivot");
    } else if (now - stage.recover.phase_ms < 600U) {
        chassis_set_vw(0, PIVOT_MAX_RPM);
    } else {
        start_low_search();
    }
    return 1;
}
#endif
