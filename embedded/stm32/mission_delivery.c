/* Direct and team bay delivery, release and confirmation. */
#include "mission_internal.h"

void finish_mission(void)
{
    enter_step(MS_DONE);
    servo_set_claw_target(CLAW_OPEN_US);
    servo_set_gimbal_target(GIMBAL_HOME_US);
    k230_begin_mission(0);
    k230_send_cmd("STOP", trip.session);
}

int relock_guide(const mission_vision_t *v, uint32_t now, uint32_t paused)
{
    int finding_seat = g_app.mstep == MS_VERIFY_SEAT || g_app.mstep == MS_PROBE;
    if (paused > RELOCK_MS) {
        trip.link_paused = 0;
        if (g_app.mstep == MS_VERIFY_SEAT) relocate("not single in claw");
        else retry_capture("guide relock timeout");
        return 0;
    }
    if (trip.link_paused == 2 && v->seq != trip.seq &&
        (seated(v) || (finding_seat && (v->flags & MV_MULTI)))) return 1;
    if (trip.link_paused == 1 || now - mission_view()->gaze_ms >= 400U) {
        k230_send_cmd(finding_seat && deep_view() ? "DEEP" : "GUIDE", trip.session);
        trip.seq = v->seq;
        mission_view()->gaze_ms = now;
        trip.link_paused = 2;
    }
    return 0;
}

void set_gaze(uint32_t pitch)
{
    chassis_stop();
    mission_view()->gaze_us = pitch;
    mission_view()->gaze_settling = 1;
    step_ctx.evidence = step_ctx.misses = 0U;
    if (pitch != GIMBAL_LOOK_NEAR_US) k230_send_cmd("LOOK", trip.session);
    servo_set_gimbal_target(pitch);
}

/* Allow a bounded SEATED flicker only while already escorting a DIRECT block. */
void delivery_begin(void)
{
    enter_step(g_app.team == TEAM_UNSET ? MS_ALIGN_DELIVERY : MS_FIND_ZONE);
    stage.delivery.delivery_start_ms = hal_millis();
    stage.delivery.scan_start_yaw = imu_get_yaw_tdeg();
    trip.search_warnings = 0;
    if (trip.scattered && !trip.nav_lost && BAY_LAUNCH_Y_MM && ZONE_FIRST_RPM > 0) {
        stage.delivery.homing = 1;
        stage.delivery.withdraw = trip.row_tried != 1;
        stage.delivery.return_yaw_tdeg = imu_get_yaw_tdeg();
        chassis_zero_odom();
    }
    if (trip.row_tried == 1) {
        chassis_zero_odom();
        stage.delivery.return_yaw_tdeg = imu_get_yaw_tdeg();
    }
    if (g_app.team != TEAM_UNSET) set_gaze(stage.delivery.homing ? GIMBAL_HOME_US : GIMBAL_LOOK_FAR_US);
}

static int stable_escort_target(const mission_vision_t *v)
{
    int32_t mm = chassis_get_odom_mm();
    uint32_t now = hal_millis();
    return stage.delivery.escort_samples >= CONFIRM_FRAMES &&
           v->flags == MV_TARGET && v->track == 1 &&
           servo_get_gimbal_us() >= MOUTH_MIN_PITCH_US &&
           servo_get_claw_us() == CLAW_ESCORT_US &&
           now - v->rx_tick_ms < PUSH_FRAME_MS && now - stage.delivery.seat_ms <= 1200U &&
           mm < MISSION_PUSH_DIST_MM && mm >= stage.delivery.seat_mm && mm - stage.delivery.seat_mm <= 180 &&
           magnitude(v->dx) <= 32 && magnitude(v->dx - stage.delivery.ref_dx) <= 20 &&
           v->dy > 0 && magnitude(v->dy - stage.delivery.ref_dy) <= 20 &&
           v->pixels >= VISION_CLOSE_AREA_PX &&
           magnitude(v->pixels - stage.delivery.ref_pixels) * 5 <= stage.delivery.ref_pixels;
}

int delivery_ready(const mission_vision_t *v, int new_frame)
{
    int direct = g_app.team == TEAM_UNSET && g_app.mstep == MS_ESCORT_PUSH;
    uint32_t drop_limit = g_app.mstep == MS_FIND_ZONE ? 12U : (uint32_t)DROP_FRAMES;
    int side_seat = g_app.mstep == MS_FIND_ZONE && g_app.team != TEAM_UNSET &&
        servo_get_claw_us() == CLAW_ESCORT_US && servo_get_gimbal_us() == GIMBAL_LOOK_NEAR_US &&
        v->track == 1 && v->flags == (MV_TARGET | MV_SEATED) &&
        ((magnitude(v->dx) >= 145 && magnitude(v->dx) <= 205 && v->dy >= 100 &&
          v->pixels >= 21000 && v->pixels <= 51000) ||
         (trip.scattered && magnitude(v->dx) < 145 && v->dy >= 100 && v->dy <= 155 &&
          v->pixels >= 26000 && v->pixels <= 43000) ||
         (trip.scattered && stage.delivery.reseat == 2 && magnitude(v->dx) <= 105 &&
          v->dy >= 45 && v->dy <= 120 && v->pixels >= 18500 && v->pixels <= 36000));
    if (g_app.mstep == MS_FIND_ZONE && new_frame && (side_seat || seated(v))) {
        if (step_ctx.evidence && magnitude(v->dx - stage.delivery.ref_dx) > 48) {
            step_ctx.evidence = 0U;
            if (++step_ctx.misses >= drop_limit) hold_capture("guard target unstable");
            return 0;
        }
        stage.delivery.ref_dx = v->dx;
    }
    if (!seated(v) && !side_seat) {
        if (direct && stable_escort_target(v)) return 1;
        stage.delivery.escort_samples = 0;
        chassis_stop();
        step_ctx.evidence = 0U;
        if (new_frame && ++step_ctx.misses >= drop_limit) {
            /* After a turn the block can be under the lens. Keep the guard
             * down instead of backing up and reacquiring it indefinitely. */
            if (g_app.mstep == MS_FIND_ZONE) hold_capture("guard contents uncertain");
            else retry_capture("block left guide");
        }
        return 0;
    }
    if (direct && new_frame) {
        if (stage.delivery.escort_samples < CONFIRM_FRAMES) stage.delivery.escort_samples++;
        stage.delivery.ref_dx = v->dx;
        stage.delivery.ref_dy = v->dy;
        stage.delivery.ref_pixels = v->pixels;
        stage.delivery.seat_ms = v->rx_tick_ms;
        stage.delivery.seat_mm = chassis_get_odom_mm();
    }
    if (g_app.mstep != MS_FIND_ZONE) step_ctx.misses = 0U;
    return 1;
}

static void align_delivery(void)
{
    int32_t error = imu_heading_error_tdeg(stage.delivery.delivery_yaw_tdeg);
    int32_t speed;
    if (magnitude(error) <= 25) {
        chassis_stop();
        if (++step_ctx.evidence >= 4U) {
            chassis_zero_odom();
            enter_step(MS_ESCORT_PUSH);
        }
    } else {
        step_ctx.evidence = 0U;
        speed = clamp_i32(magnitude(error) * TURN_KP_Q100 / 100, 18, 24);
        chassis_set_vw(12, error < 0 ? -speed : speed);
    }
}

static void begin_release(const mission_vision_t *v)
{
    stage.delivery.ref_pixels = v->pixels;
    stage.delivery.ref_dy = v->dy;
    enter_step(MS_RELEASE_BACKOFF);
    servo_set_claw_target(CLAW_OPEN_US);
    chassis_zero_odom();
}

/* Switch views at rest before requesting a measurement. */
static void begin_bay_view(uint32_t pitch)
{
    chassis_stop();
    mission_view()->gaze_us = pitch;
    mission_view()->gaze_settling = 1;
    step_ctx.evidence = step_ctx.misses = 0U;
    servo_set_gimbal_target(pitch);
}

static int bay_view_ready(const mission_vision_t *v, mission_vision_view_t expected,
                          const char *command, uint32_t now)
{
    mission_delivery_t *bay = &stage.delivery;
    if (servo_get_gimbal_us() != bay->view.gaze_us) {
        chassis_stop();
        bay->view.gaze_settling = 1;
        return 0;
    }
    if (bay->view.gaze_settling) {
        chassis_stop();
        if (bay->view.gaze_settling == 1) {
            bay->bay_view_ms = now;
            bay->view.gaze_settling = 2;
        }
        if (now - bay->bay_view_ms < GUIDE_SETTLE_MS) return 0;
        k230_send_cmd(command, trip.session);
        bay->bay_view_ms = now;
        bay->bay_view_cnt = v->ok_cnt;
        bay->view.gaze_settling = 0;
        return 0;
    }
    if (v->view == expected && v->ok_cnt > bay->bay_view_cnt &&
        now - v->rx_tick_ms < PUSH_FRAME_MS) return 1;
    chassis_stop();
    step_ctx.evidence = 0;
    if (now - bay->bay_view_ms >= 400U) {
        k230_send_cmd(command, trip.session);
        bay->bay_view_ms = now;
        bay->bay_view_cnt = v->ok_cnt;
    }
    return 0;
}

static int bay_motion_ok(const mission_vision_t *v)
{
    /* During the bounded crossing/backoff the bay edge can leave the frame.
     * ZONE view still reports obstacle and opponent warnings. */
    if (v->view != MV_VIEW_ZONE) {
        hold_capture("bay camera view lost");
        return 0;
    }
    if (!imu_get_state()->online ||
        magnitude(imu_heading_error_tdeg(stage.delivery.delivery_yaw_tdeg)) > BAY_MAX_YAW_ERROR_TDEG) {
        hold_capture("bay heading lost");
        return 0;
    }
    if (hal_millis() - v->rx_tick_ms >= PUSH_FRAME_MS) {
        chassis_stop();
        return 0;
    }
    return 1;
}

static void scan_turn(int rpm, uint32_t now)
{
    mission_delivery_t *d = &stage.delivery;
    int32_t yaw = imu_get_yaw_tdeg();
    int sign = rpm < 0 ? -1 : 1;
    if (!trip.scattered) { chassis_set_vw(0,rpm); return; }
    if (d->turn_active != sign || magnitude(yaw-d->turn_origin) >= 30) {
        d->turn_active = sign;
        d->turn_origin = yaw;
        d->turn_since = now;
    } else if (now-d->turn_since >= 600U) {
        chassis_stop();
        if (++d->unsticks > 2) { hold_capture("bay turn blocked"); return; }
        d->escape = 1;
        d->turn_active = 0;
        d->phase_ms = now;
        chassis_zero_odom();
        return;
    }
    chassis_set_vw(0,sign*30);
}

/* Maximise the dot product with the return vector. The table and all
 * products fit signed 32 bits for the bounded match displacement. */
static int coarse_return(const mission_vision_t *v, uint32_t now)
{
    mission_delivery_t *d = &stage.delivery;
    int32_t x = BAY_LAUNCH_X_MM - trip.x_q10/1024;
    int32_t y = BAY_LAUNCH_Y_MM - trip.y_q10/1024;
    int32_t r2 = x*x+y*y;
    int32_t best = INT32_MIN, bearing = 0, score, error;
    int a;
    if (!imu_get_state()->online || now-v->rx_tick_ms >= PUSH_FRAME_MS) {
        chassis_stop();
        return 1;
    }
    if (trip.nav_lost && d->homing) { hold_capture("return odometry lost"); return 1; }
    if (d->escape) {
        if (now-d->phase_ms > 1400U) hold_capture("bay backoff blocked");
        else if (chassis_get_odom_mm() > -70) chassis_set_vw(-30,0);
        else { d->escape = 0; chassis_stop(); chassis_zero_odom(); }
        return 1;
    }
    if (!d->homing) return 0;
    if (v->flags & (MV_HAZARD | MV_OPPONENT)) {
        if (!d->detour || d->detour == 2) {
            if (++d->detours > 2) { hold_capture("return blocked"); return 1; }
            d->detour = 1;
            /* While still facing away from home, continue the
             * ongoing pivot past lateral cyan instead of turning
             * back into the cluster. Never drive on a warning. */
            if ((v->flags & MV_HAZARD) && !(v->flags & MV_OPPONENT) &&
                d->turn_active && magnitude(imu_heading_error_tdeg(1800)) >= 900)
                d->return_yaw_tdeg = imu_get_yaw_tdeg() + 450 * d->turn_active;
            else
                d->return_yaw_tdeg = imu_get_yaw_tdeg() + (x >= 0 ? 450 : -450);
        }
    }
    /* A second avoidance pivot can reveal the bay before the next
     * side step. Return to visual alignment, which still confirms the
     * zone and the contents of the closed guard before escort. */
    if (d->detour == 1 && d->detours > 1 && (v->flags & MV_ZONE) &&
        !(v->flags & (MV_HAZARD | MV_OPPONENT)) && magnitude(v->zone_dx) <= BAY_STEER_LIMIT_PX) {
        d->detour = d->homing = d->turn_active = 0;
        d->scan_start_yaw = imu_get_yaw_tdeg();
        return 0;
    }
    if (d->detour == 1) {
        /* A second reversal can sweep the closed arm through a nearby
         * cluster. Stop on an ambiguous foreground until fresh evidence. */
        if (d->detours > 1 && v->flags == MV_WAIT) {
            chassis_stop();
            d->turn_active = 0;
            if (++step_ctx.misses >= DROP_FRAMES) hold_capture("turn path uncertain");
            return 1;
        }
        step_ctx.misses = 0;
        error = imu_heading_error_tdeg(d->return_yaw_tdeg);
        if (magnitude(error)>50) scan_turn(error,now);
        else if (v->flags & (MV_HAZARD | MV_OPPONENT)) {
            chassis_stop();
            if (d->detours >= 2 || (v->flags & MV_OPPONENT)) hold_capture("return still blocked");
            else d->detour = 0;
        }
        else {
            chassis_stop();
            d->turn_active = 0;
            d->detour = 2;
            chassis_zero_odom();
        }
        return 1;
    }
    if (d->detour == 2 && chassis_get_odom_mm() < 320 && r2>940900 &&
        (trip.y_q10/1024 < BAY_LAUNCH_Y_MM + 1610 ||
         (magnitude(imu_heading_error_tdeg(1800)) <= 650 && chassis_get_odom_mm() < 160))) {
        chassis_drive_heading(58,d->return_yaw_tdeg);
        return 1;
    }
    d->detour = 0;
    /* Keep avoidance active for a distant glimpse at the image edge.
     * Move only with fresh, centred evidence and within the odometry cap. */
    if (BAY_LAUNCH_Y_MM && ZONE_FIRST_RPM > 0 && (v->flags & MV_ZONE) &&
        r2 > 1322500 && chassis_get_odom_mm() <= 1100) {
        if (magnitude(v->zone_dx) > BAY_STEER_LIMIT_PX) return 0;
        if (!(v->flags & MV_WAIT)) {
            chassis_set_vw(58, clamp_i32(vision_dx_to_turn_rpm(v->zone_dx),-8,8));
            return 1;
        }
    }
    if ((v->flags & MV_ZONE) ||
        r2 <= (d->homing==1 ? 1000000 : 902500) || chassis_get_odom_mm() > 1100) {
        d->homing = d->turn_active = 0;
        d->scan_start_yaw = imu_get_yaw_tdeg();
        return 0;
    }
    for (a=0; a<360; ++a) {
        score = x*nav_sine(a)+y*nav_sine(a+90);
        if (score>best) { best=score; bearing=a*10; }
    }
    d->homing = 2;
    error = imu_heading_error_tdeg(bearing);
    if (magnitude(error)>55) scan_turn(error,now);
    else {
        d->turn_active = 0;
        chassis_set_vw(62, clamp_i32(error/6,-8,8));
    }
    return 1;
}

static void visual_delivery(const mission_vision_t *v, int new_frame)
{
    uint32_t now = hal_millis();
    int near_view = stage.delivery.view.gaze_us == GIMBAL_LOOK_NEAR_US;

    if (g_app.mstep == MS_FIND_ZONE) {
        /* Retrace the approach before turning across the broken cluster. */
        if (stage.delivery.withdraw) {
            if (now - stage.delivery.delivery_start_ms > 2000U || chassis_get_odom_mm() > 10 ||
                servo_get_claw_us() != CLAW_ESCORT_US || !imu_get_state()->online) {
                hold_capture("cluster retreat failed");
            } else if (now - v->rx_tick_ms >= PUSH_FRAME_MS) chassis_stop();
            else if (chassis_get_odom_mm() > -160)
                chassis_drive_heading(-45, stage.delivery.return_yaw_tdeg);
            else {
                chassis_stop();
                stage.delivery.withdraw = 0;
                chassis_zero_odom();
            }
            return;
        }
        /* Clear the neighbours before swinging the closed guard around. */
        if (trip.row_tried == 1) {
            if (now - stage.delivery.delivery_start_ms > 2600U || chassis_get_odom_mm() > 10) {
                hold_capture("row retreat failed");
                return;
            }
            if (chassis_get_odom_mm() > -240) {
                if (now - v->rx_tick_ms >= PUSH_FRAME_MS) chassis_stop();
                else chassis_drive_heading(-42, stage.delivery.return_yaw_tdeg);
                return;
            }
            chassis_stop();
            trip.row_tried = 2;
            stage.delivery.scan_start_yaw = imu_get_yaw_tdeg();
            stage.delivery.delivery_start_ms = now;
            set_gaze(GIMBAL_LOOK_FAR_US);
            return;
        }
        /* Continuous IMU yaw. Do not orbit with a captured block indefinitely. */
        if (!near_view && magnitude(imu_get_yaw_tdeg() - stage.delivery.scan_start_yaw) >= 3600) {
            hold_capture("bay unseen after full sweep");
            return;
        }
#ifdef SHOPB_CORNER_BENCH
        /* Turning towards the bay can slide a confirmed cube against an arm.
           Back away a few mm and pivot towards it, then require fresh evidence. */
        if (trip.corner_pulse_ms) {
            uint32_t elapsed = now - trip.corner_pulse_ms;
            if (elapsed < 100U && !new_frame) return;
            chassis_stop();
            if (elapsed < 200U) return;
            trip.corner_pulse_ms = 0;
        }
#endif
        if (settle_view(&stage.delivery.view, near_view, now, trip.session) || !new_frame) return;
#ifdef SHOPB_CORNER_BENCH
        if (near_view && trip.corner_tried && trip.corner_rechecks < 2 &&
            servo_get_claw_us() == CLAW_ESCORT_US && v->track && v->flags == MV_TARGET &&
            now - v->rx_tick_ms < PUSH_FRAME_MS && magnitude(v->dx) < 105 &&
            v->dy >= 150 && v->dy <= 170 && v->pixels >= 25000 && v->pixels <= 33500) {
            int turn = magnitude(v->dx) > 48 ? (v->dx > 0 ? -16 : 16) : 0;
            trip.corner_rechecks++;
            trip.corner_pulse_ms = now;
            step_ctx.evidence = 0;
            chassis_set_vw(-16, turn);
            return;
        }
#endif
        if (!near_view && trip.scattered && coarse_return(v,now)) return;
        if (near_view) {
            if (!(v->flags & MV_SEATED) && now - mission_view()->gaze_ms >= 400U) {
                k230_send_cmd("GUIDE", trip.session);
                mission_view()->gaze_ms = now;
            }
            /* A turn can put the cube beneath the lens. With the guard still
             * shut, make one short retreat to slide it towards the front arc.
             * Require fresh stationary measurements again after the retreat. */
            if (trip.scattered && !stage.delivery.reseat && step_ctx.misses >= 9U &&
                !(v->flags & (MV_MULTI | MV_OBSTRUCTED)) &&
                servo_get_claw_us() == CLAW_ESCORT_US) {
                stage.delivery.reseat = 1;
                stage.delivery.phase_ms = now;
                stage.delivery.return_yaw_tdeg = imu_get_yaw_tdeg();
                chassis_zero_odom();
            }
            if (stage.delivery.reseat == 1) {
                if (now - v->rx_tick_ms >= PUSH_FRAME_MS || !imu_get_state()->online ||
                    servo_get_claw_us() != CLAW_ESCORT_US || (v->flags & (MV_MULTI | MV_OBSTRUCTED)) ||
                    chassis_get_odom_mm() > 5 || now-stage.delivery.phase_ms >= 1800U) {
                    hold_capture("guard recheck blocked");
                } else if (chassis_get_odom_mm() > -105 &&
                           (chassis_get_odom_mm() > -60 || !(v->flags & MV_SEATED))) {
                    chassis_drive_heading(-26, stage.delivery.return_yaw_tdeg);
                } else {
                    chassis_stop();
                    stage.delivery.reseat = 2;
                    step_ctx.misses = step_ctx.evidence = 0;
                }
                return;
            }
            if (!delivery_ready(v, new_frame) || !confirmed(1, new_frame)) return;
            if (!imu_get_state()->online) {
                hold_capture("bay alignment needs IMU");
                return;
            }
            enter_step(MS_ESCORT_PUSH);
            stage.delivery.bay_phase = BAY_APPROACH;
            chassis_zero_odom();
            begin_bay_view(LOOK_MID_US);
        } else if (!(v->flags & MV_ZONE)) {
            step_ctx.evidence = 0U;
            if (stage.delivery.bay_search_dir && ++step_ctx.misses < DROP_FRAMES) chassis_stop();
            else scan_turn((stage.delivery.bay_search_dir ? stage.delivery.bay_search_dir : 1) * CREEP_RPM,now);
        } else if (magnitude(v->zone_dx) > BAY_CENTER_PX) {
            step_ctx.misses = 0U;
            step_ctx.evidence = 0U;
            stage.delivery.bay_search_dir = v->zone_dx > 0 ? -1 : 1;
            scan_turn(pivot(v->zone_dx),now);
        } else {
            step_ctx.misses = 0U;
            if (!stage.delivery.bay_search_dir) stage.delivery.bay_search_dir = 1;
            chassis_stop();
            if (confirmed(1, new_frame)) set_gaze(GIMBAL_LOOK_NEAR_US);
        }
        return;
    }

    if (stage.delivery.bay_phase == BAY_CROSS) {
        push_action_t push = {ZONE_FIRST_RPM, stage.delivery.delivery_yaw_tdeg,
                              ZONE_FIRST_PUSH_MM, -5};
        push_result_t result;
        if (trip.scattered && BAY_LAUNCH_Y_MM && ZONE_FIRST_RPM > 0) {
            /* Traverse the ramp before a skewed cube can roll back. */
            push.rpm = ZONE_FIRST_RPM < 55 ? clamp_i32(2 * ZONE_FIRST_RPM, ZONE_FIRST_RPM, 55) : ZONE_FIRST_RPM;
        }
        if (!bay_motion_ok(v)) return;
        /* The oval lip sits at 17 mm. Raise it before the 20 mm ramp. */
        if (servo_get_claw_us() != CLAW_OPEN_US) {
            chassis_stop();
            if (now - stage.delivery.phase_ms > 1500U) hold_capture("guard lift timeout");
            return;
        }
        /* With a near-normal entry almost all forward travel closes
         * the wheel-to-rail gap. Slow the final 35 mm without shortening
         * the measured stroke. Oblique entries still need ramp momentum. */
        if (trip.scattered && BAY_LAUNCH_Y_MM && push.rpm > 40 &&
            magnitude(imu_heading_error_tdeg(1800)) <= 150 &&
            chassis_get_odom_mm() >= push.distance_mm - 35) push.rpm = 40;
        result = push_step(&push, 1);
        if (result == PUSH_REVERSED) hold_capture("bay travel reversed");
        else if (result == PUSH_REACHED) {
            stage.delivery.bay_phase = BAY_BACK;
            begin_release(v);
        }
        return;
    }

    if (!bay_view_ready(v, MV_VIEW_ZONE, "ZONE", now)) return;
    if (!new_frame) return;
    if ((v->flags & (MV_ZONE | MV_ZONE_CLEAR)) != (MV_ZONE | MV_ZONE_CLEAR) ||
        magnitude(v->zone_dx) > BAY_RECOVER_LIMIT_PX) {
        chassis_stop();
        step_ctx.evidence = 0U;
        if (++step_ctx.misses >= DROP_FRAMES) hold_capture("bay not visible, clear and aligned");
        return;
    }
    step_ctx.misses = 0U;
    if (magnitude(v->zone_dx) > BAY_STEER_LIMIT_PX) {
        step_ctx.evidence = 0U;
        chassis_set_vw(0, pivot(v->zone_dx));
        return;
    }
    if (ZONE_FIRST_APPROACH_MM <= 0 || ZONE_FIRST_PUSH_MM <= 0 ||
        ZONE_FIRST_BACKOFF_MM <= 0 || ZONE_FIRST_RPM <= 0) {
        if (magnitude(v->zone_dx) > BAY_CENTER_PX) {
            step_ctx.evidence = 0U;
            chassis_set_vw(0, pivot(v->zone_dx));
            return;
        }
        chassis_stop();
        if (confirmed(1, new_frame))
            hold_capture("bay aligned; calibrate travel and speed");
        return;
    }
    if (v->flags & MV_ZONE_NEAR) {
        chassis_stop();
        if (confirmed(magnitude(v->zone_dx) <= BAY_CENTER_PX, new_frame)) {
            stage.delivery.delivery_yaw_tdeg = imu_get_yaw_tdeg();
            chassis_zero_odom();
            stage.delivery.bay_phase = BAY_CROSS;
            stage.delivery.phase_ms = now;
            servo_set_claw_target(CLAW_OPEN_US);
        }
        return;
    }
    step_ctx.evidence = 0U;
    if (chassis_get_odom_mm() >= ZONE_FIRST_APPROACH_MM || chassis_get_odom_mm() < -5)
        hold_capture("bay front not found within approach limit");
    else {
        int32_t speed = ZONE_FIRST_RPM;
        int32_t aim = v->zone_dx;
        if (trip.scattered && BAY_LAUNCH_Y_MM && !trip.nav_lost && speed < 60 &&
            trip.y_q10/1024 - BAY_LAUNCH_Y_MM > 600 && magnitude(v->zone_dx) <= 32)
            speed = magnitude(imu_heading_error_tdeg(1800)) < 120 ?
                    clamp_i32(3 * speed, ZONE_FIRST_RPM, 76) : clamp_i32(2 * speed, ZONE_FIRST_RPM, 60);
        /* Take a wider line while distant, then centre visually near the ramp. */
        if (trip.scattered && BAY_LAUNCH_Y_MM && !trip.nav_lost &&
            magnitude(imu_heading_error_tdeg(1800)) > 150 && trip.y_q10/1024 - BAY_LAUNCH_Y_MM > 700)
            aim += clamp_i32(imu_heading_error_tdeg(1800)/6, -48, 48);
        chassis_set_vw(speed, clamp_i32(vision_dx_to_turn_rpm(aim), -10, 10));
    }
}

void deliver(const mission_vision_t *v, int new_frame)
{
    uint32_t now = hal_millis();
    /* Only an already confirmed ramp crossing can finish its bounded
     * stroke. The approach, distance, IMU and obstacle guards still apply. */
    int finishing_cross = trip.scattered && g_app.team != TEAM_UNSET &&
        g_app.mstep == MS_ESCORT_PUSH && stage.delivery.bay_phase == BAY_CROSS &&
        now - stage.delivery.phase_ms < 3500U;
    if (now - stage.delivery.delivery_start_ms >= DELIVERY_LIMIT_MS && !finishing_cross) {
        if (g_app.team != TEAM_UNSET) hold_capture("bay delivery timeout");
        else if (g_app.mstep == MS_ESCORT_PUSH && chassis_get_odom_mm() > 0)
            hold_capture("DIRECT escort timeout after forward travel");
        else relocate("delivery timeout");
    } else if (g_app.team != TEAM_UNSET) {
        visual_delivery(v, new_frame);
    } else if (hal_millis() - v->rx_tick_ms >= PUSH_FRAME_MS) {
        chassis_stop();
    } else if (delivery_ready(v, new_frame)) {
        if (g_app.mstep == MS_ALIGN_DELIVERY) align_delivery();
        else {
            const push_action_t push = {VISION_ESCORT_RPM, stage.delivery.delivery_yaw_tdeg,
                                        MISSION_PUSH_DIST_MM, INT32_MIN};
            if (push_step(&push, seated(v)) == PUSH_REACHED) begin_release(v);
        }
    }
}

static void delivered(void)
{
    trip.nudged = 0;
    trip.low_scan = 1;
    trip.delivered_cnt++;
    trip.search_dir = 1;
    trip.retries = 0U;
    /* The turn controller uses continuous (multi-revolution) IMU angles. */
    stage.delivery.return_yaw_tdeg = imu_get_yaw_tdeg() + 1800;
    enter_step(MS_TURN_AWAY);
    stage.delivery.phase_ms = hal_millis();
    k230_send_cmd("LOOK", trip.session);
    servo_set_claw_target(CLAW_OPEN_US);
    servo_set_gimbal_target(GIMBAL_LOOK_NEAR_US);
    hal_buzzer_beep_ms(200U);
    dbg_puts("[DELIVERED] Green count=");
    dbg_put_i32((int32_t)trip.delivered_cnt);
    dbg_puts("\r\n");
}

void turn_away(void)
{
    uint32_t age = hal_millis() - stage.delivery.phase_ms;
    if (age >= 7000U) {
        relocate("turn timeout");
        return;
    }
    if (imu_get_state()->online) {
        if (!chassis_turn_to_yaw(stage.delivery.return_yaw_tdeg)) return;
    }
    begin_mouth_check();
}

static void verify_first_bay(const mission_vision_t *v, int new_frame, uint32_t age)
{
    uint32_t now = hal_millis();
    if (age >= 7000U) {
        hold_capture("bay release unconfirmed");
        return;
    }
    if (stage.delivery.bay_phase == BAY_BACK) {
        if (v->flags & (MV_MULTI | MV_OPPONENT)) {
            hold_capture("bay release obstructed");
            return;
        }
        if (!bay_motion_ok(v)) return;
        if (age < (trip.scattered ? 280U : 600U) || servo_get_claw_us() != CLAW_OPEN_US) {
            chassis_stop();
        } else if (trip.scattered && !stage.delivery.backoff_started) {
            /* Brake travel is still forward. Establish the retreat origin
             * only when the guard is up and the vehicle has settled. */
            if (magnitude(chassis_get_odom_mm()) > 14) hold_capture("bay coast limit");
            else {
                chassis_zero_odom();
                stage.delivery.backoff_started = 1;
            }
        } else if (chassis_get_odom_mm() > 5) {
            hold_capture("bay backoff reversed");
        } else if (chassis_get_odom_mm() <= -ZONE_FIRST_BACKOFF_MM) {
            enter_step(MS_VERIFY_DELIVERY);
            stage.delivery.bay_phase = BAY_EMPTY;
            begin_bay_view(GIMBAL_LOOK_NEAR_US);
        } else {
            if (trip.scattered && chassis_get_odom_mm() < -100)
                servo_set_gimbal_target(GIMBAL_LOOK_NEAR_US);
            chassis_drive_heading(trip.scattered ? -70 : -ZONE_FIRST_RPM, stage.delivery.delivery_yaw_tdeg);
        }
        return;
    }
    chassis_stop();
    if (stage.delivery.bay_phase == BAY_EMPTY) {
        if (bay_view_ready(v, MV_VIEW_EMPTY, "EMPTY", now) &&
            confirmed((v->flags & MV_MOUTH_EMPTY) != 0, new_frame)) {
            stage.delivery.bay_phase = BAY_DROP;
            begin_bay_view(LOOK_MID_US);
        }
    } else if (stage.delivery.bay_phase == BAY_DROP && bay_view_ready(v, MV_VIEW_DROP, "DROP", now) &&
               confirmed((v->flags & MV_DROP_OK) != 0, new_frame)) {
        trip.delivered_cnt++;
        finish_mission();
        hal_buzzer_beep_ms(200U);
        dbg_puts("[DELIVERED] First green confirmed\r\n");
    }
}

void release_and_check(const mission_vision_t *v, int new_frame, uint32_t age)
{
    if (g_app.team != TEAM_UNSET) {
        verify_first_bay(v, new_frame, age);
        return;
    }
    if (v->flags & MV_MULTI) {
        chassis_stop();
        step_ctx.evidence = 0U;
        if (age >= 4000U) hold_capture("multiple at release");
    } else if (age >= 4000U) {
        relocate("release timeout");
    } else if (!(v->flags & MV_TARGET)) {
        /* Missing observations cannot prove that the block stayed behind. */
        chassis_stop();
        step_ctx.evidence = 0U;
    } else if (g_app.mstep == MS_RELEASE_BACKOFF) {
        if (age < 600U || servo_get_claw_us() != CLAW_OPEN_US) chassis_stop();
        else if (chassis_get_odom_mm() <= -DIRECT_BACKOFF_MM) enter_step(MS_VERIFY_DELIVERY);
        else chassis_set_vw(-CREEP_RPM, 0);
    } else {
        /* Stop first. Reject a cube that follows the guides backwards. */
        chassis_stop();
        if (confirmed(age >= 300U && v->pixels * 10 <= stage.delivery.ref_pixels * 9 &&
                      v->dy <= stage.delivery.ref_dy - 5 && !(v->flags & MV_SEATED), new_frame)) {
            delivered();
        }
    }
}
