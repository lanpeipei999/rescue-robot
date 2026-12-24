/* Drive modes, mission dispatch and shared interlocks. */
#include "mission_internal.h"

app_ctx_t g_app;
trip_persist_t trip;
mission_step_ctx_t step_ctx;
mission_stage_t stage;
mission_stage_kind_t stage_kind;

uint32_t mission_delivered(void) { return trip.delivered_cnt; }

void mission_init(void)
{
    mem_zero(&g_app, sizeof(g_app));
    mem_zero(&trip, sizeof(trip));
    mem_zero(&stage, sizeof(stage));
    mem_zero(&step_ctx, sizeof(step_ctx));
    stage_kind = STAGE_INACTIVE;
    g_app.mode = MODE_IDLE;
    g_app.gimbal_track_en = 1;
}

void mission_select_team(team_t team)
{
    if (g_app.mode != MODE_IDLE) return;
    if (team != TEAM_UNSET && team != TEAM_RED && team != TEAM_BLUE) return;
    g_app.team = team;
    g_app.team_selected_ms = hal_millis();
    g_app.second_beep = team == TEAM_BLUE;
    hal_buzzer_beep_ms(70U);
    if (team == TEAM_UNSET) dbg_puts(">> DIRECT delivery\r\n");
    else dbg_puts(team == TEAM_RED ? ">> RED supply bay\r\n" : ">> BLUE supply bay\r\n");
}

void mission_idle_leds(uint32_t tick10)
{
    int on = ((tick10 / 50U) & 1U) != 0U;
    hal_led_set(LED_R_PIN, on && g_app.team == TEAM_RED);
    hal_led_set(LED_B_PIN, on && g_app.team == TEAM_BLUE);
    hal_led_set(LED_G_PIN, on && g_app.team == TEAM_UNSET);
}

void mission_handle_keys(int key1, int key2)
{
    if (!key1 && !key2) return;
    if (g_app.mode != MODE_IDLE) {
        mission_enter_mode(MODE_IDLE);
    } else if (key2) {
        mission_select_team(g_app.team == TEAM_UNSET ? TEAM_RED :
                            g_app.team == TEAM_RED ? TEAM_BLUE : TEAM_UNSET);
    } else if (key1) {
        mission_enter_mode(MODE_AUTO_MISSION);
    }
}

static const struct {
    const char *name;
    mission_stage_kind_t kind;
} steps[] = {
    [MS_SEARCH_GREEN] = {"SEARCH", STAGE_SEARCH},
    [MS_BREAK_CLUSTER] = {"BREAK_CLUSTER", STAGE_SEARCH},
    [MS_ALIGN_APPROACH] = {"APPROACH", STAGE_CAPTURE},
    [MS_CHECK_MOUTH] = {"CHECK", STAGE_CAPTURE},
    [MS_VERIFY_SEAT] = {"SEAT", STAGE_CAPTURE},
    [MS_PROBE] = {"PROBE", STAGE_CAPTURE},
    [MS_SEPARATE] = {"SEPARATE", STAGE_CAPTURE},
    [MS_ALIGN_DELIVERY] = {"ALIGN_DELIVERY", STAGE_DELIVERY},
    [MS_FIND_ZONE] = {"FIND_ZONE", STAGE_DELIVERY},
    [MS_ESCORT_PUSH] = {"ESCORT", STAGE_DELIVERY},
    [MS_RELEASE_BACKOFF] = {"RELEASE", STAGE_DELIVERY},
    [MS_VERIFY_DELIVERY] = {"VERIFY", STAGE_DELIVERY},
    [MS_TURN_AWAY] = {"TURN_AWAY", STAGE_DELIVERY},
    [MS_RETRY_BACKOFF] = {"RETRY", STAGE_RECOVERY},
    [MS_UNSTICK] = {"UNSTICK", STAGE_RECOVERY},
    [MS_RELOCATE] = {"RELOCATE", STAGE_RECOVERY},
    [MS_TILT_ESCAPE] = {"TILT_ESCAPE", STAGE_RECOVERY},
    [MS_DONE] = {"DONE", STAGE_INACTIVE},
    [MS_HOLD] = {"HOLD", STAGE_INACTIVE},
};

const char *mission_step_name(void) { return steps[g_app.mstep].name; }

int mission_is_fresh(void)
{
    const mission_vision_t *v = k230_get_mission();
    return g_app.mode == MODE_AUTO_MISSION && v->session == trip.session &&
           v->ok_cnt && hal_millis() - v->rx_tick_ms <= FRAME_MAX_MS;
}

static void request_vision(void)
{
    const char *command = "DIRECT";
    if (g_app.mstep == MS_CHECK_MOUTH) {
        if (g_app.team == TEAM_RED) command = "CHECK_RED";
        else if (g_app.team == TEAM_BLUE) command = "CHECK_BLUE";
        else command = "CHECK";
    } else if (g_app.team == TEAM_RED) command = "RED";
    else if (g_app.team == TEAM_BLUE) command = "BLUE";
    trip.last_cmd_ms = hal_millis();
    k230_send_cmd(command, trip.session);
}

const app_ctx_t *mission_get_ctx(void) { return &g_app; }

void mission_toggle_gimbal_track(void)
{
    g_app.gimbal_track_en = !g_app.gimbal_track_en;
}

const char *mission_mode_name(robot_mode_t mode)
{
    static const char *const names[] = {"IDLE", "VISION", "HEADING", "TURN90", "MISSION"};
    return (unsigned)mode < sizeof(names) / sizeof(names[0]) ? names[mode] : "?";
}

void enter_step(mission_step_t next)
{
    mission_stage_kind_t kind = steps[next].kind;
    chassis_stop();
    if (kind != stage_kind || next == MS_SEARCH_GREEN) mem_zero(&stage, sizeof(stage));
    mem_zero(&step_ctx, sizeof(step_ctx));
    stage_kind = kind;
    if (kind == STAGE_DELIVERY) stage.delivery.escort_samples = 0;
    if (kind == STAGE_CAPTURE) stage.capture.lost = 0;
    if (next == MS_ALIGN_DELIVERY || next == MS_FIND_ZONE) {
        trip.dipped = trip.pair_attempts = trip.cluster_breaks = trip.local_relooks = 0;
    }
    if (next == MS_ALIGN_DELIVERY || next == MS_FIND_ZONE || next == MS_ESCORT_PUSH ||
        next == MS_TURN_AWAY) trip.claw_jams = 0;
    g_app.mstep = next;
    g_app.step_start_ms = trip.last_motion_ms = hal_millis();
}

void renew_session(void)
{
    int32_t token = (int32_t)(hal_millis() & 0x3FFFFFFFU) + 1;
    if (token == trip.session) token++;
    trip.session = token;
    trip.count = 0U;
    g_app.last_gimbal_ok_cnt = 0U;
    if (g_app.mstep == MS_ALIGN_APPROACH) stage.capture.approach.gimbal_frame = 0;
    k230_begin_mission(token);
    request_vision();
}

void mission_enter_mode(robot_mode_t next)
{
    if (next == MODE_AUTO_MISSION && g_app.mode != MODE_IDLE) {
        dbg_puts(">> Stop with 0 before starting a mission\r\n");
        return;
    }
    if (g_app.mode == MODE_AUTO_MISSION) {
        if (next != MODE_IDLE) return;
        chassis_stop();
        k230_begin_mission(0);
        k230_send_cmd("STOP", trip.session);
    }
    if (next == MODE_IDLE) chassis_clear_fault();
    else if (chassis_get_telemetry()->fault_wheel >= 0) return;
    else chassis_stop();
    g_app.mode = next;
    g_app.second_beep = 0;
    g_app.step_start_ms = hal_millis();

    if (next == MODE_IDLE) {
        chassis_stop();
        servo_set_claw_target(CLAW_OPEN_US);
        servo_set_gimbal_target(GIMBAL_HOME_US);
        hal_buzzer_beep_ms(60U);
    } else if (next == MODE_VISION_TRACK) {
        servo_set_claw_target(CLAW_OPEN_US);
        g_app.vision_last_seen_ms = hal_millis();
        g_app.last_gimbal_ok_cnt = k230_get_state()->ok_cnt;
        hal_buzzer_beep_ms(80U);
    } else if (next == MODE_HEADING_HOLD) {
        imu_zero_yaw();
        chassis_zero_odom();
        g_app.hold_yaw_tdeg = 0;
        servo_set_gimbal_target(GIMBAL_HOME_US);
        hal_buzzer_beep_ms(80U);
    } else if (next == MODE_TURN_90) {
        imu_zero_yaw();
        g_app.turn_target_tdeg = 900; /* +90.0 deg CCW (left) */
        hal_buzzer_beep_ms(80U);
    } else if (next == MODE_AUTO_MISSION) {
        int32_t previous_session = trip.session;
        mem_zero(&trip, sizeof(trip));
        trip.session = previous_session;
        trip.search_dir = 1;
        imu_zero_yaw();
        g_app.mission_start_ms = hal_millis();
        if (!imu_get_state()->online) {
            hold_capture("Mission needs IMU at start");
            servo_set_gimbal_target(GIMBAL_HOME_US);
            servo_set_claw_target(CLAW_OPEN_US);
            renew_session();
        } else if (magnitude((int)servo_get_gimbal_target_us() - CLUSTER_SCAN_PITCH_US) <= 24) start_low_search();
        else start_search();
        hal_buzzer_beep_ms(120U);
    }

    dbg_puts(">> MODE -> ");
    dbg_puts(mission_mode_name(next));
    dbg_puts("\r\n");
}

void hold_capture(const char *reason)
{
    chassis_stop();
    dbg_puts("[HOLD] ");
    dbg_puts(reason);
    dbg_puts(" from ");
    dbg_puts(mission_step_name());
    dbg_puts("\r\n");
    dbg_snapshot();
    enter_step(MS_HOLD);
}

static void clear_frame_evidence(void)
{
    step_ctx.multi_frames = step_ctx.evidence = step_ctx.misses = 0;
    if (g_app.mstep == MS_SEARCH_GREEN) stage.search.scan.cluster_frames = 0;
    if (g_app.mstep == MS_ALIGN_APPROACH) approach_clear_evidence(&stage.capture.approach);
    if (stage_kind == STAGE_DELIVERY) stage.delivery.escort_samples = 0;
}

static int bay_travel(void)
{
    return g_app.team != TEAM_UNSET && (g_app.mstep == MS_ESCORT_PUSH ||
           g_app.mstep == MS_RELEASE_BACKOFF || g_app.mstep == MS_VERIFY_DELIVERY);
}

int camera_ready(uint32_t now)
{
    mission_step_t current = g_app.mstep;
    uint32_t paused;

    if (!mission_is_fresh()) {
        if (current == MS_BREAK_CLUSTER && stage.search.cluster_phase >= CUT_AIM) {
            hold_capture("scatter camera lost");
            return 0;
        }
#ifdef SHOPB_CORNER_BENCH
        if (current == MS_BREAK_CLUSTER && stage.search.corner_phase) {
            hold_capture("corner link lost");
            return 0;
        }
#endif
        if (bay_travel()) {
            hold_capture("bay camera link lost");
            return 0;
        }
        chassis_stop();
        if (!trip.link_paused) {
            trip.link_paused = 1;
            trip.link_lost_ms = now;
            clear_frame_evidence();
            if (stage_kind == STAGE_SEARCH) stage.search.cluster_lost = 0;
        }
        if (now - trip.last_cmd_ms >= 400U) {
            if (trip.count) renew_session();
            else request_vision();
        }
        return 0;
    }
    if (!trip.link_paused) return 1;
    paused = now - trip.link_lost_ms;
    if (!trip.count) {
        if (current == MS_RELEASE_BACKOFF || current == MS_VERIFY_DELIVERY) {
            trip.link_paused = 0;
            relocate("release session changed");
            return 0;
        }
        if ((current == MS_VERIFY_SEAT || current == MS_PROBE ||
             current == MS_ALIGN_DELIVERY || current == MS_ESCORT_PUSH) &&
            !relock_guide(k230_get_mission(), now, paused)) return 0;
        if (current == MS_ALIGN_APPROACH && stage.capture.approach.inspecting)
            stage.capture.approach.view.gaze_settling = 1;
    }
    trip.link_paused = 0;
    trip.last_motion_ms = now;
    if (current == MS_UNSTICK || current == MS_RELOCATE) stage.recover.phase_ms += paused;
    if (current == MS_TURN_AWAY) stage.delivery.phase_ms += paused;
    if (current == MS_FIND_ZONE) set_gaze(stage.delivery.homing ? GIMBAL_HOME_US : GIMBAL_LOOK_FAR_US);
    return 1;
}

static void check_wheel_recovery(const chassis_telemetry_t *ch)
{
    int i;
    if (!trip.wheel_faults) return;
    /* A running command alone cannot prove the encoder came back. */
    if (!ch->running || g_app.mstep == MS_UNSTICK || g_app.mstep == MS_RELOCATE) {
        trip.healthy_ticks = 0;
        return;
    }
    for (i = 0; i < 4; i++) {
        if (DRIVE_ACTIVE(i) && magnitude(ch->meas_drpm[i]) < 40) {
            trip.healthy_ticks = 0;
            return;
        }
    }
    if (++trip.healthy_ticks >= HEALTHY_WHEEL_TICKS) {
        trip.wheel_faults = trip.healthy_ticks = 0;
    }
}

static void step_auto_mission(void)
{
    mission_vision_t snapshot;
    const mission_vision_t *v = &snapshot;
    uint32_t now = hal_millis();
    uint32_t age;
    int new_frame, opponent;
    const chassis_telemetry_t *ch = chassis_get_telemetry();

    if (g_app.mstep == MS_DONE) { chassis_stop(); return; }
    if (now - g_app.mission_start_ms >= MATCH_MS) {
        finish_mission();
        dbg_puts("[DONE] Match time elapsed\r\n");
        return;
    }
    if (g_app.mstep == MS_HOLD && !step_ctx.hold_recheck) { chassis_stop(); return; }
    if (!imu_get_state()->online) {
        hold_capture("IMU disconnected");
        return;
    }
    if (g_app.mstep == MS_HOLD && now - g_app.step_start_ms >= HOLD_RECHECK_MS) {
        hold_capture("vision recheck timeout");
        return;
    }
    if (ch->fault_wheel >= 0) {
        trip.healthy_ticks = 0;
        if (++trip.wheel_faults >= WHEEL_FAULT_LIMIT) {
            hold_capture("repeated wheel stall / encoder loss");
            return;
        }
        if (g_app.mstep == MS_CHECK_MOUTH || g_app.mstep == MS_SEPARATE || g_app.mstep == MS_HOLD ||
            g_app.mstep == MS_TILT_ESCAPE || g_app.mstep == MS_ALIGN_DELIVERY ||
            g_app.mstep == MS_FIND_ZONE || g_app.mstep == MS_ESCORT_PUSH ||
            g_app.mstep == MS_RELEASE_BACKOFF || g_app.mstep == MS_VERIFY_DELIVERY || at_claw()) {
            hold_capture("wheel fault near claw");
            return;
        }
        chassis_clear_fault();
        begin_recovery(MS_UNSTICK, "wheel fault");
        return;
    } else check_wheel_recovery(ch);
#if ENABLE_TILT_GUARD
    if (guard_delivery(now)) return;
#endif
    if (g_app.mstep == MS_CHECK_MOUTH && !check_position(now)) return;
    if (g_app.mstep == MS_SEPARATE && !mission_is_fresh()) {
        recheck("separation link lost");
        return;
    }
    if (!camera_ready(now)) return;

    snapshot = *k230_get_mission();
    age = now - g_app.step_start_ms;
    new_frame = v->ok_cnt != trip.count;
    if (new_frame) {
        if (trip.count && (trip.count + 1U != v->ok_cnt ||
                           (trip.seq + 1) % 10000 != v->seq)) {
            clear_frame_evidence();
            if (g_app.mstep == MS_VERIFY_SEAT) stage.capture.lost = 0;
            if (g_app.mstep == MS_PROBE) stage.capture.probe_weak = 2;
        }
        trip.count = v->ok_cnt;
        trip.seq = v->seq;
    }
    opponent = (v->flags & MV_OPPONENT) != 0;
    if (g_app.mstep == MS_UNSTICK || g_app.mstep == MS_RELOCATE) {
        recover(opponent || (v->flags & MV_HAZARD));
        return;
    }
#ifdef SHOPB_CORNER_BENCH
    /* Host-only vision servo experiment. This path crosses cyan projections
       and must never be compiled into a vehicle build. */
#ifndef SHOPB_HOST_REPLAY
#error Corner extraction requires the host replay harness
#endif
    if (visual_active < 0 && g_app.mstep == MS_SEARCH_GREEN) {
        hold_capture("grid pose or plan unavailable");
        return;
    }
    if (visual_active == 1 && !opponent &&
        g_app.mstep == MS_SEARCH_GREEN && !trip.corner_tried &&
        g_app.team == TEAM_RED && now - g_app.mission_start_ms < 200U &&
        servo_get_claw_us() == CLAW_OPEN_US && servo_get_gimbal_us() == GIMBAL_HOME_US &&
        now - v->rx_tick_ms < PUSH_FRAME_MS && new_frame) {
        trip.corner_tried = 1;
        enter_step(MS_BREAK_CLUSTER);
        stage.search.corner_phase = 1;
    }
    if (g_app.mstep == MS_BREAK_CLUSTER && stage.search.corner_phase) {
        if (visual_active <= 0 || age > 42000U || opponent || now - v->rx_tick_ms >= PUSH_FRAME_MS) {
            hold_capture("corner interrupted");
            return;
        }
        if (visual_active == 1) {
            servo_set_claw_target(visual_closed ? CLAW_ESCORT_US : CLAW_OPEN_US);
            chassis_set_vw(visual_speed, visual_turn);
        } else {
            enter_step(MS_VERIFY_SEAT);
            k230_send_cmd("DEEP", trip.session);
            servo_set_gimbal_target(GIMBAL_DN_MAX_US);
        }
        return;
    }
#endif
    if (g_app.mstep == MS_FIND_ZONE && stage.delivery.homing && (opponent || (v->flags & MV_HAZARD))) {
        deliver(v, new_frame);
        return;
    }
    if (g_app.mstep == MS_SEARCH_GREEN && g_app.team != TEAM_UNSET && new_frame &&
        !opponent && !stage.search.mix_requested &&
        ((v->flags & (MV_HAZARD | MV_CLUSTER)) || trip.nudged || trip.scattered) &&
        servo_get_gimbal_us() == stage.search.scan.pitch_us &&
        (servo_get_gimbal_us() == GIMBAL_HOME_US ||
         (trip.scattered && servo_get_gimbal_us() == CLUSTER_SCAN_PITCH_US)) &&
        servo_get_claw_us() == CLAW_OPEN_US) {
        chassis_stop();
        stage.search.mix_requested = 1;
        if (trip.scattered && deep_view())
            k230_send_cmd(servo_get_gimbal_us()==GIMBAL_HOME_US ? (trip.rim ? "RIM" : "FAN") :
                          (trip.rim ? "TIP" : "PAD"), trip.session);
        else k230_send_cmd(servo_get_gimbal_us() == GIMBAL_HOME_US ? "MIX" : "MID", trip.session);
        return;
    }
    if (g_app.mstep == MS_SEARCH_GREEN && stage.search.mix_requested && !new_frame &&
        !ch->running && (v->flags & MV_HAZARD)) return;
    if (g_app.mstep == MS_BREAK_CLUSTER && !opponent &&
        stage.search.cluster_phase >= CUT_PUSH && (v->flags & MV_HAZARD)) {
        /* Stop forward motion before withdrawing from a front hazard. */
        break_cluster(v, new_frame);
        return;
    }
    if (v->flags & MV_HAZARD) {
        if (g_app.mstep == MS_HOLD) chassis_stop();
        else if (bay_travel()) hold_capture("hazard at bay");
        else if (g_app.mstep == MS_SEARCH_GREEN && servo_get_claw_us() == CLAW_OPEN_US) {
            /* Do not back up and drive forward repeatedly when sweeping past cyan. */
            if (age >= SEARCH_LIMIT_MS) hold_capture("hazard blocks search");
            else if (now - v->rx_tick_ms >= PUSH_FRAME_MS) chassis_stop();
            else chassis_set_vw(0, trip.search_dir * SCAN_RPM);
        }
        else relocate("hazard ahead");
        return;
    }
    if (deep_view() && (g_app.mstep == MS_VERIFY_SEAT || g_app.mstep == MS_PROBE) &&
        v->flags == (MV_WAIT | MV_MULTI)) {
        chassis_stop();
        if (new_frame && servo_get_gimbal_us() == GIMBAL_DN_MAX_US &&
            servo_get_claw_us() == CLAW_ESCORT_US) {
            servo_set_claw_target(CLAW_OPEN_US);
            if (++trip.guard_retries > 3) { hold_capture("mixed guard repeatedly"); return; }
            trip.guard_escape = 1;
            /* A positive image offset puts the blocker on the right.
             * Positive yaw turns left, towards the green side after backing up. */
            g_app.hold_yaw_tdeg = imu_get_yaw_tdeg() +
                (v->dx ? 140 * v->dx : 100 * trip.search_dir);
            enter_step(MS_RETRY_BACKOFF);
            chassis_zero_odom();
            k230_send_cmd("TRACK", trip.session);
        }
        return;
    }
    if (v->flags == MV_OBSTRUCTED &&
        (g_app.mstep == MS_ALIGN_APPROACH || g_app.mstep == MS_VERIFY_SEAT || g_app.mstep == MS_PROBE)) {
        chassis_stop();
        step_ctx.evidence = 0;
        if (g_app.mstep == MS_VERIFY_SEAT && age < 1000U) return;
        if (!new_frame || ++step_ctx.misses < 2U) return;
        servo_set_claw_target(CLAW_OPEN_US);
        if (++trip.guard_retries > 3) { hold_capture("guard repeatedly blocked"); return; }
        trip.guard_escape = 1;
        g_app.hold_yaw_tdeg = imu_get_yaw_tdeg() - 90 * (v->dx ? v->dx : trip.search_dir);
        enter_step(MS_RETRY_BACKOFF);
        chassis_zero_odom();
        k230_send_cmd("TRACK", trip.session);
        return;
    }
    if (g_app.mstep == MS_CHECK_MOUTH) {
        check_mouth(v, new_frame, now);
        return;
    }
    if (g_app.mstep == MS_HOLD) {
        recheck_step(v, new_frame, now, age);
        return;
    }
    if (g_app.mstep == MS_SEPARATE) {
        if (opponent) recheck("opponent during separation");
        else separate_blocks(v, new_frame, age);
        return;
    }
    if (g_app.team == TEAM_UNSET &&
        (g_app.mstep == MS_RELEASE_BACKOFF || g_app.mstep == MS_VERIFY_DELIVERY) &&
        (v->flags & MV_MULTI)) {
        release_and_check(v, new_frame, age);
        return;
    }
    if (opponent && g_app.mstep != MS_RETRY_BACKOFF) {
        if (g_app.mstep == MS_SEARCH_GREEN && ++trip.search_warnings >= 2)
            hold_capture("repeated opponent warning during search");
        else if (bay_travel()) hold_capture("opponent at bay");
        else relocate("opponent zone");
        return;
    }
    if (ch->running) trip.last_motion_ms = now;
    /* Do not wait for a long phase deadline while stationary on ambiguous data. */
    if (now - trip.last_motion_ms >= 10000U) {
        if (stage_kind == STAGE_DELIVERY && g_app.team != TEAM_UNSET)
            hold_capture("stationary at bay");
        else if (at_claw()) recheck_jam("capture blocked");
        else if (g_app.mstep == MS_ALIGN_APPROACH && stage.capture.approach.near) retry_capture("guide blocked");
        else relocate("stationary");
        return;
    }
    switch (g_app.mstep) {
        case MS_SEARCH_GREEN: search_green(v, new_frame, age); break;
        case MS_BREAK_CLUSTER: break_cluster(v, new_frame); break;
        case MS_ALIGN_APPROACH: approach(v, new_frame, age); break;
        case MS_VERIFY_SEAT: check_seat(v, new_frame, age); break;
        case MS_PROBE: probe(v, new_frame, age); break;
        case MS_RETRY_BACKOFF: retry_backoff(age); break;
        case MS_ALIGN_DELIVERY:
        case MS_FIND_ZONE:
        case MS_ESCORT_PUSH: deliver(v, new_frame); break;
        case MS_RELEASE_BACKOFF:
        case MS_VERIFY_DELIVERY: release_and_check(v, new_frame, age); break;
        case MS_TURN_AWAY: turn_away(); break;
        default: relocate("invalid state"); break;
    }
}

/* Signed distance in the launch frame. Positive X is left, Y is forward.
 * Accumulate Q10 mm before actions can zero the local travel counter. */
int32_t nav_sine(int32_t degrees)
{
    static const int16_t quarter[91] = {
    0,18,36,54,71,89,107,125,143,160,178,195,213,
    230,248,265,282,299,316,333,350,367,384,400,416,433,
    449,465,481,496,512,527,543,558,573,587,602,616,630,
    644,658,672,685,698,711,724,737,749,761,773,784,796,
    807,818,828,839,849,859,868,878,887,896,904,912,920,
    928,935,943,949,956,962,968,974,979,984,989,994,998,
    1002,1005,1008,1011,1014,1016,1018,1020,1022,1023,1023,1024,1024
    };
    int32_t a = degrees % 360;
    if (a < 0) a += 360;
    if (a <= 90) return quarter[a];
    if (a <= 180) return quarter[180-a];
    if (a <= 270) return -quarter[a-180];
    return -quarter[360-a];
}

static void integrate_travel(void)
{
    int32_t delta = chassis_get_odom_mm() - trip.previous_mm;
    int32_t yaw = imu_get_yaw_tdeg() % 3600;
    int32_t deg = (yaw + (yaw < 0 ? -5 : 5)) / 10;
    if (!imu_get_state()->online || delta < -40 || delta > 40) trip.nav_lost = 1;
    if (trip.nav_lost) return;
    trip.x_q10 += delta * nav_sine(deg);
    trip.y_q10 += delta * nav_sine(deg+90);
    if (magnitude(trip.x_q10)>8192000 || magnitude(trip.y_q10)>8192000) trip.nav_lost = 1;
}

void mission_step_20ms(void)
{
    switch (g_app.mode) {
        case MODE_IDLE:
            chassis_stop();
            if (g_app.second_beep && hal_millis() - g_app.team_selected_ms >= 180U) {
                g_app.second_beep = 0;
                hal_buzzer_beep_ms(70U);
            }
            break;
        case MODE_VISION_TRACK:
            step_vision_track();
            break;
        case MODE_HEADING_HOLD:
            if (imu_get_state()->online) chassis_drive_heading(65, g_app.hold_yaw_tdeg);
            else chassis_stop();
            break;
        case MODE_TURN_90:
            if (!imu_get_state()->online) chassis_stop();
            else if (chassis_turn_to_yaw(g_app.turn_target_tdeg)) {
                dbg_puts(">> TURN_90 COMPLETE!\r\n");
                mission_enter_mode(MODE_IDLE);
            }
            break;
        case MODE_AUTO_MISSION:
            integrate_travel();
            step_auto_mission();
            trip.previous_mm = chassis_get_odom_mm();
            break;
        default:
            chassis_stop();
            break;
    }
}
