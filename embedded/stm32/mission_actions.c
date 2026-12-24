/* Non-blocking combinations of servo, vision and RPM-based chassis commands. */
#include "mission_actions.h"
#include "bsp_core.h"
#include "chassis_ctrl.h"
#include "drv_servo.h"

void low_scan_start(low_scan_action_t *scan, uint32_t pitch_us)
{
    mem_zero(scan, sizeof(*scan));
    scan->pitch_us = pitch_us;
    chassis_stop();
    servo_set_gimbal_target(pitch_us);
    servo_set_claw_target(CLAW_OPEN_US);
    chassis_zero_odom();
}

low_scan_result_t low_scan_step(low_scan_action_t *scan, const mission_vision_t *v,
                               int new_frame, uint32_t age, int search_dir, int allow_dip)
{
    uint32_t now = hal_millis();
    if (new_frame && (v->flags & (MV_TARGET | MV_CLUSTER))) scan->waiting = 0;
    if (age >= SEARCH_LIMIT_MS) {
        chassis_stop();
        return SCAN_TIMEOUT;
    }
    if (servo_get_gimbal_us() != scan->pitch_us || servo_get_claw_us() != CLAW_OPEN_US) {
        chassis_stop();
        return SCAN_RUNNING;
    }
    /* Only a new frame can resume a sweep or confirm a target. */
    if (!new_frame) return SCAN_RUNNING;
    if (v->flags & MV_TARGET) {
        chassis_stop();
        return SCAN_TARGET;
    }
    if (v->flags & MV_CLUSTER) {
        chassis_stop();
        scan->empty_since_ms = now;
        return ++scan->cluster_frames >= CONFIRM_FRAMES ? SCAN_CLUSTER : SCAN_RUNNING;
    }
    scan->cluster_frames = 0;
    if (v->flags & MV_WAIT) {
        if (!scan->waiting) {
            scan->waiting = 1;
            scan->wait_since_ms = now;
        }
        if (now - scan->wait_since_ms < SEARCH_WAIT_MS) {
            chassis_stop();
            return SCAN_RUNNING;
        }
        if (scan->pitch_us == CLUSTER_SCAN_PITCH_US && allow_dip) {
            chassis_stop();
            scan->pitch_us = GIMBAL_LOOK_NEAR_US;
            scan->waiting = 0;
            servo_set_gimbal_target(scan->pitch_us);
            return SCAN_DIPPED;
        }
    }
    /* Start the sweep timer once the gimbal has reached the new pose. */
    if (!chassis_get_telemetry()->running) scan->empty_since_ms = now;
    if (now - scan->empty_since_ms >= (scan->quick_scan ? 1800U : SCAN_PITCH_MS)) {
        chassis_stop();
        scan->waiting = 0;
        scan->pitch_us = scan->pitch_us == CLUSTER_SCAN_ALT_US ?
                         CLUSTER_SCAN_PITCH_US : CLUSTER_SCAN_ALT_US;
        servo_set_gimbal_target(scan->pitch_us);
        return SCAN_PITCH_CHANGED;
    }
    chassis_set_vw(0, search_dir * SCAN_RPM);
    return SCAN_RUNNING;
}

void approach_start(approach_action_t *action)
{
    mem_zero(action, sizeof(*action));
    action->view.gaze_us = servo_get_gimbal_us();
    chassis_stop();
}

void approach_clear_evidence(approach_action_t *action)
{
    action->evidence = action->misses = action->multi_frames = 0;
}

uint32_t follow_gimbal(int32_t dy, uint32_t count, uint32_t *last_count, uint32_t down_limit_us)
{
    int32_t step, next_us;

    if (count == *last_count) return 0;
    *last_count = count;
    if (dy > -GIMBAL_DY_DEADBAND_PX && dy < GIMBAL_DY_DEADBAND_PX) {
        return 0;
    }

    step = (dy * GIMBAL_TRACK_SIGN) / GIMBAL_DY_STEP_DIV;
    step = clamp_i32(step, -GIMBAL_DY_STEP_MAX_US, GIMBAL_DY_STEP_MAX_US);
    next_us = (int32_t)servo_get_gimbal_us() + step;
    if (next_us < (int32_t)GIMBAL_UP_MAX_US) next_us = (int32_t)GIMBAL_UP_MAX_US;
    if (next_us > (int32_t)down_limit_us) next_us = (int32_t)down_limit_us;
    servo_set_gimbal_target((uint32_t)next_us);
    return (uint32_t)next_us;
}

int settle_view(mission_view_t *view, int near_view, uint32_t now, int32_t session)
{
    if (!view->gaze_settling) return 0;
    chassis_stop();
    if (servo_get_gimbal_us() != view->gaze_us) {
        view->gaze_settling = 1;
        return 1;
    }
    if (near_view) {
        if (view->gaze_settling == 1) {
            view->gaze_ms = now;
            view->gaze_settling = 2;
        }
        if (now - view->gaze_ms < GUIDE_SETTLE_MS) return 1;
        k230_send_cmd("GUIDE", session);
    }
    view->gaze_ms = now;
    view->gaze_settling = 0;
    return 1;
}

int guide_alignment(const mission_vision_t *v, int open_guides)
{
    if (open_guides && servo_get_claw_us() == CLAW_OPEN_US) {
        return magnitude(v->dx) <= 105;
    }
    if (magnitude(v->dx) <= 48) return 1;
    return servo_get_claw_us() == CLAW_ESCORT_US &&
           (v->flags & MV_SEATED) && !(v->flags & (MV_MULTI | MV_WAIT | MV_OPPONENT)) &&
           v->dx > 48 && v->dx <= 72 && v->dy >= 45 && v->dy <= 120 &&
           v->pixels >= 33000 && v->pixels <= 60000;
}

int block_is_seated(const mission_vision_t *v, int open_guides)
{
    return v->track == 1 && (v->flags & (MV_TARGET | MV_SEATED | MV_MULTI)) ==
           (MV_TARGET | MV_SEATED) && v->pixels >= VISION_CLOSE_AREA_PX &&
           guide_alignment(v, open_guides) && v->dy > 0 && servo_get_gimbal_us() >= MOUTH_MIN_PITCH_US;
}

static int can_close(const approach_action_t *action, const mission_vision_t *v, int open_guides)
{
    return action->inspecting && !action->view.gaze_settling && block_is_seated(v, open_guides);
}

static approach_result_t push_front_pair(approach_action_t *action,
                                         const mission_vision_t *v, int new_frame, uint32_t now)
{
    int mm = chassis_get_odom_mm();
    if (!action->front_push) {
        chassis_stop();
        action->front_push = 1;
        action->front_start = now;
        action->evidence = 0;
        action->lost = 0;
        chassis_zero_odom();
        mm = 0;
        servo_set_gimbal_target(CLUSTER_SCAN_PITCH_US);
        dbg_puts("[PAIR] front\r\n");
    }
    if (mm >= PAIR_PUSH_MM || mm < -10 || now - action->front_start >= 4000U) {
        chassis_stop();
        return APPROACH_PAIR_LIMIT;
    }
    if (servo_get_gimbal_us() != CLUSTER_SCAN_PITCH_US ||
        servo_get_claw_us() != CLAW_OPEN_US) {
        chassis_stop();
        action->evidence = action->misses = action->multi_frames = 0;
        return APPROACH_RUNNING;
    }
    if (now - v->rx_tick_ms >= 200U ||
        (v->flags & (MV_TARGET | MV_MULTI)) != (MV_TARGET | MV_MULTI) ||
        v->pixels < 12000 || magnitude(v->dx) > 150) {
        chassis_stop();
        action->evidence = action->multi_frames = 0;
        if (new_frame && ++action->misses >= 6) return APPROACH_PAIR_LOST;
        return APPROACH_RUNNING;
    }
    if (!new_frame) return APPROACH_RUNNING;
    action->misses = 0;
    if (v->flags & MV_ENTRY) {
        chassis_stop();
        action->evidence = 0;
        if (++action->multi_frames >= CONFIRM_FRAMES) return APPROACH_PAIR_AT_MOUTH;
        return APPROACH_RUNNING;
    }
    action->multi_frames = 0;
    if (action->evidence < CONFIRM_FRAMES && ++action->evidence < CONFIRM_FRAMES) return APPROACH_RUNNING;
    if (magnitude(v->dx) > 95) chassis_set_vw(0, pivot(v->dx));
    else chassis_set_vw(PAIR_PUSH_RPM, clamp_i32(vision_dx_to_turn_rpm(v->dx), -9, 9));
    return APPROACH_RUNNING;
}

approach_result_t approach_step(approach_action_t *action, const mission_vision_t *v,
                                int new_frame, uint32_t age, int open_guides)
{
    int turn = vision_dx_to_turn_rpm(v->dx);
    uint32_t now = hal_millis();
    uint32_t pitch = servo_get_gimbal_us();
    if (new_frame && v->track == 1 && (v->flags & MV_TARGET) &&
        pitch >= MOUTH_CLOSE_PITCH_US && v->pixels >= MOUTH_VISIBLE_PX && magnitude(v->dx) <= 100)
        action->close_seen = 1;
    if (age >= APPROACH_LIMIT_MS) {
        chassis_stop();
        return APPROACH_TIMEOUT;
    }
    if (action->front_push || (!action->inspecting && (v->flags & MV_MULTI) &&
        (v->flags & MV_TARGET) && v->pixels >= 12000)) {
        return push_front_pair(action, v, new_frame, now);
    }
    if (action->inspecting && !action->view.gaze_settling && pitch >= MOUTH_MIN_PITCH_US) {
        if (v->flags & MV_MULTI) {
            chassis_stop();
            action->evidence = action->misses = action->lost = 0;
            if (new_frame && ++action->multi_frames >= CONFIRM_FRAMES) return APPROACH_PAIR_IN_GUIDE;
            return APPROACH_RUNNING;
        }
        if (new_frame) action->multi_frames = 0;
    }
    if (action->inspecting && (pitch < MOUTH_MIN_PITCH_US ||
        (new_frame && (v->flags & MV_TARGET) && v->dy <= -GIMBAL_DY_DEADBAND_PX))) {
        action->inspecting = action->view.gaze_settling = 0;
        action->evidence = action->multi_frames = 0U;
        k230_send_cmd("TRACK", v->session);
    }
    if (action->lost && now - action->lost_ms > RELOCK_MS) {
        chassis_stop();
        return APPROACH_LOCK_EXPIRED;
    }
    /* Follow dy even during dwell. Restart the dwell on every new goal. */
    if (new_frame && v->track == 1 && (v->flags & MV_TARGET)) {
        uint32_t goal = follow_gimbal(v->dy, v->ok_cnt, &action->gimbal_frame, GIMBAL_LOOK_NEAR_US);
        action->lost = 0;
        if (v->dx > VISION_DX_DEADBAND_PX) action->search_side = -1;
        else if (v->dx < -VISION_DX_DEADBAND_PX) action->search_side = 1;
        if (goal) action->view.gaze_us = goal;
        if (!action->inspecting && pitch >= MOUTH_MIN_PITCH_US && v->dy >= -20) {
            if (!action->near) chassis_zero_odom();
            action->near = action->inspecting = 1;
            action->view.gaze_settling = 1;
            action->evidence = 0U;
        }
        if (action->inspecting && pitch != action->view.gaze_us) {
            action->view.gaze_settling = 1;
            action->evidence = action->multi_frames = 0U;
        }
    }
    /* Count travel across all corrections, including between camera frames. */
    if (action->near && chassis_get_odom_mm() >= NEAR_LIMIT_MM &&
        !can_close(action, v, open_guides)) {
        if (action->close_seen) {
            chassis_stop();
            action->evidence = 0U;
            if (action->inspecting) settle_view(&action->view, 1, now, v->session);
        } else {
            chassis_stop();
            return APPROACH_TRAVEL_LIMIT;
        }
        return APPROACH_RUNNING;
    }
    if (action->inspecting && settle_view(&action->view, 1, now, v->session)) return APPROACH_RUNNING;
    /* Evidence and steering decisions advance on new observations. */
    if (!new_frame) return APPROACH_RUNNING;
    if (v->track != 1 || !(v->flags & MV_TARGET)) {
        chassis_stop();
        action->evidence = 0U;
        if (!action->lost) {
            action->lost = 1;
            action->lost_ms = now;
        }
        return APPROACH_RUNNING;
    }
    if (!action->inspecting) {
        if (magnitude(v->dx) > 86) chassis_set_vw(0, pivot(v->dx));
        else if (v->dy > 65 && pitch < GIMBAL_LOOK_NEAR_US)
            chassis_set_vw(0, magnitude(v->dx) > 48 ? pivot(v->dx) : 0);
        else if (action->close_seen) chassis_set_vw(MOUTH_APPROACH_RPM, clamp_i32(turn, -10, 10));
        else if (action->near || pitch >= 2120U) chassis_set_vw(CREEP_RPM, turn);
        else if (pitch >= 1880U) chassis_set_vw(VISION_ESCORT_RPM, turn);
        else chassis_set_vw(VISION_APPROACH_RPM, turn);
        return APPROACH_RUNNING;
    }

    /* GUIDE is idempotent. Recover if the first command was missed. */
    if (!(v->flags & MV_SEATED) && now - action->view.gaze_ms >= 400U) {
        k230_send_cmd("GUIDE", v->session);
        action->view.gaze_ms = now;
    }
    if (can_close(action, v, open_guides)) {
        chassis_stop();
        if (++action->evidence >= CONFIRM_FRAMES) return APPROACH_SEATED;
    } else {
        action->evidence = 0U;
        if (magnitude(v->dx) > 48) chassis_set_vw(0, pivot(v->dx));
        else if (v->dy < 165) chassis_set_vw(action->close_seen ? MOUTH_APPROACH_RPM : CREEP_RPM,
                                             clamp_i32(turn, -10, 10));
        else chassis_stop(); /* large and low but obstructed, clipped or multiple */
    }
    return APPROACH_RUNNING;
}

push_result_t push_step(const push_action_t *push, int finish_confirmed)
{
    int32_t distance = chassis_get_odom_mm();
    if (distance < push->reverse_limit_mm) {
        chassis_stop();
        return PUSH_REVERSED;
    }
    if (distance >= push->distance_mm) {
        chassis_stop();
        return finish_confirmed ? PUSH_REACHED : PUSH_WAITING;
    }
    chassis_drive_heading(push->rpm, push->yaw_tdeg);
    return PUSH_RUNNING;
}
