#ifndef MISSION_INTERNAL_H
#define MISSION_INTERNAL_H

#include "mission_ctrl.h"
#include "mission_actions.h"
#include "board_pins.h"
#include "chassis_ctrl.h"
#include "bsp_core.h"
#include "car_config.h"
#include "drv_imu.h"
#include "drv_k230.h"
#include "drv_servo.h"

#ifndef ENABLE_TILT_GUARD
#define ENABLE_TILT_GUARD 0
#endif

/* Bench starting points. A distance alone never confirms capture or release. */
enum {
    FRAME_MAX_MS = 300, DROP_FRAMES = 4,
    MATCH_MS = 180000,
    HOLD_RECHECK_MS = 6000,
    WHEEL_FAULT_LIMIT = 2, HEALTHY_WHEEL_TICKS = 50,
    DELIVERY_LIMIT_MS = 25000, LOOK_MID_US = 1900,
    PROBE_MM = 24, MAX_RETRIES = 5, RETRY_BACKOFF_MM = 110,
    DIRECT_BACKOFF_MM = 80,
    BAY_CENTER_PX = 25, BAY_STEER_LIMIT_PX = 55, BAY_RECOVER_LIMIT_PX = 140,
    BAY_MAX_YAW_ERROR_TDEG = 80,
    PAIR_BACK_RPM = 22, PAIR_OFFSET_TDEG = 80,
    PAIR_BACK_MM = 60, PAIR_LIMIT = 2,
    SEPARATE_MS = 6000, PUSH_FRAME_MS = 140,
    MAX_CLUSTER_BREAKS = 6, CLUSTER_CLAW_US = 1660, CLUSTER_NEAR_PITCH_US = 2050,
    CLUSTER_FALLBACK_PITCH_US = 1950, CLUSTER_FALLBACK_PX = 40000,
    CLUSTER_APPROACH_MS = 20000, CLUSTER_LOST_MS = 1500,
    CLUSTER_NUDGE_RPM = 52, CLUSTER_NUDGE_MM = 360, CLUSTER_NUDGE_MS = 3200,
    CHECK_TIMEOUT_MS = 2500
};

/* These values survive handoffs between search, capture and recovery.
 * Team and mode already have a single source of truth in app_ctx_t. */
typedef struct {
    int32_t session, seq;
    uint32_t count, last_cmd_ms, link_lost_ms, last_motion_ms, delivered_cnt;
    int link_paused;
    int wheel_faults, healthy_ticks, search_warnings, row_tried, row_attempts, guard_retries, guard_escape;
#ifdef SHOPB_CORNER_BENCH
    int corner_tried, corner_rechecks;
    uint32_t corner_pulse_ms;
#endif
    uint32_t retries, claw_jams;
    int search_dir, low_scan, dipped, nudged, cluster_breaks, pair_attempts, local_relooks;
    int32_t nudge_yaw_tdeg;
    int32_t x_q10, y_q10, previous_mm;
    int scattered, nav_lost;
    int32_t last_cut_x, last_cut_y, last_cut_yaw;
    int cuts, same_sector, last_cut_sign, rim, cut_vetoes, cut_retreats;
} trip_persist_t;

/* A step change clears evidence even when both steps use the same stage. */
typedef struct {
    uint32_t evidence, misses, multi_frames;
    int change_view, hold_recheck, hold_after_pair;
#if ENABLE_TILT_GUARD
    uint32_t tilt_ticks, invalid_ticks;
#endif
} mission_step_ctx_t;

typedef struct {
    low_scan_action_t scan;
    enum { CLUSTER_TRACK, CLUSTER_PUSH, CUT_AIM, CUT_PUSH, CUT_SWEEP, CUT_BACK, CUT_SETTLE } cluster_phase;
    int mix_requested, cluster_lost, cut_mm, cut_sign, cut_near, cut_far;
#ifdef SHOPB_CORNER_BENCH
    int corner_phase;
#endif
    uint32_t cluster_phase_ms, cluster_lost_ms;
} mission_search_t;

typedef struct {
    approach_action_t approach;
    int pick_mode, pick_x, pick_y, range;
    int lost, separated, check_phase, probe_weak;
    int row_phase, row_side, row_shift, row_stop, row_seen, row_yaw;
    int32_t row_heading;
    enum { PAIR_BACK, PAIR_TURN, PAIR_PUSH } pair_phase;
    int32_t ref_dx, ref_dy, ref_pixels;
} mission_capture_t;

typedef struct {
    mission_view_t view;
    enum { BAY_ALIGN, BAY_APPROACH, BAY_CROSS, BAY_BACK, BAY_EMPTY, BAY_DROP } bay_phase;
    int bay_search_dir, homing, escape, unsticks, turn_active, detour, detours;
    int32_t turn_origin;
    int reseat, backoff_started, withdraw;
    uint32_t turn_since;
    uint32_t bay_view_ms, bay_view_cnt;
    int32_t return_yaw_tdeg, delivery_yaw_tdeg, scan_start_yaw;
    uint32_t delivery_start_ms, phase_ms, escort_samples, seat_ms;
    int32_t seat_mm, ref_dx, ref_dy, ref_pixels;
} mission_delivery_t;

typedef struct {
    enum { BACK_UP, PIVOT_AWAY, ADVANCE } phase;
    uint32_t phase_ms;
#if ENABLE_TILT_GUARD
    uint32_t level_ticks;
#endif
} mission_recovery_t;

typedef union {
    mission_search_t search;
    mission_capture_t capture;
    mission_delivery_t delivery;
    mission_recovery_t recover;
} mission_stage_t;

typedef enum {
    STAGE_INACTIVE, STAGE_SEARCH, STAGE_CAPTURE, STAGE_DELIVERY, STAGE_RECOVERY
} mission_stage_kind_t;

int32_t nav_sine(int32_t degrees);
extern app_ctx_t g_app;
extern trip_persist_t trip;
extern mission_step_ctx_t step_ctx;
extern mission_stage_t stage;
extern mission_stage_kind_t stage_kind;

/* Only the archived 36 degree camera recordings use the shorter endpoint. */
#ifndef INSPECTION_US
#define INSPECTION_US GIMBAL_DN_MAX_US
#endif
static __inline int deep_view(void)
{
    return g_app.team != TEAM_UNSET && INSPECTION_US == GIMBAL_DN_MAX_US;
}

static __inline mission_view_t *mission_view(void)
{
    return stage_kind == STAGE_DELIVERY ? &stage.delivery.view : &stage.capture.approach.view;
}

static __inline uint32_t mission_claw_us(uint32_t direct_us)
{
    /* ShopB uses the same guard for both teams. Keep it raised during
     * separation so a neighbour cannot be trapped by a partial drop. */
    if (direct_us == CLUSTER_CLAW_US && g_app.team != TEAM_UNSET) return CLAW_OPEN_US;
    return direct_us;
}

static __inline int confirmed(int valid, int new_frame)
{
    if (!valid) step_ctx.evidence = 0U;
    else if (new_frame) step_ctx.evidence++;
    return step_ctx.evidence >= CONFIRM_FRAMES;
}

static __inline void dbg_snapshot(void)
{
    const mission_vision_t v = *k230_get_mission();
    dbg_puts("  @ flags="); dbg_put_i32((int32_t)v.flags);
    dbg_puts(" dx="); dbg_put_i32(v.dx);
    dbg_puts(" dy="); dbg_put_i32(v.dy);
    dbg_puts(" px="); dbg_put_i32(v.pixels);
    dbg_puts(" pitch="); dbg_put_i32((int32_t)servo_get_gimbal_us());
    dbg_puts(" claw="); dbg_put_i32((int32_t)servo_get_claw_us());
    dbg_puts(" odom="); dbg_put_i32(chassis_get_odom_mm());
    dbg_puts("\r\n");
}

static __inline int at_claw(void)
{
    return stage_kind == STAGE_CAPTURE && stage.capture.approach.close_seen && (g_app.mstep == MS_ALIGN_APPROACH ||
           g_app.mstep == MS_VERIFY_SEAT || g_app.mstep == MS_PROBE);
}

void enter_step(mission_step_t step);
void renew_session(void);
void hold_capture(const char *reason);
int relock_guide(const mission_vision_t *v, uint32_t now, uint32_t paused);
void step_vision_track(void);
void recheck(const char *why);
void start_search(void);
void begin_recovery(mission_step_t step, const char *reason);
static __inline void relocate(const char *reason)
{
    begin_recovery(MS_RELOCATE, reason);
}
void recover(int opponent);
void retry_capture(const char *reason);
void retry_backoff(uint32_t age);
void search_green(const mission_vision_t *v, int new_frame, uint32_t age);
void break_cluster(const mission_vision_t *v, int new_frame);
int guard_delivery(uint32_t now);
static __inline int seated(const mission_vision_t *v)
{
    return block_is_seated(v, g_app.team != TEAM_UNSET);
}
void approach(const mission_vision_t *v, int new_frame, uint32_t age);
void begin_mouth_check(void);
void separate_blocks(const mission_vision_t *v, int new_frame, uint32_t age);
void check_seat(const mission_vision_t *v, int new_frame, uint32_t age);
void probe(const mission_vision_t *v, int new_frame, uint32_t age);
int check_position(uint32_t now);
void check_mouth(const mission_vision_t *v, int new_frame, uint32_t now);
void set_gaze(uint32_t pitch);
int delivery_ready(const mission_vision_t *v, int new_frame);
void deliver(const mission_vision_t *v, int new_frame);
void turn_away(void);
void release_and_check(const mission_vision_t *v, int new_frame, uint32_t age);
void start_low_search(void);
void recheck_jam(const char *reason);
void recheck_step(const mission_vision_t *v, int new_frame, uint32_t now, uint32_t age);
int camera_ready(uint32_t now);
void delivery_begin(void);
void finish_mission(void);
void gimbal_track_dy_on_new_frame(int32_t dy, uint32_t count);


#endif
