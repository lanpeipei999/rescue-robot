#ifndef MISSION_ACTIONS_H
#define MISSION_ACTIONS_H

#include "car_config.h"
#include "drv_k230.h"

/* Each step advances one control tick. The caller supplies validated camera
 * frames and owns the session, fault checks and mission transitions. */
enum {
    RELOCK_MS = 1500, CONFIRM_FRAMES = 3,
    SEARCH_LIMIT_MS = 24000, APPROACH_LIMIT_MS = 20000,
    SEARCH_WAIT_MS = 1200,
    SCAN_PITCH_MS = 8500,
    NEAR_LIMIT_MM = 220,
    SCAN_RPM = 38, PIVOT_MAX_RPM = 28, CREEP_RPM = 22, GUIDE_SETTLE_MS = 160,
    PAIR_PUSH_RPM = 18,
    PAIR_PUSH_MM = 80,
    MOUTH_APPROACH_RPM = 18, MOUTH_CLOSE_PITCH_US = 2150U, MOUTH_VISIBLE_PX = 12000,
    CLUSTER_SCAN_PITCH_US = 2200, CLUSTER_SCAN_ALT_US = 1700,
    MOUTH_MIN_PITCH_US = 2180U
};

typedef struct {
    uint32_t gaze_us, gaze_ms;
    int gaze_settling;
} mission_view_t;

typedef struct {
    uint32_t pitch_us, empty_since_ms, wait_since_ms, cluster_frames;
    int waiting, quick_scan;
} low_scan_action_t;

typedef enum {
    SCAN_RUNNING, SCAN_TARGET, SCAN_CLUSTER, SCAN_TIMEOUT, SCAN_DIPPED, SCAN_PITCH_CHANGED
} low_scan_result_t;

typedef struct {
    mission_view_t view;
    uint32_t gimbal_frame, evidence, misses, multi_frames;
    uint32_t front_start, lost_ms;
    int near, inspecting, lost, close_seen, front_push, search_side;
} approach_action_t;

typedef enum {
    APPROACH_RUNNING, APPROACH_SEATED, APPROACH_PAIR_AT_MOUTH, APPROACH_PAIR_IN_GUIDE,
    APPROACH_TIMEOUT, APPROACH_LOCK_EXPIRED, APPROACH_TRAVEL_LIMIT,
    APPROACH_PAIR_LIMIT, APPROACH_PAIR_LOST
} approach_result_t;

typedef struct {
    int32_t rpm, yaw_tdeg, distance_mm, reverse_limit_mm;
} push_action_t;

typedef enum { PUSH_RUNNING, PUSH_WAITING, PUSH_REACHED, PUSH_REVERSED } push_result_t;

void low_scan_start(low_scan_action_t *scan, uint32_t pitch_us);
low_scan_result_t low_scan_step(low_scan_action_t *scan, const mission_vision_t *v,
                               int new_frame, uint32_t age, int search_dir, int allow_dip);
void approach_start(approach_action_t *action);
void approach_clear_evidence(approach_action_t *action);
approach_result_t approach_step(approach_action_t *action, const mission_vision_t *v,
                                int new_frame, uint32_t age, int open_guides);
/* Travel is relative to the caller's odometry origin. At the distance limit
 * the wheels stop while the caller waits for completion evidence. */
push_result_t push_step(const push_action_t *push, int finish_confirmed);

int guide_alignment(const mission_vision_t *v, int open_guides);
int block_is_seated(const mission_vision_t *v, int open_guides);
int settle_view(mission_view_t *view, int near_view, uint32_t now, int32_t session);
uint32_t follow_gimbal(int32_t dy, uint32_t count, uint32_t *last_count, uint32_t down_limit_us);

static __inline int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static __inline int32_t vision_dx_to_turn_rpm(int32_t dx)
{
    int32_t turn;
    if (dx > -VISION_DX_DEADBAND_PX && dx < VISION_DX_DEADBAND_PX) {
        return 0;
    }
    turn = -(dx * VISION_TURN_NUM) / VISION_TURN_DEN;
    return clamp_i32(turn, -VISION_TURN_MAX_RPM, VISION_TURN_MAX_RPM);
}

static __inline int magnitude(int n)
{
    return n < 0 ? -n : n;
}

static __inline int pivot(int32_t dx)
{
    int turn = vision_dx_to_turn_rpm(dx);
    if (turn == 0) return 0;
    if (magnitude(turn) < CREEP_RPM) return turn < 0 ? -CREEP_RPM : CREEP_RPM;
    return clamp_i32(turn, -PIVOT_MAX_RPM, PIVOT_MAX_RPM);
}

#endif
