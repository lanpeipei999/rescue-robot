#ifndef MISSION_CTRL_H
#define MISSION_CTRL_H

#include <stdint.h>

typedef enum {
    MODE_IDLE = 0,
    MODE_VISION_TRACK = 1,
    MODE_HEADING_HOLD = 2,
    MODE_TURN_90 = 3,
    MODE_AUTO_MISSION = 4
} robot_mode_t;

typedef enum {
    MS_SEARCH_GREEN,
    MS_ALIGN_APPROACH,
    MS_VERIFY_SEAT,
    MS_PROBE,
    MS_RETRY_BACKOFF,
    MS_ALIGN_DELIVERY,
    MS_FIND_ZONE,
    MS_ESCORT_PUSH,
    MS_RELEASE_BACKOFF,
    MS_VERIFY_DELIVERY,
    MS_UNSTICK,
    MS_RELOCATE,
    MS_TURN_AWAY,
    MS_DONE,
    MS_HOLD,
    MS_SEPARATE, MS_TILT_ESCAPE, MS_BREAK_CLUSTER, MS_CHECK_MOUTH
} mission_step_t;

/* No color selected: deliver along the launch heading. */
typedef enum { TEAM_UNSET, TEAM_RED, TEAM_BLUE } team_t;

typedef struct {
    robot_mode_t   mode;
    mission_step_t mstep;
    team_t         team;
    int32_t        hold_yaw_tdeg;
    int32_t        turn_target_tdeg;
    uint32_t       step_start_ms;
    uint32_t       mission_start_ms;
    uint32_t       team_selected_ms;
    int            second_beep;
    uint32_t       vision_last_seen_ms;
    uint32_t       last_gimbal_ok_cnt;
    int            gimbal_track_en;
} app_ctx_t;

void mission_init(void);
void mission_handle_keys(int key1, int key2);
void mission_select_team(team_t team);
void mission_idle_leds(uint32_t tick10);
uint32_t mission_delivered(void);
const char *mission_step_name(void);
int mission_is_fresh(void);
void mission_enter_mode(robot_mode_t next);
void mission_toggle_gimbal_track(void);
void mission_step_20ms(void);
const app_ctx_t *mission_get_ctx(void);
const char *mission_mode_name(robot_mode_t mode);

#endif /* MISSION_CTRL_H */
