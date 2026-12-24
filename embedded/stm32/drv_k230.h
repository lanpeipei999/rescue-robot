#ifndef DRV_K230_H
#define DRV_K230_H

#include <stdint.h>

typedef struct {
    int32_t  cls;
    int32_t  found;
    int32_t  dx;
    int32_t  dy;
    int32_t  area;
    int32_t  seq;
    uint32_t rx_tick_ms;
    uint32_t ok_cnt;
    uint32_t bad_cnt;
} vision_state_t;

enum {
    MV_TARGET = 1,
    MV_SEATED = 2,
    MV_ZONE   = 4,
    MV_INSIDE = 8,
    MV_WAIT   = 16,
    MV_OPPONENT = 32,
    MV_MULTI = 64,
    MV_CLUSTER = 128,
    MV_ENTRY = 256, /* chosen face reaches the guide, not a seat */
    MV_ZONE_NEAR = 1024,
    MV_MOUTH_EMPTY = 2048,
    MV_ZONE_CLEAR = 4096,
    MV_DROP_OK = 8192,
    MV_HAZARD = 16384,
    MV_CUT_CLEAR = 16777216, /* CUT view only, raised guard */
    MV_PICK_NEAR = 8388608, /* 32 degree PICK confirmation */
    MV_PICK = 4194304, /* dx,dy: signed lateral and forward edge in mm */
    MV_SCATTER = 2097152, /* dense cut, dy in 2 mm units */
    MV_WING = 524288, MV_OBSTRUCTED = 1048576,
    MV_DEEP = 262144,
    MV_ROW_END = 131072 /* signed dx identifies outer face, TRACK only */
};

/* Bits 15 and 16 identify the producing bay view. Obstacles and empty
 * results carry the view as well, so a mode change can be acknowledged. */
typedef enum {
    MV_VIEW_TRACK = 0, MV_VIEW_ZONE = 32768, MV_VIEW_EMPTY = 65536, MV_VIEW_DROP = 98304
} mission_vision_view_t;
enum { MV_VIEW_MASK = MV_VIEW_ZONE | MV_VIEW_EMPTY };

/* $M,session,seq,track,dx,dy,pixels,flags,zone_dx*XX; 640x480 image. */
typedef struct {
    int32_t  session;
    int32_t  seq;
    int32_t  track;
    int32_t  dx;
    int32_t  dy;
    int32_t  pixels;
    int32_t  flags;
    int32_t  zone_dx;
    mission_vision_view_t view;
    uint32_t rx_tick_ms;
    uint32_t ok_cnt;
} mission_vision_t;

/* K230 UART3 (PB10/PB11, 115200 8N1) */
void k230_init(void);
void k230_poll_rx(void);  /* Call frequently in main loop to drain USART3 */
void k230_send_cmd(const char *cmd, int32_t arg);
const vision_state_t *k230_get_state(void);
int  k230_is_fresh(void);

/* A new session has no valid measurements until ok_cnt > 0. Zero disables it. */
void k230_begin_mission(int32_t session);
const mission_vision_t *k230_get_mission(void);

#endif /* DRV_K230_H */
