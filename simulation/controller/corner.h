/* Only included by the host replay. The camera controller supplies one
 * bounded differential-drive command per control tick. Never latch a command. */
#define SHOPB_HOST_REPLAY 1
#include "mission_internal.h"
static int visual_active, visual_speed, visual_turn, visual_closed;

static int visual_command(const char *command)
{
    visual_active = 0;
    if (command[0] != '@') return 0;
    visual_active = -1;
    if (!strcmp(command, "@done")) visual_active = 2;
    else if (sscanf(command, "@%d,%d,%d", &visual_speed, &visual_turn, &visual_closed) == 3 &&
             magnitude(visual_speed) + magnitude(visual_turn) <= 110 &&
             (visual_closed == 0 || visual_closed == 1)) visual_active = 1;
    return 1;
}
