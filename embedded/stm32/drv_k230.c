/* USART3 vision frames and XOR-checked replies. */
#include "drv_k230.h"
#include "bsp_core.h"
#include "board_pins.h"
#include "car_config.h"

enum { K230_RX_BUF_MAX = 96U };

typedef struct {
    char           rx_buf[K230_RX_BUF_MAX];
    uint32_t       rx_len;
    int            in_frame;
    vision_state_t st;
    mission_vision_t mission;
} k230_ctx_t;

static k230_ctx_t g_k230;

static int hex_val(char c)
{
    if (c >= '0' && c <= '9') return (int)(c - '0');
    if (c >= 'A' && c <= 'F') return (int)(c - 'A' + 10);
    if (c >= 'a' && c <= 'f') return (int)(c - 'a' + 10);
    return -1;
}

static char hex_char(uint8_t n)
{
    n &= 0x0FU;
    return (n < 10U) ? (char)('0' + n) : (char)('A' + (n - 10U));
}

static int parse_next_i32(const char **pp, char separator, int32_t *out)
{
    const char *p = *pp;
    int neg = (*p == '-');
    uint32_t val = 0;
    uint32_t limit = (uint32_t)INT32_MAX + (uint32_t)neg;

    if (neg || *p == '+') p++;
    if (*p < '0' || *p > '9') return 0;
    while (*p >= '0' && *p <= '9') {
        uint32_t digit = (uint32_t)(*p - '0');
        if (val > (limit - digit) / 10U) return 0;
        val = val * 10U + digit;
        p++;
    }
    if (*p != separator) return 0;
    *pp = p + 1;
    if (val > (uint32_t)INT32_MAX) *out = INT32_MIN;
    else *out = neg ? -(int32_t)val : (int32_t)val;
    return 1;
}

void k230_init(void)
{
    mem_zero(&g_k230, sizeof(g_k230));
    gpio_config_af(K230_UART_PORT, K230_UART_TX_PIN, K230_UART_AF, 1U);
    gpio_config_af(K230_UART_PORT, K230_UART_RX_PIN, K230_UART_AF, 1U);
    USART3->CR1 = 0U;
    USART3->BRR = 139U; /* 16 MHz / 115200 */
    USART3->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

void k230_send_cmd(const char *cmd, int32_t arg)
{
    char body[40];
    char num[12];
    int pos = 0, nidx = 0, i;
    const char *p = cmd;
    uint32_t uv;
    uint8_t cs = 0U;

    body[pos++] = 'C';
    body[pos++] = ',';
    while (*p != '\0' && pos < 20) body[pos++] = *p++;
    body[pos++] = ',';
    if (arg < 0) {
        body[pos++] = '-';
        uv = (uint32_t)(-(arg + 1)) + 1U;
    } else {
        uv = (uint32_t)arg;
    }
    if (uv == 0U) {
        body[pos++] = '0';
    } else {
        while (uv > 0U) {
            num[nidx++] = (char)('0' + (uv % 10U));
            uv /= 10U;
        }
        while (nidx > 0 && pos < 36) body[pos++] = num[--nidx];
    }
    body[pos] = '\0';

    for (i = 0; i < pos; i++) cs ^= (uint8_t)body[i];

    uart_putc_raw(USART3, '$');
    for (i = 0; i < pos; i++) uart_putc_raw(USART3, body[i]);
    uart_putc_raw(USART3, '*');
    uart_putc_raw(USART3, hex_char(cs >> 4U));
    uart_putc_raw(USART3, hex_char(cs));
    uart_putc_raw(USART3, '\n');
}

static int parse_fields(const char *line, uint32_t len, int32_t *fields, uint32_t count)
{
    const char *star;
    const char *p;
    uint32_t i;
    uint8_t cs = 0U;
    int h1, h2;

    if (len < 7U || line[0] != '$' || line[2] != ',') return 0;
    star = line + len - 3U;
    if (*star != '*') return 0;
    for (p = line + 1; p < star; p++) cs ^= (uint8_t)*p;
    h1 = hex_val(star[1]);
    h2 = hex_val(star[2]);
    if (h1 < 0 || h2 < 0 || (uint8_t)((h1 << 4) | h2) != cs) return 0;

    p = line + 3;
    for (i = 0; i < count; i++) {
        char separator = (i + 1U == count) ? '*' : ',';
        if (!parse_next_i32(&p, separator, &fields[i])) return 0;
    }
    return p == star + 1;
}

void k230_begin_mission(int32_t session)
{
    mem_zero(&g_k230.mission, sizeof(g_k230.mission));
    if (session > 0) g_k230.mission.session = session;
    if (g_k230.in_frame && g_k230.rx_len >= 2U && g_k230.rx_buf[1] == 'M') {
        g_k230.in_frame = 0;
        g_k230.rx_len = 0U;
    }
}

const mission_vision_t *k230_get_mission(void) { return &g_k230.mission; }

static void accept_mission(const int32_t *fields)
{
    mission_vision_t *out = &g_k230.mission;
    int32_t session = fields[0], seq = fields[1], track = fields[2];
    int32_t dx = fields[3], dy = fields[4], pixels = fields[5];
    int32_t flags = fields[6] & ~MV_VIEW_MASK, zone_dx = fields[7];
    mission_vision_view_t view = (mission_vision_view_t)(fields[6] & MV_VIEW_MASK);

    if (session <= 0 || session != out->session || seq < 0 || seq >= 10000) return;
    if (out->ok_cnt != 0U) {
        int32_t delta = (seq - out->seq + 10000) % 10000;
        if (delta == 0 || delta >= 5000) return;
    }
    if (track != 0 && track != 1) return;
    if (flags & MV_CUT_CLEAR) {
        if (flags != MV_CUT_CLEAR || track || view != MV_VIEW_TRACK || dx || dy || pixels || zone_dx) return;
    } else if (flags & MV_PICK) {
        if ((flags & ~MV_PICK_NEAR) != (MV_TARGET | MV_PICK) || !track || view != MV_VIEW_TRACK ||
            dx < -300 || dx > 300 || dy < 45 || dy > 650 || pixels < 220) return;
    } else if (flags & MV_DEEP) {
        if (flags != (MV_TARGET | MV_SEATED | MV_DEEP) || view != MV_VIEW_TRACK ||
            dx < -48 || dx > 48 || dy < -95 || dy > 90 || pixels < 11500) return;
        if (pixels > 24000 && dy < 5) {
            if (dy < -84 || pixels < 25000 || pixels > 46000 || dx < -42 || dx > 42) return;
        } else if (pixels > 24000 && (pixels < 35000 || pixels > 53000 ||
                               dx < -32 || dx > 32 || dy < 5 || dy > 85)) return;
    } else
    if (flags & ~(MV_TARGET | MV_SEATED | MV_ZONE | MV_INSIDE | MV_WAIT | MV_OPPONENT | MV_MULTI | MV_CLUSTER | MV_ENTRY |
                  MV_ZONE_NEAR | MV_MOUTH_EMPTY | MV_ZONE_CLEAR | MV_DROP_OK | MV_HAZARD | MV_ROW_END | MV_WING | MV_OBSTRUCTED | MV_SCATTER)) return;
    if ((flags & MV_SCATTER) && (flags != (MV_CLUSTER | MV_SCATTER) ||
        view != MV_VIEW_TRACK || (dy > -65 && dy < 65) || dy > 375 || dy < -375 || pixels < 240)) return;
    if ((flags & MV_ROW_END) && (flags != (MV_TARGET | MV_ROW_END) ||
        view != MV_VIEW_TRACK || dx < -80 || dx > 80 || (dx > -16 && dx < 16))) return;
    if (view != MV_VIEW_TRACK) {
        int32_t allowed = MV_OPPONENT | MV_HAZARD;
        if (view == MV_VIEW_ZONE) allowed |= MV_ZONE | MV_ZONE_NEAR | MV_ZONE_CLEAR;
        else if (view == MV_VIEW_EMPTY) allowed |= MV_MOUTH_EMPTY;
        else allowed |= MV_ZONE | MV_DROP_OK;
        if (track || (flags & ~allowed)) return;
    }
    if ((flags & MV_HAZARD) && flags != MV_HAZARD) return;
    if ((flags & (MV_ZONE_NEAR | MV_MOUTH_EMPTY | MV_ZONE_CLEAR | MV_DROP_OK)) &&
        (track || (flags & (MV_TARGET | MV_SEATED | MV_WAIT | MV_MULTI | MV_CLUSTER |
                            MV_ENTRY | MV_INSIDE | MV_OPPONENT)))) return;
    if ((flags & (MV_ZONE_NEAR | MV_ZONE_CLEAR | MV_DROP_OK)) && !(flags & MV_ZONE)) return;
    if ((flags & MV_ZONE_NEAR) && !(flags & MV_ZONE_CLEAR)) return;
    if ((flags & MV_MOUTH_EMPTY) && flags != MV_MOUTH_EMPTY) return;
    if ((flags & MV_DROP_OK) && flags != (MV_ZONE | MV_DROP_OK)) return;
    if ((flags & MV_ENTRY) && (flags & (MV_TARGET | MV_MULTI)) != (MV_TARGET | MV_MULTI)) return;
    if ((flags & MV_MULTI) && (!track || (flags & MV_SEATED) ||
        (!(flags & MV_WAIT) && !(flags & MV_TARGET)))) return;
    if (zone_dx < -320 || zone_dx >= 320) return;
    if (!(flags & MV_ZONE) && (zone_dx != 0 || (flags & MV_INSIDE))) return;
    if (flags == MV_HAZARD && dx) {
        if (track || view != MV_VIEW_TRACK || (dx != -1 && dx != 1) ||
            dy < 200 || dy > 310 || pixels) return;
    } else if (flags == (MV_WAIT | MV_MULTI)) {
        /* Optional side hint for release and reacquisition, never a target. */
        if (!track || view != MV_VIEW_TRACK || dx < -1 || dx > 1 || dy || pixels) return;
    } else if (flags & (MV_WING | MV_OBSTRUCTED)) {
        if (!track || view != MV_VIEW_TRACK) return;
        if (flags == MV_WING) {
            if (dx < -95 || dx > 95 || dy < 40 || dy > 405 || pixels < 350 || pixels > 307200) return;
        } else if (flags != MV_OBSTRUCTED || dx < -1 || dx > 1 || dy || pixels) return;
    } else if (flags & MV_CLUSTER) {
        if (track || (flags & (MV_TARGET | MV_SEATED | MV_INSIDE | MV_WAIT | MV_MULTI)) ||
            dx < -320 || dx >= 320 || (!(flags & MV_SCATTER) && (dy < -240 || dy >= 240)) ||
            pixels < 1 || pixels > 640 * 480) return;
    } else if (!(flags & MV_TARGET)) {
        /* A raised camera can see either bay while the guide is out of view. */
        if (track && !(flags & MV_WAIT)) return;
        if ((flags & (MV_SEATED | MV_INSIDE)) || dx != 0 || dy != 0 || pixels != 0) return;
    } else {
        if (track != 1 || (flags & MV_WAIT)) return;
        if (dx < -320 || dx >= 320 || (!(flags & MV_PICK) && (dy < -240 || dy >= 240))) return;
        if (pixels < 1 || pixels > 640 * 480) return;
    }

    out->seq = seq;
    out->track = track;
    out->dx = dx;
    out->dy = dy;
    out->pixels = pixels;
    out->flags = flags;
    out->zone_dx = zone_dx;
    out->view = view;
    out->rx_tick_ms = hal_millis();
    out->ok_cnt++;
}

static void handle_frame(const char *line, uint32_t len)
{
    int32_t fields[8];
    vision_state_t *out = &g_k230.st;

    if (len <= 1U) return;
    if (line[1] == 'M') {
        if (parse_fields(line, len, fields, 8U)) accept_mission(fields);
        return;
    }
    if (line[1] != 'V' || !parse_fields(line, len, fields, 6U)) {
        out->bad_cnt++;
        return;
    }
    if (fields[2] < -320 || fields[2] >= 320 ||
        fields[3] < -240 || fields[3] >= 240 ||
        fields[4] < 0 || fields[4] > 640 * 480) {
        out->bad_cnt++;
        return;
    }
    out->cls = fields[0];
    out->found = fields[1];
    out->dx = fields[2];
    out->dy = fields[3];
    out->area = fields[4];
    out->seq = fields[5];
    out->rx_tick_ms = hal_millis();
    out->ok_cnt++;
    k230_send_cmd("ACK", out->seq);
}

void k230_poll_rx(void)
{
    for (;;) {
        uint32_t status = USART3->SR;
        char ch;
        if (!(status & (USART_SR_RXNE | USART_SR_ORE))) return;
        ch = (char)(USART3->DR & 0xFFU);
        /* A lost byte can leave an apparently valid XOR. Wait for a new '$'. */
        if (status & USART_SR_ORE) {
            g_k230.in_frame = 0;
            g_k230.rx_len = 0U;
            continue;
        }
        if (ch == '$') {
            g_k230.in_frame = 1;
            g_k230.rx_len = 0U;
            g_k230.rx_buf[g_k230.rx_len++] = ch;
        } else if (g_k230.in_frame) {
            if (ch == '\r' || ch == '\n') {
                g_k230.rx_buf[g_k230.rx_len] = '\0';
                g_k230.in_frame = 0;
                handle_frame(g_k230.rx_buf, g_k230.rx_len);
                g_k230.rx_len = 0U;
            } else if (g_k230.rx_len < (K230_RX_BUF_MAX - 1U)) {
                g_k230.rx_buf[g_k230.rx_len++] = ch;
            } else {
                g_k230.in_frame = 0;
                g_k230.rx_len = 0U;
                if (g_k230.rx_buf[1] != 'M') g_k230.st.bad_cnt++;
            }
        }
    }
}

const vision_state_t *k230_get_state(void) { return &g_k230.st; }

int k230_is_fresh(void)
{
    if (g_k230.st.ok_cnt == 0U) return 0;
    return ((uint32_t)(hal_millis() - g_k230.st.rx_tick_ms) <= K230_LINK_TIMEOUT_MS) ? 1 : 0;
}
