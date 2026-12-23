#include "drv_wifi.h"
#include "bsp_core.h"
#include "board_pins.h"

static const char *const setup[] = {
    "AT\r\n", "ATE0\r\n", "AT+CWMODE=2\r\n",
    "AT+CWSAP=\"RescueR01\",\"demo0000\",6,3\r\n",
    "AT+CIPMUX=1\r\n", "AT+CIPSERVER=1,8080\r\n"
};
enum { STEPS = sizeof(setup)/sizeof(setup[0]), TX = 1024, RX = 128,
       UART_RX = 256, UART_RX_ERROR = 256 };
enum phase { IDLE, COMMAND, RESPONSE, PROMPT, DATA, ACK, RETRY };

static struct {
    wifi_status_t stats;
    enum phase phase;
    unsigned timer, links, chunk, sent;
    const char *cmd;
    char send[24];
    char tx[TX], rx[RX];
    unsigned head, tail, in, out;
    char line[64];
    unsigned used, remaining, staged, age;
    int accept, discard;
} w;

/* Only the interrupt advances head. Only the foreground advances tail. */
static struct {
    volatile uint16_t data[UART_RX];
    volatile uint32_t head, tail, errors, overflow;
    uint32_t seen_overflow;
} uart_rx;

void wifi_init(void)
{
    mem_zero(&w, sizeof(w));
    mem_zero(&uart_rx, sizeof(uart_rx));
    w.stats.link = -1;
    gpio_config_output(WIFI_EN_PORT, WIFI_EN_PIN, 1);
    gpio_config_output(WIFI_RST_PORT, WIFI_RST_PIN, 1);
    RCC->APB1ENR |= RCC_APB1ENR_UART4EN;
    (void)RCC->APB1ENR;
    gpio_config_af(WIFI_UART_PORT, WIFI_UART_TX_PIN, WIFI_UART_AF, 1U);
    gpio_config_af(WIFI_UART_PORT, WIFI_UART_RX_PIN, WIFI_UART_AF, 1U);
    UART4->CR1 = 0U;
    UART4->CR2 = 0U;
    UART4->CR3 = 0U;
    UART4->BRR = 139U;
    UART4->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE | USART_CR1_RXNEIE;
    NVIC_EnableIRQ(UART4_IRQn);
}

void wifi_get_status(wifi_status_t *s)
{
    *s = w.stats;
    s->uart_errors = uart_rx.errors;
    s->uart_overflow = uart_rx.overflow;
    s->state = w.phase == RETRY ? "RETRY" : w.stats.step < STEPS ? "INIT" :
               s->link < 0 ? "READY" : "CLIENT";
}

void wifi_tx_byte(char c)
{
    if (w.stats.link < 0 || w.head - w.tail == TX) {
        w.stats.dropped++;
        return;
    }
    w.tx[w.head++ % TX] = c;
}

int wifi_getc_nonblock(char *out_ch)
{
    if (w.out == w.in) return 0;
    *out_ch = w.rx[w.out++ % RX];
    return 1;
}

static void clear_tx(void)
{
    w.stats.dropped += w.head - w.tail;
    w.tail = w.head;
    w.phase = IDLE;
    w.timer = 0;
}

static void select_link(void)
{
    int i;
    clear_tx();
    w.stats.dropped += w.in - w.out;
    w.out = w.in;
    w.stats.link = -1;
    for (i = 0; i <= 4; i++) {
        if (w.links & (1U << i)) {
            w.stats.link = i;
            break;
        }
    }
}

static int equal(const char *a, const char *b)
{
    while (*a && *a == *b) { a++; b++; }
    return *a == *b;
}

static void response(void)
{
    char *s = w.line;
    int id = s[0] - '0';
    if (equal(s, "ready")) {
        w.links = 0;
        select_link();
        w.stats.step = 0;
    } else if (w.stats.step == STEPS && id >= 0 && id <= 4 && s[1] == ',') {
        if (equal(s + 2, "CONNECT")) {
            w.links |= 1U << id;
            if (w.stats.link < 0) select_link();
        } else if (equal(s + 2, "CLOSED")) {
            w.links &= ~(1U << id);
            if (w.stats.link == id) select_link();
        }
    } else if (s[0] == 'b' && s[1] == 'u' && s[2] == 's' && s[3] == 'y') {
        if (w.phase == RESPONSE) {
            w.phase = RETRY;
            w.timer = 30;
        } else if (w.phase == PROMPT || w.phase == ACK) {
            w.phase = RETRY;
            w.timer = 30;
        }
    } else if (equal(s, "ERROR") || equal(s, "FAIL") || equal(s, "SEND FAIL") ||
               equal(s, "link is not valid")) {
        if (w.phase == RESPONSE) {
            w.phase = RETRY;
            w.timer = 100;
        } else if (w.stats.step == STEPS) clear_tx();
    } else if (w.phase == RESPONSE && (equal(s, "OK") || equal(s, "no change") ||
               equal(s, "ALREADY CONNECTED"))) {
        w.stats.step++;
        w.phase = IDLE;
        w.timer = 0;
    } else if (w.phase == ACK && equal(s, "SEND OK")) {
        w.tail += w.chunk;
        w.stats.tx += w.chunk;
        w.phase = IDLE;
        w.timer = 0;
    }
}

/* Reserve a whole frame. Publish only after its last byte, even across polls. */
static void header(void)
{
    unsigned i, n = 0;
    int id;
    w.discard = 1;
    if (w.used < 8 || w.line[6] != ',') return;
    id = w.line[5] - '0';
    for (i = 7; i < w.used; i++) {
        if (w.line[i] < '0' || w.line[i] > '9' || n > 6553U) return;
        n = n * 10U + (unsigned)(w.line[i] - '0');
    }
    if (n > 65535U) return;
    w.discard = 0;
    w.remaining = n;
    w.accept = id >= 0 && id <= 4 && id == w.stats.link &&
               n <= RX - (w.in - w.out);
}

static void lose_frame(void)
{
    w.stats.dropped += w.staged;
    w.staged = w.remaining = w.used = 0;
    w.discard = 1;
}

static void receive(char c)
{
    w.age = 0;
    if (w.remaining) {
        if (w.accept) w.rx[(w.in + w.staged++) % RX] = c;
        else w.stats.dropped++;
        if (--w.remaining == 0) {
            w.in += w.staged;
            w.stats.rx += w.staged;
            w.staged = 0;
        }
        return;
    }
    if (c == '>' && w.phase == PROMPT && (!w.used || w.discard)) {
        w.discard = 0;
        w.used = 0;
        w.phase = DATA;
        w.timer = 200;
        return;
    }
    if (w.discard) {
        if (c == '\n') w.discard = 0;
        return;
    }
    if (c == '\n') {
        while (w.used && (w.line[w.used - 1] == '\r' || w.line[w.used - 1] == ' ')) w.used--;
        w.line[w.used] = 0;
        if (w.used) response();
        w.used = 0;
    } else if (c == ':' && w.used >= 5 && w.line[0] == '+' &&
               w.line[1] == 'I' && w.line[2] == 'P' &&
               w.line[3] == 'D' && w.line[4] == ',') {
        header();
        w.used = 0;
    } else if (w.used == sizeof(w.line)-1 || !c) {
        lose_frame();
    } else if (w.used || c != ' ') {
        w.line[w.used++] = c;
    }
}

void UART4_IRQHandler(void)
{
    uint32_t sr = UART4->SR;
    uint32_t received, head;
    const uint32_t errors = USART_SR_ORE | USART_SR_FE | USART_SR_NE;
    if (!(sr & (USART_SR_RXNE | errors))) return;
    received = UART4->DR & 255U;
    if (sr & errors) {
        ++uart_rx.errors;
        received = UART_RX_ERROR;
    }
    head = uart_rx.head;
    if (head - uart_rx.tail >= UART_RX) {
        ++uart_rx.overflow;
        return;
    }
    uart_rx.data[head % UART_RX] = (uint16_t)received;
    uart_rx.head = head + 1U;
}

/* Parse in the foreground and service at most one TXE opportunity. */
void wifi_poll_rx(void)
{
    unsigned budget = 16;
    uint32_t received, overflow;
    while (budget--) {
        overflow = uart_rx.overflow;
        if (overflow != uart_rx.seen_overflow) {
            uart_rx.seen_overflow = overflow;
            uart_rx.tail = uart_rx.head;
            lose_frame();
        }
        if (uart_rx.tail == uart_rx.head) break;
        received = uart_rx.data[uart_rx.tail % UART_RX];
        ++uart_rx.tail;
        if (received == UART_RX_ERROR) {
            w.stats.dropped++;
            lose_frame();
        } else receive((char)received);
    }
    if (!(UART4->SR & USART_SR_TXE)) return;
    if (w.phase == COMMAND) {
        UART4->DR = (uint8_t)*w.cmd++;
        if (!*w.cmd) w.phase = w.stats.step < STEPS ? RESPONSE : PROMPT;
    } else if (w.phase == DATA) {
        UART4->DR = (uint8_t)w.tx[(w.tail + w.sent++) % TX];
        if (w.sent == w.chunk) w.phase = ACK;
    }
}

static void start_send(void)
{
    const char *prefix = "AT+CIPSEND=";
    char *p = w.send;
    unsigned n = w.head - w.tail;
    if (n > 128U) n = 128U;
    w.chunk = n;
    w.sent = 0;
    while (*prefix) *p++ = *prefix++;
    *p++ = (char)('0' + w.stats.link);
    *p++ = ',';
    if (n >= 100U) *p++ = '1';
    if (n >= 10U) *p++ = (char)('0' + n / 10U % 10U);
    *p++ = (char)('0' + n % 10U);
    *p++ = '\r';
    *p++ = '\n';
    *p = 0;
    w.cmd = w.send;
}

void wifi_poll_10ms(void)
{
    wifi_poll_rx();
    if ((w.remaining || w.used || w.discard) && ++w.age >= 50U) {
        lose_frame();
        w.discard = 0;
    }
    if (w.timer && --w.timer == 0) {
        if (w.phase == RETRY) w.phase = IDLE;
        else if (w.stats.step < STEPS) {
            w.phase = RETRY;
            w.timer = 100;
        } else {
            clear_tx();
            w.phase = RETRY;
            w.timer = 50;
        }
    }
    if (w.phase != IDLE) return;
    if (w.stats.step < STEPS) w.cmd = setup[w.stats.step];
    else if (w.stats.link >= 0 && w.head != w.tail) start_send();
    else return;
    w.phase = COMMAND;
    w.timer = 300;
}
