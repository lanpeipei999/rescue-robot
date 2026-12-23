/*
 * F407 <-> K230 Bidirectional UART Protocol Test (USART3 PB10/PB11 <-> USART1 PA9/PA10 PC)
 *
 * Protocol (115200 8N1, ASCII NMEA-style with 2-hex XOR checksum):
 *   K230 -> F407: $V,<cls>,<found>,<dx>,<dy>,<area>,<seq>*<CS>\n
 *   F407 -> K230: $C,ACK,<seq>*<CS>\n   (or $C,PING,<cnt>*<CS>\n on KEY1 press)
 *
 * Hardware setup on Batianhu V2:
 *   1) REMOVE RS-232 (USART3) jumpers AND ESP8266 (PB10/PB11/3V3) jumpers!
 *   2) Connect K230 4P PH2.0 UART (while K230 is powered by PC Type-C):
 *        K230 TX  -> F407 PB11 (USART3_RX)
 *        K230 RX  -> F407 PB10 (USART3_TX)
 *        K230 GND -> F407 GND
 *        K230 5V  -> LEAVE DISCONNECTED while Type-C is plugged into PC!
 *
 * LEDs:
 *   - Blue (PF8):  toggles on every valid checksummed packet from K230
 *   - Green (PF7): ON when target found (found >= 1), OFF when no target
 *   - Red (PF6):   flashes briefly on checksum/format error, or if link timed out (>2 s)
 */
#include <stdint.h>
#if defined(SERVO_USE_LEGACY_DEVICE_HEADER)
#include "stm32f4xx.h"
#else
#include "stm32f407xx.h"
#endif

#include "board_pins.h"

enum {
    HSI_HZ         = 16000000U,
    TICK_MS        = 10U,
    RX_BUF_MAX     = 96U,
    LINK_TIMEOUT_T = 200U /* 200 * 10 ms = 2.0 s */
};

void Reset_Handler(void);

static void Fault_Handler(void)
{
    for (;;) {
        __NOP();
    }
}

__attribute__((used, section("RESET"), aligned(512)))
const uintptr_t vector_table[16] = {
    SRAM1_BASE + 128U * 1024U,
    (uintptr_t)Reset_Handler,
    [2] = (uintptr_t)Fault_Handler,
    [3] = (uintptr_t)Fault_Handler,
    [4] = (uintptr_t)Fault_Handler,
    [5] = (uintptr_t)Fault_Handler,
    [6] = (uintptr_t)Fault_Handler
};

static void gpio_write(GPIO_TypeDef *port, uint32_t pin, int high)
{
#if defined(SERVO_USE_LEGACY_DEVICE_HEADER)
    if (high) {
        port->BSRRL = (uint16_t)(1U << pin);
    } else {
        port->BSRRH = (uint16_t)(1U << pin);
    }
#else
    port->BSRR = high ? (1U << pin) : (1U << (pin + 16U));
#endif
}

static void gpio_config_output(GPIO_TypeDef *port, uint32_t pin, int init_high)
{
    gpio_write(port, pin, init_high);
    port->OTYPER &= ~(1U << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
    port->PUPDR &= ~(3U << (pin * 2U));
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
}

static void gpio_config_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af, uint32_t pupd)
{
    uint32_t reg_idx = pin >> 3U;
    uint32_t shift = (pin & 7U) * 4U;
    port->AFR[reg_idx] = (port->AFR[reg_idx] & ~(0xFU << shift)) | ((af & 0xFU) << shift);
    port->OTYPER &= ~(1U << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
    port->PUPDR = (port->PUPDR & ~(3U << (pin * 2U))) | ((pupd & 3U) << (pin * 2U));
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
}

static void led_set(uint32_t pin, int on)
{
    gpio_write(LED_PORT, pin, on ? 0 : 1);
}

static int key1_down(void)
{
    return (KEY1_PORT->IDR & (1U << KEY1_PIN)) != 0U;
}

static void uart_putc(USART_TypeDef *u, char c)
{
    while ((u->SR & USART_SR_TXE) == 0U) {
    }
    u->DR = (uint16_t)(uint8_t)c;
}

static void uart_puts(USART_TypeDef *u, const char *s)
{
    while (*s != '\0') {
        uart_putc(u, *s++);
    }
}

static void uart_put_i32(USART_TypeDef *u, int32_t v)
{
    char buf[12];
    int idx = 0;
    uint32_t uv;
    if (v < 0) {
        uart_putc(u, '-');
        uv = (uint32_t)(-(v + 1)) + 1U;
    } else {
        uv = (uint32_t)v;
    }
    if (uv == 0U) {
        uart_putc(u, '0');
        return;
    }
    while (uv > 0U) {
        buf[idx++] = (char)('0' + (uv % 10U));
        uv /= 10U;
    }
    while (idx > 0) {
        uart_putc(u, buf[--idx]);
    }
}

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

/* Send $<body>*<CS>\n over USART3 (to K230) */
static void k230_send_frame(const char *cmd, int32_t arg)
{
    char body[40];
    int pos = 0;
    const char *p;
    char num[12];
    int nidx = 0;
    uint32_t uv;
    uint8_t cs = 0U;
    int i;

    body[pos++] = 'C';
    body[pos++] = ',';
    p = cmd;
    while (*p != '\0' && pos < 20) {
        body[pos++] = *p++;
    }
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
        while (nidx > 0 && pos < 36) {
            body[pos++] = num[--nidx];
        }
    }
    body[pos] = '\0';

    for (i = 0; i < pos; i++) {
        cs ^= (uint8_t)body[i];
    }

    uart_putc(USART3, '$');
    uart_puts(USART3, body);
    uart_putc(USART3, '*');
    uart_putc(USART3, hex_char(cs >> 4U));
    uart_putc(USART3, hex_char(cs));
    uart_putc(USART3, '\n');
}

/* Parse signed integer advancing pointer past comma/end; returns 1 on success */
static int parse_next_i32(const char **pp, int32_t *out)
{
    const char *p = *pp;
    int neg = 0;
    int32_t val = 0;
    int digits = 0;

    if (*p == '+') {
        p++;
    } else if (*p == '-') {
        neg = 1;
        p++;
    }
    while (*p >= '0' && *p <= '9') {
        val = val * 10 + (int32_t)(*p - '0');
        p++;
        digits++;
    }
    if (digits == 0) {
        return 0;
    }
    if (*p == ',') {
        p++;
    }
    *pp = p;
    *out = neg ? -val : val;
    return 1;
}

typedef struct {
    int32_t cls;
    int32_t found;
    int32_t dx;
    int32_t dy;
    int32_t area;
    int32_t seq;
} vision_pkt_t;

/* Verify $V,cls,found,dx,dy,area,seq*CS */
static int parse_vision_line(const char *line, vision_pkt_t *pkt)
{
    const char *star = 0;
    const char *p;
    uint8_t cs = 0U;
    int h1, h2;

    if (line[0] != '$' || line[1] != 'V' || line[2] != ',') {
        return 0;
    }
    for (p = line + 1; *p != '\0'; p++) {
        if (*p == '*') {
            star = p;
            break;
        }
        cs ^= (uint8_t)(*p);
    }
    if (star == 0 || star[1] == '\0' || star[2] == '\0') {
        return 0;
    }
    h1 = hex_val(star[1]);
    h2 = hex_val(star[2]);
    if (h1 < 0 || h2 < 0 || (uint8_t)((h1 << 4) | h2) != cs) {
        return 0;
    }

    p = line + 3;
    if (!parse_next_i32(&p, &pkt->cls))   return 0;
    if (!parse_next_i32(&p, &pkt->found)) return 0;
    if (!parse_next_i32(&p, &pkt->dx))    return 0;
    if (!parse_next_i32(&p, &pkt->dy))    return 0;
    if (!parse_next_i32(&p, &pkt->area))  return 0;
    if (!parse_next_i32(&p, &pkt->seq))   return 0;
    return 1;
}

void Reset_Handler(void)
{
    char rx_buf[RX_BUF_MAX];
    uint32_t rx_len = 0U;
    int in_frame = 0;
    uint32_t ok_cnt = 0U;
    uint32_t bad_cnt = 0U;
    uint32_t raw_bytes = 0U;
    uint32_t ping_cnt = 0U;
    uint32_t ticks = 0U;
    uint32_t last_rx_tick = 0U;
    int blue_state = 0;
    int key1_prev = 0;
    uint32_t key1_hold = 0U;

    __disable_irq();
    SCB->VTOR = FLASH_BASE;
    __DSB();
    __ISB();

    /* HSI 16 MHz */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
    }
    RCC->CFGR &= ~RCC_CFGR_SW;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {
    }
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN |
                    RCC_AHB1ENR_GPIOFEN | RCC_AHB1ENR_GPIOGEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN | RCC_APB1ENR_TIM6EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;
    (void)RCC->APB1ENR;

    /* 1. Safety locks: SRAM CS, Flash CS HIGH; motor STBY LOW */
    gpio_config_output(SRAM_CS_PORT, SRAM_CS_PIN, 1);
    gpio_config_output(FLASH_CS_PORT, FLASH_CS_PIN, 1);
    gpio_config_output(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);

    /* 2. RGB LEDs off & KEY1 pull-down */
    gpio_config_output(LED_PORT, LED_R_PIN, 1);
    gpio_config_output(LED_PORT, LED_G_PIN, 1);
    gpio_config_output(LED_PORT, LED_B_PIN, 1);
    KEY1_PORT->MODER &= ~(3U << (KEY1_PIN * 2U));
    KEY1_PORT->PUPDR = (KEY1_PORT->PUPDR & ~(3U << (KEY1_PIN * 2U))) | (2U << (KEY1_PIN * 2U));

    /* 3. USART1 (PA9 TX / PA10 RX) -> PC CH340 @ 115200 8N1 */
    gpio_config_af(DBG_UART_PORT, DBG_UART_TX_PIN, DBG_UART_AF, 1U);
    gpio_config_af(DBG_UART_PORT, DBG_UART_RX_PIN, DBG_UART_AF, 1U);
    USART1->CR1 = 0U;
    USART1->BRR = 139U;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    /* 4. USART3 (PB10 TX / PB11 RX) -> K230 @ 115200 8N1 */
    gpio_config_af(K230_UART_PORT, K230_UART_TX_PIN, K230_UART_AF, 1U);
    gpio_config_af(K230_UART_PORT, K230_UART_RX_PIN, K230_UART_AF, 1U);
    USART3->CR1 = 0U;
    USART3->BRR = 139U;
    USART3->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    /* 5. TIM6 10 ms tick */
    TIM6->CR1 = TIM_CR1_ARPE;
    TIM6->PSC = (HSI_HZ / 1000000U) - 1U;
    TIM6->ARR = (TICK_MS * 1000U) - 1U;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0U;
    TIM6->CR1 |= TIM_CR1_CEN;

    uart_puts(USART1, "\r\n=== F407 <-> K230 USART3 Bridge Ready (115200 8N1) ===\r\n");
    uart_puts(USART1, "PB10(TX)->K230_RX | PB11(RX)<-K230_TX | Remove RS232 & ESP8266 jumpers!\r\n");
    uart_puts(USART1, "Press KEY1 (or send 'p' on PC) to ping K230.\r\n");

    for (;;) {
        /* Poll USART3 (from K230) continuously so we never miss bytes */
        uint32_t sr3 = USART3->SR;
        if ((sr3 & (USART_SR_RXNE | USART_SR_ORE)) != 0U) {
            char ch = (char)(USART3->DR & 0xFFU);
            raw_bytes++;
            if (ch == '$') {
                in_frame = 1;
                rx_len = 0U;
                rx_buf[rx_len++] = ch;
            } else if (in_frame) {
                if (ch == '\r' || ch == '\n') {
                    vision_pkt_t pkt;
                    rx_buf[rx_len] = '\0';
                    in_frame = 0;
                    if (parse_vision_line(rx_buf, &pkt)) {
                        ok_cnt++;
                        last_rx_tick = ticks;
                        blue_state = !blue_state;
                        led_set(LED_B_PIN, blue_state);
                        led_set(LED_G_PIN, (pkt.found > 0) ? 1 : 0);
                        led_set(LED_R_PIN, 0);

                        /* Echo ACK back to K230 */
                        k230_send_frame("ACK", pkt.seq);

                        /* Forward parsed result to PC COM port */
                        uart_puts(USART1, "[K230 OK #");
                        uart_put_i32(USART1, pkt.seq);
                        uart_puts(USART1, "] cls=");
                        uart_put_i32(USART1, pkt.cls);
                        uart_puts(USART1, " found=");
                        uart_put_i32(USART1, pkt.found);
                        uart_puts(USART1, " dx=");
                        uart_put_i32(USART1, pkt.dx);
                        uart_puts(USART1, " dy=");
                        uart_put_i32(USART1, pkt.dy);
                        uart_puts(USART1, " area=");
                        uart_put_i32(USART1, pkt.area);
                        uart_puts(USART1, " (ok=");
                        uart_put_i32(USART1, (int32_t)ok_cnt);
                        uart_puts(USART1, " bad=");
                        uart_put_i32(USART1, (int32_t)bad_cnt);
                        uart_puts(USART1, ")\r\n");
                    } else if (rx_len > 1U) {
                        bad_cnt++;
                        led_set(LED_R_PIN, 1);
                        uart_puts(USART1, "[K230 BAD] raw=");
                        uart_puts(USART1, rx_buf);
                        uart_puts(USART1, "\r\n");
                    }
                    rx_len = 0U;
                } else if (rx_len < (RX_BUF_MAX - 1U)) {
                    rx_buf[rx_len++] = ch;
                } else {
                    in_frame = 0;
                    rx_len = 0U;
                    bad_cnt++;
                }
            }
        }

        /* Poll PC USART1 for manual ping command ('p') */
        if ((USART1->SR & USART_SR_RXNE) != 0U) {
            char pc_ch = (char)(USART1->DR & 0xFFU);
            if (pc_ch == 'p' || pc_ch == 'P') {
                ping_cnt++;
                k230_send_frame("PING", (int32_t)ping_cnt);
                uart_puts(USART1, "[F407->K230] Sent PING #");
                uart_put_i32(USART1, (int32_t)ping_cnt);
                uart_puts(USART1, "\r\n");
            }
        }

        /* 10 ms housekeeping tick */
        if ((TIM6->SR & TIM_SR_UIF) != 0U) {
            TIM6->SR = ~TIM_SR_UIF;
            ticks++;

            /* Debounced KEY1 -> send PING to K230 */
            if (key1_down()) {
                if (key1_hold < 10U) key1_hold++;
                if (key1_hold == 4U && !key1_prev) {
                    key1_prev = 1;
                    ping_cnt++;
                    k230_send_frame("PING", (int32_t)ping_cnt);
                    uart_puts(USART1, "[F407->K230 KEY1] Sent PING #");
                    uart_put_i32(USART1, (int32_t)ping_cnt);
                    uart_puts(USART1, "\r\n");
                }
            } else {
                key1_hold = 0U;
                key1_prev = 0;
            }

            /* Link heartbeat every 2.0 s when waiting for K230 */
            if ((ticks - last_rx_tick) >= LINK_TIMEOUT_T) {
                led_set(LED_G_PIN, 0);
                led_set(LED_R_PIN, ((ticks / 50U) & 1U) ? 1 : 0);
                if ((ticks % 200U) == 0U) {
                    uart_puts(USART1, "[WAIT K230] ok=");
                    uart_put_i32(USART1, (int32_t)ok_cnt);
                    uart_puts(USART1, " bad=");
                    uart_put_i32(USART1, (int32_t)bad_cnt);
                    uart_puts(USART1, " raw_bytes=");
                    uart_put_i32(USART1, (int32_t)raw_bytes);
                    uart_puts(USART1, "\r\n");
                }
            }
        }
    }
}
