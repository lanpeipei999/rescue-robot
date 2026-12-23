/* Host-only USART3 registers and clock. Include the same driver that Keil builds. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define BSP_CORE_H
#define GPIOB 0
#define USART_CR1_TE 1U
#define USART_CR1_RE 2U
#define USART_CR1_UE 4U
#define USART_SR_RXNE 1U
#define USART_SR_ORE 2U

typedef struct { unsigned int CR1, BRR, SR, DR; } mock_port_t;
static mock_port_t port;
static unsigned int pending;
static uint32_t tick;
static char reply[128];
static size_t reply_len;

/* Simulate one byte available to the first status read of k230_poll_rx(). */
static mock_port_t *mock_port(void)
{
    port.SR = pending;
    pending = 0;
    return &port;
}

#define USART3 mock_port()
#define gpio_config_af(port, pin, af, pupd) ((void)0)
#define mem_zero(dst, size) memset((dst), 0, (size))

static uint32_t hal_millis(void) { return tick; }

static void uart_putc_raw(mock_port_t *uart, char ch)
{
    assert(uart == &port && reply_len + 1 < sizeof(reply));
    reply[reply_len++] = ch;
    reply[reply_len] = '\0';
}

#include "drv_k230.c"

static void feed(const char *wire)
{
    while (*wire) {
        port.DR = (unsigned char)*wire++;
        pending = USART_SR_RXNE;
        k230_poll_rx();
    }
}
