#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define BSP_CORE_H
#define USART_CR1_TE 1U
#define USART_CR1_RE 2U
#define USART_CR1_UE 4U
#define USART_CR1_RXNEIE 8U
#define UART4_IRQn 52
static int irq_enabled;
#define NVIC_EnableIRQ(irq) (irq_enabled = (irq))
#define USART_SR_RXNE 1U
#define USART_SR_ORE 2U
#define USART_SR_TXE 4U
#define USART_SR_FE 8U
#define USART_SR_NE 16U
#define RCC_APB1ENR_UART4EN 8U
#define gpio_config_af(port,pin,af,pupd) ((void)0)
static int en_high, rst_high;
#define GPIOE 1
#define GPIOG 2
static void gpio_config_output(int port, unsigned pin, int high)
{
    if (port == GPIOE && pin == 2U) en_high = high;
    if (port == GPIOG && pin == 15U) rst_high = high;
}
#define mem_zero(dst,n) memset(dst,0,n)
static struct { unsigned APB1ENR; } clocks;
#define RCC (&clocks)
typedef struct { unsigned SR, DR, BRR, CR1, CR2, CR3; } registers;
static registers uart;
static unsigned pending;
static registers *read_port(void)
{
    uart.SR = pending;
    pending &= USART_SR_TXE;
    return &uart;
}
#define UART4 read_port()
#include "drv_wifi.c"

static void feed(const char *p)
{
    while (*p) {
        uart.DR = (unsigned char)*p++;
        pending = USART_SR_RXNE;
        UART4_IRQHandler();
        wifi_poll_rx();
    }
}

static void expect_tx(const char *s)
{
    while (*s) {
        uart.DR = 256;
        uart.SR = USART_SR_TXE;
        /* The first read probes RX, the second checks TXE. */
        pending = USART_SR_TXE;
        wifi_poll_rx();
        pending = 0;
        assert(uart.DR == (unsigned char)*s++);
    }
}
static void ticks(int count)
{
    while (count--) wifi_poll_10ms();
}
static void expect_rx(const char *s)
{
    char c;
    while (*s) {
        assert(wifi_getc_nonblock(&c));
        assert(c == *s++);
    }
    assert(!wifi_getc_nonblock(&c));
}

int main(void)
{
    unsigned i, drops;
    wifi_status_t status;
    wifi_init();
    assert(en_high == 1 && rst_high == 1);
    assert(uart.BRR == 139 && uart.CR1 == 15 && clocks.APB1ENR == 8);
    assert(irq_enabled == UART4_IRQn);
    ticks(1);
    expect_tx("AT\r\n");
    ticks(300);
    wifi_get_status(&status);
    assert(!strcmp(status.state,"RETRY"));
    ticks(100);
    expect_tx("AT\r\n");
    feed("OK\r\n");
    ticks(1);
    expect_tx("ATE0\r\n");
    feed("OK\r\n");
    ticks(1);
    expect_tx("AT+CWMODE=2\r\n");
    feed("no change\r\nOK\r\n");
    ticks(1);
    expect_tx("AT+CWSAP=\"RescueR01\",\"demo0000\",6,3\r\n");
    feed("OK\r\n");
    ticks(1);
    expect_tx("AT+CIPMUX=1\r\n");
    feed("OK\r\n");
    ticks(1);
    expect_tx("AT+CIPSERVER=1,8080\r\n");
    feed("ALREADY CONNECTED\r\n");
    wifi_get_status(&status);
    assert(!strcmp(status.state, "READY"));
    wifi_tx_byte('x');
    feed("OK\r\nERROR\r\nWIFI CONNECTED\r\n");
    {
        const char *notification = "0,CONNECT\r\n";
        while (*notification) {
            uart.DR = (unsigned char)*notification++;
            pending = USART_SR_RXNE;
            UART4_IRQHandler();
        }
        assert(w.stats.link == -1);
        wifi_poll_rx();
    }
    expect_rx("");
    assert(w.head == w.tail && w.stats.link == 0);
    feed("+IPD,0,3:4");
    expect_rx("");
    feed("ro+IPD,0,2:0?+IPD,4,1:d");
    expect_rx("4ro0?");
    feed("+IPD,0,0:+IPD,0,-2:4r\r\n+IPD,0,999999999999:4\r\n+IPD,0,1:w");
    expect_rx("w");
    feed("+IPD,0,129:");
    for (i=0;i<129;i++) feed("4");
    feed("+IPD,0,5:4");
    ticks(51);
    expect_rx("");
    feed("+IPD,0,3:4");
    pending = USART_SR_ORE;
    UART4_IRQHandler();
    wifi_poll_rx();
    wifi_get_status(&status);
    assert(status.uart_errors == 1 && status.uart_overflow == 0);
    feed("OK\r\n+IPD,0,1:v");
    expect_rx("v");
    drops = w.stats.dropped;
    for (i=0;i<129;i++) feed("+IPD,0,1:e");
    assert(w.stats.dropped == drops+1);
    for (i=0;i<128;i++) {
        char c;
        assert(wifi_getc_nonblock(&c) && c=='e');
    }
    expect_rx("");
    for (i=0;i<1025;i++) wifi_tx_byte('a');
    assert(w.stats.dropped == drops+2);
    ticks(1);
    expect_tx("AT+CIPSEND=0,128\r\n");
    feed("OK\r\n> ");
    ticks(1);
    assert(w.sent == 0);
    for (i=0;i<128;i++) expect_tx("a");
    feed("Recv 128 bytes\r\nSEND OK\r\n");
    assert(w.stats.tx == 128);
    ticks(1);
    expect_tx("AT+CIPSEND=0,128\r\n");
    feed("4,CONNECT\r\n0,CLOSED\r\n");
    assert(w.head == w.tail && w.stats.link == 4);
    wifi_tx_byte('b');
    ticks(1);
    expect_tx("AT+CIPSEND=4,1\r\n");
    feed("ERROR\r\n");
    assert(w.phase == IDLE && w.head == w.tail);
    wifi_tx_byte('b');
    ticks(301);
    assert(w.phase == RETRY && w.head == w.tail);
    ticks(50);
    assert(w.phase == IDLE && w.head == w.tail);
    /* Verify > is not swallowed by discard, busy backs off without drop, and \r\r\n strips cleanly. */
    wifi_tx_byte('z');
    ticks(1);
    expect_tx("AT+CIPSEND=4,1\r\n");
    feed("busy p...\r\n");
    assert(w.phase == RETRY && w.head - w.tail == 1);
    ticks(30);
    ticks(1);
    expect_tx("AT+CIPSEND=4,1\r\n");
    pending = USART_SR_ORE;
    wifi_poll_rx();
    feed("> ");
    assert(w.phase == DATA);
    expect_tx("z");
    feed("Recv 1 bytes\r\nSEND OK \r\r\n");
    assert(w.phase == IDLE && w.head == w.tail && w.stats.tx == 129);
    feed("4,CLOSED\r\nready\r\n");
    expect_rx("");
    assert(w.stats.link == -1 && !w.stats.step);
    return 0;
}
