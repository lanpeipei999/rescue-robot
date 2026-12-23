#ifndef DRV_WIFI_H
#define DRV_WIFI_H

#include <stdint.h>

typedef struct {
    const char *state;
    int link;
    uint32_t tx, rx, dropped, step;
    uint32_t uart_errors, uart_overflow;
} wifi_status_t;

void wifi_init(void);
void UART4_IRQHandler(void);
void wifi_poll_rx(void);
void wifi_poll_10ms(void);
void wifi_tx_byte(char c);
int wifi_getc_nonblock(char *out_ch);
void wifi_get_status(wifi_status_t *out);

#endif
