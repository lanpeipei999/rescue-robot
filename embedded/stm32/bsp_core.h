#ifndef BSP_CORE_H
#define BSP_CORE_H

#include <stdint.h>
#if defined(SERVO_USE_LEGACY_DEVICE_HEADER)
#include "stm32f4xx.h"
#else
#include "stm32f407xx.h"
#endif

enum { BSP_HSI_HZ = 16000000U };

/* Memory & GPIO utilities */
void mem_zero(void *dst, uint32_t n);
void gpio_write(GPIO_TypeDef *port, uint32_t pin, int high);
void gpio_config_output(GPIO_TypeDef *port, uint32_t pin, int init_high);
void gpio_config_od(GPIO_TypeDef *port, uint32_t pin);
void gpio_config_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af, uint32_t pupd);

/* Core init & 10 ms timebase */
void hal_init_core(void);
void hal_wait_10ms(void);
uint32_t hal_millis(void);

/* UI: LEDs, Buzzer, Buttons */
void hal_led_set(uint32_t pin, int on);
void hal_buzzer_beep_ms(uint32_t ms);
void hal_ui_poll_10ms(int *key1_pressed, int *key2_pressed);

/* PC Debug UART1 (PA9/PA10, 115200 8N1) */
void dbg_putc(char c);
void dbg_puts(const char *s);
void dbg_put_i32(int32_t v);
void dbg_put_tenths(int32_t v, int force_plus);
int  dbg_getc_nonblock(char *out_ch);

/* Shared UART TX primitive. USART1 waits also service USART3 RX. */
void uart_putc_raw(USART_TypeDef *u, char c);

#endif /* BSP_CORE_H */
