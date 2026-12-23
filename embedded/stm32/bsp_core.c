/* Board startup, TIM6 timebase, local UI and USART1 debug output. */
#include "bsp_core.h"
#include "board_pins.h"
#include "drv_k230.h"
#include "drv_wifi.h"

enum { TICK_MS = 10U };

typedef struct {
    uint32_t now_ms;
    uint32_t beep_ticks;
    uint32_t k1_hold;
    uint32_t k2_hold;
    int      k1_prev;
    int      k2_prev;
} hal_sys_t;

static hal_sys_t g_sys;

void mem_zero(void *dst, uint32_t n)
{
    uint8_t *p = (uint8_t *)dst;
    while (n-- > 0U) {
        *p++ = 0U;
    }
}

void gpio_write(GPIO_TypeDef *port, uint32_t pin, int high)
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

void gpio_config_output(GPIO_TypeDef *port, uint32_t pin, int init_high)
{
    gpio_write(port, pin, init_high);
    port->OTYPER &= ~(1U << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
    port->PUPDR &= ~(3U << (pin * 2U));
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
}

void gpio_config_od(GPIO_TypeDef *port, uint32_t pin)
{
    gpio_write(port, pin, 1);
    port->OTYPER |= (1U << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
    port->PUPDR = (port->PUPDR & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (1U << (pin * 2U));
}

void gpio_config_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af, uint32_t pupd)
{
    uint32_t reg_idx = pin >> 3U;
    uint32_t shift = (pin & 7U) * 4U;
    port->AFR[reg_idx] = (port->AFR[reg_idx] & ~(0xFU << shift)) | ((af & 0xFU) << shift);
    port->OTYPER &= ~(1U << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
    port->PUPDR = (port->PUPDR & ~(3U << (pin * 2U))) | ((pupd & 3U) << (pin * 2U));
    port->MODER = (port->MODER & ~(3U << (pin * 2U))) | (2U << (pin * 2U));
}

void hal_init_core(void)
{
    mem_zero(&g_sys, sizeof(g_sys));

    /* Switch to HSI 16 MHz, AHB = APB1 = APB2 = 16 MHz */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {
    }
    RCC->CFGR &= ~RCC_CFGR_SW;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {
    }
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);

    /* Enable all needed GPIO & peripheral clocks */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN |
                    RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIODEN |
                    RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOFEN |
                    RCC_AHB1ENR_GPIOGEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN | RCC_APB2ENR_TIM8EN |
                    RCC_APB2ENR_TIM9EN | RCC_APB2ENR_USART1EN |
                    RCC_APB2ENR_ADC1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN |
                    RCC_APB1ENR_TIM4EN | RCC_APB1ENR_TIM6EN |
                    RCC_APB1ENR_USART3EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;
    (void)RCC->APB1ENR;

    /* 1. Safety locks: external SRAM & SPI Flash Hi-Z, motor STBY LOW */
    gpio_config_output(SRAM_CS_PORT, SRAM_CS_PIN, 1);
    gpio_config_output(FLASH_CS_PORT, FLASH_CS_PIN, 1);
    gpio_config_output(MOTOR_STBY_PORT, MOTOR_STBY_PIN, 0);

    /* 2. RGB LEDs off (active LOW), Buzzer off (active HIGH), KEY1/KEY2 pull-down */
    gpio_config_output(LED_PORT, LED_R_PIN, 1);
    gpio_config_output(LED_PORT, LED_G_PIN, 1);
    gpio_config_output(LED_PORT, LED_B_PIN, 1);
    gpio_config_output(BUZZER_PORT, BUZZER_PIN, 0);

    KEY1_PORT->MODER &= ~(3U << (KEY1_PIN * 2U));
    KEY1_PORT->PUPDR = (KEY1_PORT->PUPDR & ~(3U << (KEY1_PIN * 2U))) | (2U << (KEY1_PIN * 2U));
    KEY2_PORT->MODER &= ~(3U << (KEY2_PIN * 2U));
    KEY2_PORT->PUPDR = (KEY2_PORT->PUPDR & ~(3U << (KEY2_PIN * 2U))) | (2U << (KEY2_PIN * 2U));

    /* 3. USART1 (PA9 TX / PA10 RX) @ 115200 8N1 */
    gpio_config_af(DBG_UART_PORT, DBG_UART_TX_PIN, DBG_UART_AF, 1U);
    gpio_config_af(DBG_UART_PORT, DBG_UART_RX_PIN, DBG_UART_AF, 1U);
    USART1->CR1 = 0U;
    USART1->BRR = 139U; /* 16 MHz / 115200 = 138.89 */
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    /* 4. TIM6 10 ms tick (100 Hz) */
    TIM6->CR1 = TIM_CR1_ARPE;
    TIM6->PSC = (BSP_HSI_HZ / 1000000U) - 1U;
    TIM6->ARR = (TICK_MS * 1000U) - 1U;
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0U;
    TIM6->CR1 |= TIM_CR1_CEN;
}

void hal_wait_10ms(void)
{
    while ((TIM6->SR & TIM_SR_UIF) == 0U) {
        /* Drain K230 UART3 continuously while waiting for next 10 ms tick */
        k230_poll_rx();
        wifi_poll_rx();
    }
    TIM6->SR = ~TIM_SR_UIF;
    g_sys.now_ms += TICK_MS;
}

uint32_t hal_millis(void)
{
    return g_sys.now_ms;
}

void hal_led_set(uint32_t pin, int on)
{
    gpio_write(LED_PORT, pin, on ? 0 : 1);
}

void hal_buzzer_beep_ms(uint32_t ms)
{
    uint32_t t = (ms + (TICK_MS - 1U)) / TICK_MS;
    if (t == 0U) t = 1U;
    g_sys.beep_ticks = t;
    gpio_write(BUZZER_PORT, BUZZER_PIN, 1);
}

void hal_ui_poll_10ms(int *key1_pressed, int *key2_pressed)
{
    int k1 = (KEY1_PORT->IDR & (1U << KEY1_PIN)) != 0U;
    int k2 = (KEY2_PORT->IDR & (1U << KEY2_PIN)) != 0U;

    *key1_pressed = 0;
    *key2_pressed = 0;

    if (g_sys.beep_ticks > 0U) {
        g_sys.beep_ticks--;
        if (g_sys.beep_ticks == 0U) {
            gpio_write(BUZZER_PORT, BUZZER_PIN, 0);
        }
    }

    if (k1) {
        if (g_sys.k1_hold < 10U) g_sys.k1_hold++;
        if (g_sys.k1_hold == 4U && !g_sys.k1_prev) {
            g_sys.k1_prev = 1;
            *key1_pressed = 1;
        }
    } else {
        g_sys.k1_hold = 0U;
        g_sys.k1_prev = 0;
    }

    if (k2) {
        if (g_sys.k2_hold < 10U) g_sys.k2_hold++;
        if (g_sys.k2_hold == 4U && !g_sys.k2_prev) {
            g_sys.k2_prev = 1;
            *key2_pressed = 1;
        }
    } else {
        g_sys.k2_hold = 0U;
        g_sys.k2_prev = 0;
    }
}

/* ==================== PC Debug UART1 ==================== */
void uart_putc_raw(USART_TypeDef *u, char c)
{
    while ((u->SR & USART_SR_TXE) == 0U) {
        /* Drain K230 UART3 while transmitting PC telemetry to prevent RX overrun */
        if (u == USART1) {
            k230_poll_rx();
        }
    }
    u->DR = (uint16_t)(uint8_t)c;
}

void dbg_putc(char c)
{
    uart_putc_raw(USART1, c);
    wifi_poll_rx();
    wifi_tx_byte(c);
}

void dbg_puts(const char *s)
{
    while (*s != '\0') {
        dbg_putc(*s++);
    }
}

void dbg_put_i32(int32_t v)
{
    char buf[12];
    int idx = 0;
    uint32_t uv;
    if (v < 0) {
        dbg_putc('-');
        uv = (uint32_t)(-(v + 1)) + 1U;
    } else {
        uv = (uint32_t)v;
    }
    if (uv == 0U) {
        dbg_putc('0');
        return;
    }
    while (uv > 0U) {
        buf[idx++] = (char)('0' + (uv % 10U));
        uv /= 10U;
    }
    while (idx > 0) {
        dbg_putc(buf[--idx]);
    }
}

void dbg_put_tenths(int32_t v, int force_plus)
{
    if (v < 0) {
        dbg_putc('-');
        v = -v;
    } else if (force_plus) {
        dbg_putc('+');
    }
    dbg_put_i32(v / 10);
    dbg_putc('.');
    dbg_putc((char)('0' + (v % 10)));
}

int dbg_getc_nonblock(char *out_ch)
{
    if ((USART1->SR & USART_SR_RXNE) != 0U) {
        *out_ch = (char)(USART1->DR & 0xFFU);
        return 1;
    }
    return 0;
}
