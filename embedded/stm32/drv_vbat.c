/* ADC1 battery sampling, filtering and alarm thresholds. */
#include "drv_vbat.h"
#include "bsp_core.h"
#include "board_pins.h"
#include "car_config.h"
#include "drv_k230.h"

static vbat_state_t g_vbat;

static uint16_t vbat_adc_read_once(void)
{
    uint32_t timeout = 20000U;
    ADC1->SR = 0U;
    ADC1->SQR3 = VBAT_ADC_CHANNEL;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while ((ADC1->SR & ADC_SR_EOC) == 0U && timeout-- > 0U) {
        k230_poll_rx();
    }
    return (uint16_t)(ADC1->DR & 0x0FFFU);
}

static void vbat_recompute(uint16_t filt_raw)
{
    uint32_t pin_01mv;
    g_vbat.raw_adc = filt_raw;
    pin_01mv = ((uint32_t)filt_raw * (VBAT_VREF_MV * 10U) + 2047U) / 4095U;
    g_vbat.pin_mv = (pin_01mv + 5U) / 10U;
    g_vbat.vbat_mv = (pin_01mv * VBAT_DIV_Q100 + 500U) / 1000U;
    g_vbat.connected = (g_vbat.vbat_mv >= VBAT_DETECT_MIN_MV) ? 1 : 0;
}

void vbat_init(void)
{
    volatile uint32_t d = 200U;
    uint32_t sum = 0U;
    int i;

    mem_zero(&g_vbat, sizeof(g_vbat));

    /* PC0 -> Analog mode (MODER=11), no pull-up/pull-down (PUPDR=00) */
    VBAT_ADC_PORT->PUPDR &= ~(3U << (VBAT_ADC_PIN * 2U));
    VBAT_ADC_PORT->MODER |=  (3U << (VBAT_ADC_PIN * 2U));

    /* ADC common prescaler = PCLK2 / 2 = 8 MHz (16 MHz HSI) */
    ADC->CCR = 0U;
    ADC1->CR1 = 0U;
    ADC1->CR2 = 0U;
    /* Channel 10 sampling time = 480 cycles (accurate for 100k/10k high-Z divider) */
    ADC1->SMPR1 = ADC_SMPR1_SMP10;
    ADC1->SQR1 = 0U;
    ADC1->SQR3 = VBAT_ADC_CHANNEL;
    ADC1->CR2 = ADC_CR2_ADON;

    while (d-- > 0U) {
        __NOP();
    }

    /* Discard first conversion after power-up, then average 16 readings */
    (void)vbat_adc_read_once();
    for (i = 0; i < 16; i++) {
        sum += vbat_adc_read_once();
    }
    vbat_recompute((uint16_t)((sum + 8U) / 16U));
}

void vbat_update_100ms(void)
{
    uint32_t sum = 0U;
    uint16_t sample, filt;
    int i;

    for (i = 0; i < 8; i++) {
        sum += vbat_adc_read_once();
    }
    sample = (uint16_t)((sum + 4U) / 8U);
    filt = (uint16_t)(((uint32_t)g_vbat.raw_adc * 3U + (uint32_t)sample + 2U) / 4U);
    vbat_recompute(filt);

    if (!g_vbat.connected) {
        g_vbat.low_ticks = 0U;
        g_vbat.crit_ticks = 0U;
        g_vbat.low_warn = 0;
        g_vbat.crit_warn = 0;
        return;
    }

    /* 3.0 s continuous debounce (30 * 100 ms), +200 mV clear hysteresis */
    if (g_vbat.vbat_mv < VBAT_WARN_MV) {
        if (g_vbat.low_ticks < 30U) g_vbat.low_ticks++;
        if (g_vbat.low_ticks >= 30U) g_vbat.low_warn = 1;
    } else if (g_vbat.vbat_mv > (VBAT_WARN_MV + 200U)) {
        g_vbat.low_ticks = 0U;
        g_vbat.low_warn = 0;
    }

    if (g_vbat.vbat_mv < VBAT_CRIT_MV) {
        if (g_vbat.crit_ticks < 30U) g_vbat.crit_ticks++;
        if (g_vbat.crit_ticks >= 30U) g_vbat.crit_warn = 1;
    } else if (g_vbat.vbat_mv > (VBAT_CRIT_MV + 200U)) {
        g_vbat.crit_ticks = 0U;
        g_vbat.crit_warn = 0;
    }
}

const vbat_state_t *vbat_get_state(void)
{
    return &g_vbat;
}
