#ifndef DRV_VBAT_H
#define DRV_VBAT_H

#include <stdint.h>

typedef struct {
    uint16_t raw_adc;        /* Filtered 12-bit ADC count (0..4095) */
    uint32_t pin_mv;         /* PC0 voltage in mV */
    uint32_t vbat_mv;        /* Scaled battery voltage in mV */
    int      connected;      /* 1 when vbat_mv >= VBAT_DETECT_MIN_MV */
    int      low_warn;       /* 1 when < VBAT_WARN_MV continuously for 3 s */
    int      crit_warn;      /* 1 when < VBAT_CRIT_MV continuously for 3 s */
    uint32_t low_ticks;
    uint32_t crit_ticks;
} vbat_state_t;

/* Battery Voltage Monitor (D24A ADC -> PC0 / ADC1_IN10) */
void vbat_init(void);
void vbat_update_100ms(void);
const vbat_state_t *vbat_get_state(void);

#endif /* DRV_VBAT_H */
