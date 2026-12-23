#ifndef DRV_SERVO_H
#define DRV_SERVO_H

#include <stdint.h>

/* Dual Servos (TIM9: PE5 SG90 gimbal, PE6 MG90S claw) */
void servo_init(void);
void servo_set_gimbal_target(uint32_t us);
void servo_set_claw_target(uint32_t us);
uint32_t servo_get_gimbal_us(void);
uint32_t servo_get_gimbal_target_us(void);
uint32_t servo_get_claw_us(void);
void servo_update_10ms(void);

#endif /* DRV_SERVO_H */
