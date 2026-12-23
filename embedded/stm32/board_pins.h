/*
 * WildFire STM32F407ZGT6 Batianhu V2 - Full Car Pin Map (BUY R01)
 * Matches BUY改装_R01/F407全车引脚分配表.md
 */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

/* --- Onboard safety locks (drive HIGH push-pull at boot) --- */
#define SRAM_CS_PORT        GPIOG
#define SRAM_CS_PIN         10U   /* PG10: FSMC_NE3 -> IS62WV51216 Hi-Z */
#define FLASH_CS_PORT       GPIOB
#define FLASH_CS_PIN        14U   /* PB14: W25Q128 CS -> SPI1 Flash Hi-Z */

/* --- Onboard UI (Batianhu V2) --- */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            0U    /* PA0, active HIGH */
#define KEY2_PORT           GPIOC
#define KEY2_PIN            13U   /* PC13, active HIGH */

#define LED_PORT            GPIOF
#define LED_R_PIN           6U    /* PF6, active LOW */
#define LED_G_PIN           7U    /* PF7, active LOW */
#define LED_B_PIN           8U    /* PF8, active LOW */

#define BUZZER_PORT         GPIOG
#define BUZZER_PIN          7U    /* PG7, active HIGH */

/* --- Onboard MPU6050 I2C1 (Batianhu V2: PB8=SCL, PB9=SDA) --- */
#define MPU_I2C_PORT        GPIOB
#define MPU_SCL_PIN         8U
#define MPU_SDA_PIN         9U

/* --- Battery Voltage Sense (D24A ADC -> PC0 / ADC1_IN10) --- */
#define VBAT_ADC_PORT       GPIOC
#define VBAT_ADC_PIN        0U    /* PC0: ADC123_IN10 (analog input, no pull) */
#define VBAT_ADC_CHANNEL    10U

/* --- Servos: TIM9 (AF3, 50 Hz) --- */
#define SERVO_GPIO_AF       3U
#define SERVO_GIMBAL_PORT   GPIOE
#define SERVO_GIMBAL_PIN    5U    /* PE5: TIM9_CH1, SG90 gimbal (home 1700 us) */
#define SERVO_ARM_PORT      GPIOE
#define SERVO_ARM_PIN       6U    /* PE6: TIM9_CH2, MG90S front mechanism */

/* --- Motor PWM: TIM8 (AF3, 16 kHz) --- */
#define MOTOR_PWM_AF        3U
#define MOTOR_PWM_PORT      GPIOC
#define M1_PWM_PIN          6U    /* PC6: TIM8_CH1 -> D24A PWMA (Left Front) */
#define M2_PWM_PIN          7U    /* PC7: TIM8_CH2 -> D24A PWMB (Left Rear) */
#define M3_PWM_PIN          8U    /* PC8: TIM8_CH3 -> D24A PWMC (Right Rear) */
#define M4_PWM_PIN          9U    /* PC9: TIM8_CH4 -> D24A PWMD (Right Front) */

/* --- Motor Direction & STBY (D24A TB6612) --- */
#define MOTOR_STBY_PORT     GPIOF
#define MOTOR_STBY_PIN      12U   /* PF12 -> D24A STBY (HIGH = enable) */

#define M1_IN1_PORT         GPIOF
#define M1_IN1_PIN          14U   /* PF14 -> D24A AIN1 */
#define M1_IN2_PORT         GPIOF
#define M1_IN2_PIN          15U   /* PF15 -> D24A AIN2 */

#define M2_IN1_PORT         GPIOG
#define M2_IN1_PIN          0U    /* PG0  -> D24A BIN1 */
#define M2_IN2_PORT         GPIOG
#define M2_IN2_PIN          1U    /* PG1  -> D24A BIN2 */

#define M3_IN1_PORT         GPIOG
#define M3_IN1_PIN          2U    /* PG2  -> D24A CIN1 */
#define M3_IN2_PORT         GPIOG
#define M3_IN2_PIN          3U    /* PG3  -> D24A CIN2 */

#define M4_IN1_PORT         GPIOG
#define M4_IN1_PIN          4U    /* PG4  -> D24A DIN1 */
#define M4_IN2_PORT         GPIOG
#define M4_IN2_PIN          5U    /* PG5  -> D24A DIN2 */

/* --- Hardware Quadrature Encoders (all 5V-tolerant FT pins) --- */
#define M1_ENC_PORT         GPIOE
#define M1_ENC_A_PIN        9U    /* PE9:  TIM1_CH1 (AF1) -> D24A E1A */
#define M1_ENC_B_PIN        11U   /* PE11: TIM1_CH2 (AF1) -> D24A E1B */
#define M1_ENC_AF           1U

#define M2_ENC_PORT         GPIOD
#define M2_ENC_A_PIN        12U   /* PD12: TIM4_CH1 (AF2) -> D24A E2A */
#define M2_ENC_B_PIN        13U   /* PD13: TIM4_CH2 (AF2) -> D24A E2B */
#define M2_ENC_AF           2U

#define M3_ENC_A_PORT       GPIOA
#define M3_ENC_A_PIN        15U   /* PA15: TIM2_CH1 (AF1) -> D24A E3A */
#define M3_ENC_B_PORT       GPIOB
#define M3_ENC_B_PIN        3U    /* PB3:  TIM2_CH2 (AF1) -> D24A E3B */
#define M3_ENC_AF           1U

#define M4_ENC_PORT         GPIOB
#define M4_ENC_A_PIN        4U    /* PB4:  TIM3_CH1 (AF2) -> D24A E4A */
#define M4_ENC_B_PIN        5U    /* PB5:  TIM3_CH2 (AF2) -> D24A E4B */
#define M4_ENC_AF           2U

/* --- USART1 Debug (CH340) & USART3 K230 --- */
#define DBG_UART_PORT       GPIOA
#define DBG_UART_TX_PIN     9U    /* PA9:  USART1_TX (AF7) */
#define DBG_UART_RX_PIN     10U   /* PA10: USART1_RX (AF7) */
#define DBG_UART_AF         7U

#define K230_UART_PORT      GPIOB
#define K230_UART_TX_PIN    10U   /* PB10: USART3_TX (AF7) -> K230 RX */
#define K230_UART_RX_PIN    11U   /* PB11: USART3_RX (AF7) -> K230 TX */
#define K230_UART_AF        7U

#define WIFI_UART_PORT GPIOC
#define WIFI_UART_TX_PIN 10U
#define WIFI_UART_RX_PIN 11U
#define WIFI_UART_AF 8U
#define WIFI_EN_PORT GPIOE
#define WIFI_EN_PIN 2U
#define WIFI_RST_PORT GPIOG
#define WIFI_RST_PIN 15U

#endif /* BOARD_PINS_H */
