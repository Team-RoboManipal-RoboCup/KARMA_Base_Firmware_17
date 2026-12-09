#ifndef CONFIG_H
#define CONFIG_H

/* ============================================================================
 * Firmware & Robot Loop (from main.h)
 * ========================================================================== */
#define FIRMWARE_VERSION        "1.1"
#define TELEMETRY_INTERVAL_MS   20    /* 50 Hz JSON telemetry rate */
#define MOTOR_WATCHDOG_TIMEOUT  1500  /* Stop motors if no command within 1500 ms (0 to disable) */

/* ============================================================================
 * USB CDC Command Buffer (from robot.c)
 * ========================================================================== */
#define RX_CAPACITY             512U

/* ============================================================================
 * Motor Control & Safety (from motor.h & robot.c)
 * ========================================================================== */
#define MOTOR_MAX_PWM_LIMIT     500   /* Limit max PWM to under 50% duty cycle (-500..+500) */

#define MOTOR1_TIM_CHANNEL      TIM_CHANNEL_1
#define MOTOR1_DIR_PORT         DIR1_GPIO_Port
#define MOTOR1_DIR_PIN          DIR1_Pin

#define MOTOR2_TIM_CHANNEL      TIM_CHANNEL_2
#define MOTOR2_DIR_PORT         DIR2_GPIO_Port
#define MOTOR2_DIR_PIN          DIR2_Pin

#define MOTOR3_TIM_CHANNEL      TIM_CHANNEL_3
#define MOTOR3_DIR_PORT         DIR3_GPIO_Port
#define MOTOR3_DIR_PIN          DIR3_Pin

#define MOTOR4_TIM_CHANNEL      TIM_CHANNEL_4
#define MOTOR4_DIR_PORT         DIR4_GPIO_Port
#define MOTOR4_DIR_PIN          DIR4_Pin

#define MOTOR_CONFIG_INIT { \
    {MOTOR1_TIM_CHANNEL, MOTOR1_DIR_PORT, MOTOR1_DIR_PIN}, /* M1: PA0 (TIM5_CH1), DIR: PB0 */ \
    {MOTOR2_TIM_CHANNEL, MOTOR2_DIR_PORT, MOTOR2_DIR_PIN}, /* M2: PA1 (TIM5_CH2), DIR: PB1 */ \
    {MOTOR3_TIM_CHANNEL, MOTOR3_DIR_PORT, MOTOR3_DIR_PIN}, /* M3: PA2 (TIM5_CH3), DIR: PB2 */ \
    {MOTOR4_TIM_CHANNEL, MOTOR4_DIR_PORT, MOTOR4_DIR_PIN}  /* M4: PA3 (TIM5_CH4), DIR: PB12 */ \
}

/* ============================================================================
 * SEGGER RTT Telemetry (from rtt_telemetry.h)
 * ========================================================================== */
#define RTT_UP_BUFFER_SIZE      4096

/* ============================================================================
 * FrSky SmartPort Current Sensor (from sport.h & sport.c)
 * ========================================================================== */
#define SPORT_STALE_MS          1000  /* Report sensor offline ("cs":0) if no current frame within this time */
#define SPORT_POLL_PERIOD_MS    12U   /* Free-running 12 ms polling interval */
#define SPORT_LOCK_NONE         0xFFU
#define SPORT_LOCK_MAX_MISSES   10U

#define PA7_SET_OUTPUT() do { \
    GPIOA->MODER = (GPIOA->MODER & ~(0x3U << 14)) | (0x1U << 14); \
    GPIOA->PUPDR &= ~(0x3U << 14); \
    GPIOA->OTYPER &= ~(1U << 7); \
    GPIOA->OSPEEDR |= (0x3U << 14); \
} while(0)

#define PA7_SET_INPUT() do { \
    GPIOA->MODER &= ~(0x3U << 14); \
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(0x3U << 14)) | (0x2U << 14); /* Pull-Down: 10b */ \
    GPIOA->BSRR = ((uint32_t)GPIO_PIN_7 << 16U); /* Clear output register latch */ \
} while(0)

#define PA7_HIGH() (GPIOA->BSRR = GPIO_PIN_7)
#define PA7_LOW()  (GPIOA->BSRR = ((uint32_t)GPIO_PIN_7 << 16U))
#define PA7_READ() ((GPIOA->IDR & GPIO_PIN_7) != 0)

/* ============================================================================
 * BNO085 IMU Driver & SHTP/SH-2 Protocol (from bno085_driver.h & .c)
 * ========================================================================== */
#define BNO085_RX_BUFFER_SIZE        256

#define BNO_CHANNEL_COMMAND          0
#define BNO_CHANNEL_EXECUTABLE       1
#define BNO_CHANNEL_CONTROL          2
#define BNO_CHANNEL_INPUT            3
#define BNO_CHANNEL_WAKE_INPUT       4
#define BNO_CHANNEL_GYRO_ROTATION    5

#define BNO_REPORT_ACCEL             0x01
#define BNO_REPORT_GYRO              0x02
#define BNO_REPORT_MAG               0x03
#define BNO_REPORT_LINEAR_ACCEL      0x04
#define BNO_REPORT_ROTATION          0x05
#define BNO_REPORT_GRAVITY           0x06
#define BNO_REPORT_GAME_ROTATION     0x08

#define BNO_CMD_SET_FEATURE          0xFD

#define SHTP_HEADER_SIZE             4
#define SH2_REPORT_BASE_TIMESTAMP    0xFB
#define SH2_REPORT_TIMESTAMP_REBASE  0xF3
#define SH2_REPORT_COMMAND_RESPONSE  0xF1

#endif /* CONFIG_H */
