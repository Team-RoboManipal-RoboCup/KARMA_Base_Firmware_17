#ifndef TEST_HAL_H
#define TEST_HAL_H
#include <stdint.h>
typedef struct { uint32_t counter, period, compare[4]; } TIM_HandleTypeDef;
typedef struct { uint16_t pins; } GPIO_TypeDef;
typedef int GPIO_PinState;
static GPIO_TypeDef test_gpio;
#define GPIOB (&test_gpio)
#define GPIO_PIN_10 (1U << 10)
#define GPIO_PIN_15 (1U << 15)
#define GPIO_PIN_SET 1
#define GPIO_PIN_RESET 0
#define TIM_CHANNEL_ALL 0
#define __HAL_TIM_GET_COUNTER(t) ((t)->counter)
#define __HAL_TIM_GET_AUTORELOAD(t) ((t)->period)
#define __HAL_TIM_SET_COMPARE(t,ch,value) ((t)->compare[ch] = (value))
static uint32_t test_tick;
static inline uint32_t HAL_GetTick(void) { return test_tick; }
static inline void HAL_TIM_Encoder_Start(TIM_HandleTypeDef *t, uint32_t ch) { (void)t; (void)ch; }
static inline void HAL_TIM_PWM_Start(TIM_HandleTypeDef *t, uint32_t ch) { (void)t; (void)ch; }
static inline void HAL_GPIO_WritePin(GPIO_TypeDef *p, uint16_t pins, GPIO_PinState value) {
    if (value) p->pins |= pins; else p->pins &= ~pins;
}
#endif
