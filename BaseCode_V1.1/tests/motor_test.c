#include <assert.h>
#include "../Core/Src/motor.c"
RobotState g_robot_state;
int main(void) {
    TIM_HandleTypeDef timer = {0};
    motor_config_t config[4];
    timer.period = 999;
    for (unsigned i = 0; i < 4; ++i) {
        config[i].tim_channel = i;
        config[i].dir_port = GPIOB;
        config[i].dir_pin = 1U << i;
    }
    motor_init(&timer, config);
    motor_set(2, 1000);
    assert(g_robot_state.motors.pwm[2] == 500);
    assert(timer.compare[2] == 499);
    assert((test_gpio.pins & (GPIO_PIN_10 | GPIO_PIN_15)) == (GPIO_PIN_10 | GPIO_PIN_15));
    motor_set(2, -1000);
    assert(g_robot_state.motors.pwm[2] == -500);
    assert(!(test_gpio.pins & (GPIO_PIN_10 | GPIO_PIN_15)));
    motor_set(3, 100);
    motor_set(2, 0);
    assert(g_robot_state.motors.active);
    motor_stop_all();
    for (unsigned i = 0; i < 4; ++i) {
        assert(g_robot_state.motors.pwm[i] == 0);
        assert(timer.compare[i] == 0);
    }
    assert(!g_robot_state.motors.active);
    motor_set(4, 500);
    assert(!g_robot_state.motors.active);
    return 0;
}
