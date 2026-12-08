#include <assert.h>
#include "../Core/Src/encoder.c"
RobotState g_robot_state;
int main(void) {
    TIM_HandleTypeDef timers[3] = {{0}};
    timers[0].counter = 65530;
    timers[1].counter = 2;
    encoder_init(&timers[0], &timers[1], &timers[2]);
    timers[0].counter = 4; /* Forward rollover */
    timers[1].counter = 65532; /* Reverse rollover */
    test_tick = 25;
    encoder_update();
    assert(g_robot_state.encoders.count[0] == 10);
    assert(g_robot_state.encoders.delta[1] == -6);
    assert(g_robot_state.encoders.updated_ms == 25);
    assert(encoder_get_count(0) == 10);
    encoder_update();
    assert(g_robot_state.encoders.count[0] == 10);
    assert(g_robot_state.encoders.delta[0] == 0);
    assert(encoder_get_count(3) == 0);
    return 0;
}
