#include <assert.h>
#include "../Core/Src/bno085_driver.c"
RobotState g_robot_state;
void BNO_Port_Init(BNO_Port *port) { memset(port, 0, sizeof(*port)); }
bool BNO_Port_Detect(void) { return false; }
uint8_t BNO_Port_GetAddress(void) { return 0x4A; }
int main(void) {
    BNO085_RobotInit();
    BNO085_RobotUpdate(0);
    assert(!g_robot_state.imu.initialized);
    assert(!g_robot_state.imu.yaw_valid);
    s_bno.data.rotation_valid = true;
    s_bno.data.rotation.w = 1;
    s_bno.data.accel_valid = true;
    s_bno.data.accel.x = 9;
    s_bno.data.gyro_valid = true;
    s_bno.data.gyro.y = 2;
    BNO085_RobotUpdate(1);
    assert(g_robot_state.imu.yaw_valid);
    assert(g_robot_state.imu.yaw_deg == 0);
    assert(g_robot_state.imu.accel_mps2.x == 9);
    assert(g_robot_state.imu.gyro_radps.y == 2);
    s_bno.data.game_rotation_valid = true;
    s_bno.data.game_rotation.z = 0.70710678f;
    s_bno.data.game_rotation.w = 0.70710678f;
    s_bno.data.linear_accel_valid = true;
    s_bno.data.linear_accel.x = 3;
    BNO085_RobotUpdate(2);
    assert(fabsf(g_robot_state.imu.yaw_deg - 90) < 0.01f);
    assert(g_robot_state.imu.accel_mps2.x == 3);
    return 0;
}
