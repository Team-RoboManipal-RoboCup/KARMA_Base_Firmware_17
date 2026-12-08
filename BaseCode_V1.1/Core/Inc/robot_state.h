#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

#include <stdbool.h>
#include <stdint.h>
#include "config.h"

/* Published values only. Hardware handles, protocol buffers and retry timers
 * stay private to each driver. All access occurs in the main loop, not ISRs. */
typedef struct { float x, y, z; } RobotVector3;
typedef struct {
    struct {
        int32_t count[3];
        int16_t delta[3];
        uint32_t updated_ms;
    } encoders; /* encoder.c is the sole writer */
    struct {
        bool initialized;
        bool yaw_valid, accel_valid, gyro_valid;
        float yaw_deg;
        RobotVector3 accel_mps2, gyro_radps;
    } imu; /* bno085_driver.c is the sole writer; valid means received at least once */
    struct {
        float current_amps, voltage_volts;
        bool current_valid, voltage_valid;
        bool current_online;
        uint32_t current_updated_ms, voltage_updated_ms;
    } power; /* sport.c is the sole writer */
    struct {
        int16_t pwm[4]; /* Applied command after safety clamping */
        bool active;
    } motors; /* motor.c is the sole writer */
} RobotState;

extern RobotState g_robot_state;
#endif
