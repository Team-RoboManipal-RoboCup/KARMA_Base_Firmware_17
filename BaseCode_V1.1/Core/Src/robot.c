#include "config.h"
#include "main.h"
#include "robot_state.h"
#include "encoder.h"
#include "motor.h"
#include "bno085_driver.h"
#include "sport.h"
#include "rtt_telemetry.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern TIM_HandleTypeDef htim2, htim3, htim4, htim5;
RobotState g_robot_state;
static uint32_t s_last_telemetry_tick;
static char s_tx_buf[384], s_ack_buf[256], s_rx_line[128];
static bool s_pending_ack;
static uint8_t s_rx_idx;
static bool s_rx_line_overflow;



static uint8_t s_rx_queue[RX_CAPACITY];
static volatile uint16_t s_rx_head, s_rx_tail;
static volatile bool s_rx_overflow;
static void robot_parse_rx(uint8_t *buf, uint32_t len);


void robot_process_rx(uint8_t *buf, uint32_t len) {
  uint16_t head = s_rx_head;
  uint16_t free_bytes = (s_rx_tail + RX_CAPACITY - head - 1U) % RX_CAPACITY;
  if (s_rx_overflow || len > free_bytes) {
    s_rx_overflow = true;
    return;
  }
  for (uint32_t i = 0; i < len; ++i) {
    s_rx_queue[head] = buf[i];
    head = (head + 1U) % RX_CAPACITY;
  }
  __DMB();
  s_rx_head = head;
}

static void robot_service_rx(void) {
  static bool discard_line;


  for (unsigned i = 0; i < RX_CAPACITY; ++i) {
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (s_rx_overflow) {
      s_rx_tail = s_rx_head;
      s_rx_overflow = false;
      s_rx_idx = 0;
      discard_line = true;
    }
    bool available = s_rx_tail != s_rx_head;
    uint8_t c = 0;
    if (available) {
      c = s_rx_queue[s_rx_tail];
      s_rx_tail = (s_rx_tail + 1U) % RX_CAPACITY;
    }
    __set_PRIMASK(mask);
    if (!available) break;
    if (discard_line) {
      if (c == '\r' || c == '\n') discard_line = false;
    } else {
      robot_parse_rx(&c, 1);
    }
  }
}


static bool parse_json_int(const char *str, const char *key, int *out_val) {
  const char *p = strstr(str, key);
  if (!p)
    return false;

  p += strlen(key);
  while (*p && (*p == ' ' || *p == ':' || *p == '"'))
    p++;

  if (*p == '-' || (*p >= '0' && *p <= '9')) {
    *out_val = atoi(p);
    return true;
  }
  return false;
}

void robot_set_motor(uint8_t motor_id, int16_t speed) {
  motor_set(motor_id, speed);
}

void robot_set_all_motors(int16_t speed) {
  for (int i = 0; i < 4; i++) {
    robot_set_motor(i, speed);
  }
}

void robot_stop(void) {
  motor_stop_all();
}

int16_t robot_get_motor_pwm(uint8_t motor_id) {
  if (motor_id < 4)
    return g_robot_state.motors.pwm[motor_id];
  return 0;
}

/*
 * Parses incoming commands over USB CDC.
 * Supports:
 *   1. Individual JSON keys: {"m1": 500, "m2": 500, "m3": -500, "m4": -500}
 *   2. Array format:         {"m": [500, 500, -500, -500]} or {"pwm": [500, 500, -500, -500]}
 *   3. Broadcast speed:      {"speed": 300} or {"pwm": 300}
 *   4. Emergency stop:       {"cmd": "stop"} or "stop"
 *   5. SmartPort diagnostics: "sport", "diag", "poll", or {"cmd":"sport"}
 *   6. Raw number input:     "50" (sets all motors to 50% / 500 speed)
 */
static void parse_command(const char *cmd) {
  RTT_Printf("[USB CMD] %s\n", cmd);


  if (strstr(cmd, "stop") != NULL) {
    robot_stop();
    snprintf(s_ack_buf, sizeof(s_ack_buf),
             "{\"status\":\"OK\",\"cmd\":\"stop\",\"pwm\":[0,0,0,0]}\r\n");
    s_pending_ack = true;
    return;
  }

  if (strstr(cmd, "sport") != NULL || strstr(cmd, "diag") != NULL || strstr(cmd, "poll") != NULL) {
    SPort_FormatDiagnostics(s_ack_buf, sizeof(s_ack_buf));
    s_pending_ack = true;
    return;
  }

  int val;
  bool found_individual = false;
  if (parse_json_int(cmd, "\"m1\"", &val)) {
    robot_set_motor(0, (int16_t)val);
    found_individual = true;
  }
  if (parse_json_int(cmd, "\"m2\"", &val)) {
    robot_set_motor(1, (int16_t)val);
    found_individual = true;
  }
  if (parse_json_int(cmd, "\"m3\"", &val)) {
    robot_set_motor(2, (int16_t)val);
    found_individual = true;
  }
  if (parse_json_int(cmd, "\"m4\"", &val)) {
    robot_set_motor(3, (int16_t)val);
    found_individual = true;
  }
  if (found_individual) {
    snprintf(s_ack_buf, sizeof(s_ack_buf),
             "{\"status\":\"OK\",\"pwm\":[%d,%d,%d,%d]}\r\n",
			 g_robot_state.motors.pwm[0],
             g_robot_state.motors.pwm[1],
			 g_robot_state.motors.pwm[2],
			 g_robot_state.motors.pwm[3]);
    s_pending_ack = true;
    return;
  }

  const char *p = strstr(cmd, "\"m\":");
  if (!p)
    p = strstr(cmd, "\"pwm\":");
  if (p) {
    const char *bracket = strchr(p, '[');
    if (bracket) {
      bracket++;
      for (int i = 0; i < 4; i++) {
        while (*bracket == ' ' || *bracket == ',')
          bracket++;
        if (!*bracket || *bracket == ']')
          break;
        int spd = atoi(bracket);
        robot_set_motor(i, (int16_t)spd);
        while (*bracket && *bracket != ',' && *bracket != ']')
          bracket++;
        if (*bracket == ',')
          bracket++;
      }
      snprintf(s_ack_buf, sizeof(s_ack_buf),
               "{\"status\":\"OK\",\"pwm\":[%d,%d,%d,%d]}\r\n",
			   g_robot_state.motors.pwm[0],
               g_robot_state.motors.pwm[1],
			   g_robot_state.motors.pwm[2],
			   g_robot_state.motors.pwm[3]);
      s_pending_ack = true;
      return;
    } else {
      /* Single broadcast value: {"pwm": 500} */
      const char *col = strchr(p, ':');
      if (col && parse_json_int(col - 5, "\"pwm\"", &val)) {
        robot_set_all_motors((int16_t)val);
        snprintf(s_ack_buf, sizeof(s_ack_buf),
                 "{\"status\":\"OK\",\"pwm\":[%d,%d,%d,%d]}\r\n",
                 g_robot_state.motors.pwm[0],
				 g_robot_state.motors.pwm[1],
				 g_robot_state.motors.pwm[2],
                 g_robot_state.motors.pwm[3]);
        s_pending_ack = true;
        return;
      }
    }
  }


  if (parse_json_int(cmd, "\"speed\"", &val)) {
    robot_set_all_motors((int16_t)val);
    snprintf(s_ack_buf, sizeof(s_ack_buf),
             "{\"status\":\"OK\",\"pwm\":[%d,%d,%d,%d]}\r\n",
			 g_robot_state.motors.pwm[0],
             g_robot_state.motors.pwm[1],
			 g_robot_state.motors.pwm[2],
			 g_robot_state.motors.pwm[3]);
    s_pending_ack = true;
    return;
  }


  const char *c = cmd;
  while (*c == ' ' || *c == '\t')
    c++;
  if (*c == '-' || (*c >= '0' && *c <= '9')) {
    int raw_val = atoi(c);
    /* If sent as percentage -100..100, scale to -1000..1000 */
    if (raw_val >= -100 && raw_val <= 100) {
      raw_val *= 10;
    }
    robot_set_all_motors((int16_t)raw_val);
    snprintf(s_ack_buf, sizeof(s_ack_buf),
             "{\"status\":\"OK\",\"pwm\":[%d,%d,%d,%d]}\r\n",
			 g_robot_state.motors.pwm[0],
             g_robot_state.motors.pwm[1],
			 g_robot_state.motors.pwm[2],
			 g_robot_state.motors.pwm[3]);
    s_pending_ack = true;
    return;
  }


  snprintf(s_ack_buf, sizeof(s_ack_buf),
           "{\"status\":\"ERR\",\"msg\":\"unknown cmd\"}\r\n");
  s_pending_ack = true;
}

static void robot_parse_rx(uint8_t *buf, uint32_t len) {
  for (uint32_t i = 0; i < len; i++) {
    char c = (char)buf[i];

    if (c == '\r' || c == '\n') {
      if (s_rx_idx > 0 && !s_rx_line_overflow) {
        s_rx_line[s_rx_idx] = '\0';
        parse_command(s_rx_line);
      }
      s_rx_idx = 0;
      s_rx_line_overflow = false;
    } else if (s_rx_idx < (sizeof(s_rx_line) - 1)) {
      s_rx_line[s_rx_idx++] = c;
    } else {
      s_rx_line_overflow = true;
    }
  }
}

void robot_init(void) {
  encoder_init(&htim4, &htim3, &htim2);

  motor_config_t my_motors[4] = MOTOR_CONFIG_INIT;
  motor_init(&htim5, my_motors);

  BNO085_RobotInit();
  SPort_Init();
  RTT_RobotInit();

  s_last_telemetry_tick = HAL_GetTick();
}

void robot_loop(void) {
  uint32_t now_ms = HAL_GetTick();

  BNO085_RobotUpdate(now_ms);
  SPort_Update(now_ms);
  encoder_update();
  robot_service_rx();
  RTT_RobotUpdate(now_ms);


  if (s_pending_ack) {
    if (CDC_Transmit_FS((uint8_t *)s_ack_buf, (uint16_t)strlen(s_ack_buf)) ==
        USBD_OK) {
      s_pending_ack = false;
    }
  }


  if (!s_pending_ack &&
      (HAL_GetTick() - s_last_telemetry_tick >= TELEMETRY_INTERVAL_MS)) {
    s_last_telemetry_tick = HAL_GetTick();
    uint32_t t_ms = s_last_telemetry_tick;

    int len = snprintf(
          s_tx_buf, sizeof(s_tx_buf),
          "{\"t\":%lu,\"yaw\":%.2f,\"ax\":%.2f,\"ay\":%.2f,\"wx\":%.2f,\"wy\":%.2f,"
          "\"e1\":%ld,\"e2\":%ld,\"e3\":%ld,\"ok\":%d,\"pwm\":[%d,%d,%d,%d],"
          "\"cur\":%.2f,\"vb\":%.2f,\"cs\":%d}\r\n",

          (unsigned long)t_ms,
		  g_robot_state.imu.yaw_deg,
          g_robot_state.imu.accel_mps2.x,
		  g_robot_state.imu.accel_mps2.y,
          g_robot_state.imu.gyro_radps.x,
		  g_robot_state.imu.gyro_radps.y,
          (long)g_robot_state.encoders.count[0],
          (long)g_robot_state.encoders.count[1],
		  (long)g_robot_state.encoders.count[2],
          g_robot_state.imu.initialized ? 1 : 0,
          g_robot_state.motors.pwm[0],
		  g_robot_state.motors.pwm[1],
		  g_robot_state.motors.pwm[2],
          g_robot_state.motors.pwm[3],
          g_robot_state.power.current_amps,
		  g_robot_state.power.voltage_volts,
          g_robot_state.power.current_online ? 1 : 0);


    if (len > 0 && (size_t)len < sizeof(s_tx_buf)) {
      if (CDC_Transmit_FS((uint8_t *)s_tx_buf, (uint16_t)len) == USBD_OK) {
        RTT_RecordCdcTx();
      }
    }
  }
}
