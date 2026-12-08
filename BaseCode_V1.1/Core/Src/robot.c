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
static uint32_t s_last_rtt_tick;
static char s_tx_buf[384], s_ack_buf[256], s_rx_line[128];
static bool s_pending_ack;
static uint8_t s_rx_idx;
static bool s_rx_line_overflow;

/* Live-inspectable & tunable BMP/Farpatch telemetry control globals (GDB / RTT) */
typedef struct {
  volatile uint32_t uptime_ms;
  volatile uint32_t uptime_sec;
  volatile uint32_t loop_counter;
  volatile uint32_t cpu_cycles;
  volatile uint32_t rtt_tx_packets;
  volatile uint32_t cdc_tx_packets;
  char              status_banner[40];
} BmpTelemetry_t;

volatile BmpTelemetry_t g_bmp_telemetry = {
  .uptime_ms      = 0,
  .uptime_sec     = 0,
  .loop_counter   = 0,
  .cpu_cycles     = 0,
  .rtt_tx_packets = 0,
  .cdc_tx_packets = 0,
  .status_banner  = "SYS: RTT ONLINE"
};

volatile uint32_t loop_counter            = 0;
volatile uint32_t cpu_cycles              = 0;
volatile uint8_t  rtt_telemetry_enable    = 1;   /* 1 = RTT stream active, 0 = muted (modify live in GDB) */
volatile uint32_t rtt_telemetry_period_ms = 50;  /* 20 Hz Teleplot stream over SWD RTT (modify live in GDB) */
volatile uint32_t rtt_tx_packets          = 0;
volatile uint32_t cdc_tx_packets          = 0;

/* Retarget libc printf() to non-blocking Segger RTT Channel 0 */
int __io_putchar(int ch) {
  char c = (char)ch;
  if (c == '\n') {
    char r = '\r';
    RTT_Write(&r, 1);
  }
  RTT_Write(&c, 1);
  return ch;
}

static void robot_send_rtt_telemetry(uint32_t now_ms) {
  rtt_tx_packets++;
  g_bmp_telemetry.rtt_tx_packets = rtt_tx_packets;

  /* IMU (BNO085) */
  RTT_PlotFloat("yaw", g_robot_state.imu.yaw_deg, 2);
  RTT_PlotFloat("ax", g_robot_state.imu.accel_mps2.x, 3);
  RTT_PlotFloat("ay", g_robot_state.imu.accel_mps2.y, 3);
  RTT_PlotFloat("az", g_robot_state.imu.accel_mps2.z, 3);
  RTT_PlotFloat("wx", g_robot_state.imu.gyro_radps.x, 3);
  RTT_PlotFloat("wy", g_robot_state.imu.gyro_radps.y, 3);
  RTT_PlotFloat("wz", g_robot_state.imu.gyro_radps.z, 3);
  RTT_PlotBool("ok", g_robot_state.imu.initialized ? 1U : 0U);
  RTT_PlotBool("imu_yv", g_robot_state.imu.yaw_valid ? 1U : 0U);
  RTT_PlotBool("imu_av", g_robot_state.imu.accel_valid ? 1U : 0U);
  RTT_PlotBool("imu_gv", g_robot_state.imu.gyro_valid ? 1U : 0U);

  /* Dead-Wheel Encoders */
  RTT_PlotInt("e1", g_robot_state.encoders.count[0]);
  RTT_PlotInt("e2", g_robot_state.encoders.count[1]);
  RTT_PlotInt("e3", g_robot_state.encoders.count[2]);
  RTT_PlotInt("de1", g_robot_state.encoders.delta[0]);
  RTT_PlotInt("de2", g_robot_state.encoders.delta[1]);
  RTT_PlotInt("de3", g_robot_state.encoders.delta[2]);

  /* Motors (Applied PWM after 50% safety clamping) */
  RTT_PlotInt("m1", g_robot_state.motors.pwm[0]);
  RTT_PlotInt("m2", g_robot_state.motors.pwm[1]);
  RTT_PlotInt("m3", g_robot_state.motors.pwm[2]);
  RTT_PlotInt("m4", g_robot_state.motors.pwm[3]);
  RTT_PlotBool("m_act", g_robot_state.motors.active ? 1U : 0U);

  /* Power (FrSky SmartPort) */
  RTT_PlotFloat("cur", g_robot_state.power.current_amps, 2);
  RTT_PlotFloat("vb", g_robot_state.power.voltage_volts, 2);
  RTT_PlotBool("cs", g_robot_state.power.current_online ? 1U : 0U);
  RTT_PlotBool("cur_v", g_robot_state.power.current_valid ? 1U : 0U);
  RTT_PlotBool("vb_v", g_robot_state.power.voltage_valid ? 1U : 0U);

  /* System & Profiling */
  RTT_PlotUInt("uptime", now_ms);
  RTT_PlotUInt("loop", loop_counter);
  RTT_PlotUInt("cycles", cpu_cycles);
  RTT_PlotUInt("rtt_pkts", rtt_tx_packets);
}

/* USB ISR is only a producer. A complete packet is dropped on overflow;
 * the consumer discards partial input through the next line delimiter. */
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
  /* Bound work; keep accepting commands even while USB output is busy.
   * As before, the newest command replaces an unsent acknowledgment. */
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

/* Helper to parse an integer following a key in a JSON-like string */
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

  /* Emergency stop check */
  if (strstr(cmd, "stop") != NULL) {
    robot_stop();
    snprintf(s_ack_buf, sizeof(s_ack_buf),
             "{\"status\":\"OK\",\"cmd\":\"stop\",\"pwm\":[0,0,0,0]}\r\n");
    s_pending_ack = true;
    return;
  }

  /* SmartPort diagnostics / polling command: "sport", "diag", "poll" */
  if (strstr(cmd, "sport") != NULL || strstr(cmd, "diag") != NULL || strstr(cmd, "poll") != NULL) {
    SPort_FormatDiagnostics(s_ack_buf, sizeof(s_ack_buf));
    s_pending_ack = true;
    return;
  }

  /* 1. Check for individual motor keys "m1", "m2", "m3", "m4" */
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
             "{\"status\":\"OK\",\"pwm\":[%d,%d,%d,%d]}\r\n", g_robot_state.motors.pwm[0],
             g_robot_state.motors.pwm[1], g_robot_state.motors.pwm[2], g_robot_state.motors.pwm[3]);
    s_pending_ack = true;
    return;
  }

  /* 2. Check for array format: {"m": [...]} or {"pwm": [...]} */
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
               "{\"status\":\"OK\",\"pwm\":[%d,%d,%d,%d]}\r\n", g_robot_state.motors.pwm[0],
               g_robot_state.motors.pwm[1], g_robot_state.motors.pwm[2], g_robot_state.motors.pwm[3]);
      s_pending_ack = true;
      return;
    } else {
      /* Single broadcast value: {"pwm": 500} */
      const char *col = strchr(p, ':');
      if (col && parse_json_int(col - 5, "\"pwm\"", &val)) {
        robot_set_all_motors((int16_t)val);
        snprintf(s_ack_buf, sizeof(s_ack_buf),
                 "{\"status\":\"OK\",\"pwm\":[%d,%d,%d,%d]}\r\n",
                 g_robot_state.motors.pwm[0], g_robot_state.motors.pwm[1], g_robot_state.motors.pwm[2],
                 g_robot_state.motors.pwm[3]);
        s_pending_ack = true;
        return;
      }
    }
  }

  /* 3. Check for broadcast speed: {"speed": 500} */
  if (parse_json_int(cmd, "\"speed\"", &val)) {
    robot_set_all_motors((int16_t)val);
    snprintf(s_ack_buf, sizeof(s_ack_buf),
             "{\"status\":\"OK\",\"pwm\":[%d,%d,%d,%d]}\r\n", g_robot_state.motors.pwm[0],
             g_robot_state.motors.pwm[1], g_robot_state.motors.pwm[2], g_robot_state.motors.pwm[3]);
    s_pending_ack = true;
    return;
  }

  /* 4. Fallback: Raw numeric input (e.g. "50" or "-80" from serial terminal) */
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
             "{\"status\":\"OK\",\"pwm\":[%d,%d,%d,%d]}\r\n", g_robot_state.motors.pwm[0],
             g_robot_state.motors.pwm[1], g_robot_state.motors.pwm[2], g_robot_state.motors.pwm[3]);
    s_pending_ack = true;
    return;
  }

  /* Unrecognized command */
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
  /* 1. Initialize 3 Dead Wheel Encoders (TIM4, TIM3, TIM2) */
  encoder_init(&htim4, &htim3, &htim2);

  /* 2. Initialize 4x MD30C Motor Drivers (PWM on TIM5 CH1..CH4, DIR on GPIOB) */
  motor_config_t my_motors[4] = {
      {TIM_CHANNEL_1, DIR1_GPIO_Port, DIR1_Pin}, /* M1: PA0 (TIM5_CH1), DIR: PB0 */
      {TIM_CHANNEL_2, DIR2_GPIO_Port, DIR2_Pin}, /* M2: PA1 (TIM5_CH2), DIR: PB1 */
      {TIM_CHANNEL_3, DIR3_GPIO_Port, DIR3_Pin}, /* M3: PA2 (TIM5_CH3), DIR: PB2 */
      {TIM_CHANNEL_4, DIR4_GPIO_Port, DIR4_Pin}  /* M4: PA3 (TIM5_CH4), DIR: PB12 */
  };
  motor_init(&htim5, my_motors);

  BNO085_RobotInit();

  /* 4. Initialize FrSky SmartPort current sensor on PA7 (DWT-timed bit-bang). */
  SPort_Init();

  /* 5. Initialize DWT cycle counter and Segger RTT non-blocking telemetry */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  RTT_Init();

  printf("\r\n====================================================\r\n");
  printf("  KARMA BaseCode V%s SEGGER RTT TELEMETRY ONLINE  \r\n", FIRMWARE_VERSION);
  printf("  Core Clock: %lu MHz | RTT Buffer: %u bytes      \r\n",
         (unsigned long)(SystemCoreClock / 1000000UL), (unsigned)RTT_UP_BUFFER_SIZE);
  printf("  Protocol: Teleplot '>key:value\\n' stream           \r\n");
  printf("  Farpatch BMP Wi-Fi RTT Server Ready                 \r\n");
  printf("====================================================\r\n\r\n");
  strncpy((char *)g_bmp_telemetry.status_banner, "SYS: RTT TELEMETRY ACTIVE",
          sizeof(g_bmp_telemetry.status_banner) - 1);

  s_last_telemetry_tick = HAL_GetTick();
  s_last_rtt_tick = s_last_telemetry_tick;
}

void robot_loop(void) {
  uint32_t now_ms = HAL_GetTick();
  loop_counter++;
  cpu_cycles = DWT->CYCCNT;

  BNO085_RobotUpdate(now_ms);
  SPort_Update(now_ms);
  encoder_update();
  robot_service_rx();

  g_bmp_telemetry.uptime_ms    = now_ms;
  g_bmp_telemetry.uptime_sec   = now_ms / 1000U;
  g_bmp_telemetry.loop_counter = loop_counter;
  g_bmp_telemetry.cpu_cycles   = cpu_cycles;

  /* Non-blocking Segger RTT Telemetry Broadcast (Zero CPU stall) */
  if (rtt_telemetry_enable &&
      (now_ms - s_last_rtt_tick >= rtt_telemetry_period_ms)) {
    s_last_rtt_tick = now_ms;
    robot_send_rtt_telemetry(now_ms);
  }

  /* Service immediate command acknowledgment */
  if (s_pending_ack) {
    if (CDC_Transmit_FS((uint8_t *)s_ack_buf, (uint16_t)strlen(s_ack_buf)) ==
        USBD_OK) {
      s_pending_ack = false;
    }
  }

  /* 3. Periodic JSON Telemetry Output (50 Hz / 20 ms) */
  if (!s_pending_ack &&
      (HAL_GetTick() - s_last_telemetry_tick >= TELEMETRY_INTERVAL_MS)) {
    s_last_telemetry_tick = HAL_GetTick();
    uint32_t t_ms = s_last_telemetry_tick;

    /* Serialize values already computed and published by the drivers. */
    int len = snprintf(
          s_tx_buf, sizeof(s_tx_buf),
          "{\"t\":%lu,\"yaw\":%.2f,\"ax\":%.2f,\"ay\":%.2f,\"wx\":%.2f,\"wy\":%.2f,"
          "\"e1\":%ld,\"e2\":%ld,\"e3\":%ld,\"ok\":%d,\"pwm\":[%d,%d,%d,%d],"
          "\"cur\":%.2f,\"vb\":%.2f,\"cs\":%d}\r\n",
          (unsigned long)t_ms, g_robot_state.imu.yaw_deg,
          g_robot_state.imu.accel_mps2.x, g_robot_state.imu.accel_mps2.y,
          g_robot_state.imu.gyro_radps.x, g_robot_state.imu.gyro_radps.y,
          (long)g_robot_state.encoders.count[0],
          (long)g_robot_state.encoders.count[1], (long)g_robot_state.encoders.count[2],
          g_robot_state.imu.initialized ? 1 : 0, g_robot_state.motors.pwm[0], g_robot_state.motors.pwm[1], g_robot_state.motors.pwm[2],
          g_robot_state.motors.pwm[3],
          g_robot_state.power.current_amps, g_robot_state.power.voltage_volts,
          g_robot_state.power.current_online ? 1 : 0);

    if (len > 0 && (size_t)len < sizeof(s_tx_buf)) {
      if (CDC_Transmit_FS((uint8_t *)s_tx_buf, (uint16_t)len) == USBD_OK) {
        cdc_tx_packets++;
        g_bmp_telemetry.cdc_tx_packets = cdc_tx_packets;
      }
    }
  }
}
