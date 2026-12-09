/**
  ******************************************************************************
  * @file    rtt_telemetry.c
  * @brief   Lock-Free Non-Blocking Segger RTT Driver Implementation
  ******************************************************************************
  */

#include "config.h"
#include "rtt_telemetry.h"
#include "main.h"
#include "robot_state.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#if defined(__arm__) || defined(__GNUC__)
  #ifndef __DMB
    #define __DMB() __asm volatile ("dmb 0xF" ::: "memory")
  #endif
#else
  #define __DMB()
#endif

/* Statically allocated buffer for Channel 0 Up-Buffer */
static char _acUpBuffer[RTT_UP_BUFFER_SIZE] __attribute__((aligned(4)));

/*
 * Initialized statically in .data section so BMP/Farpatch RTT scanner
 * immediately detects the "SEGGER RTT" signature upon probe attach.
 */
__attribute__((used, aligned(4))) SEGGER_RTT_CB _SEGGER_RTT = {
  .acID = "SEGGER RTT",
  .MaxNumUpBuffers = 1,
  .MaxNumDownBuffers = 1,
  .aUp = {
    {
      .sName = "Terminal",
      .pBuffer = _acUpBuffer,
      .SizeOfBuffer = sizeof(_acUpBuffer),
      .WrOff = 0,
      .RdOff = 0,
      .Flags = 0 /* 0 = SEGGER_RTT_MODE_NO_BLOCK_SKIP */
    }
  },
  .aDown = {
    {
      .sName = "Terminal",
      .pBuffer = NULL,
      .SizeOfBuffer = 0,
      .WrOff = 0,
      .RdOff = 0,
      .Flags = 0
    }
  }
};

/**
  * @brief  Initialize RTT ring pointers and re-verify atomic signature in RAM.
  */
void RTT_Init(void)
{
  _SEGGER_RTT.aUp[0].sName        = "Terminal";
  _SEGGER_RTT.aUp[0].pBuffer      = _acUpBuffer;
  _SEGGER_RTT.aUp[0].SizeOfBuffer = sizeof(_acUpBuffer);
  _SEGGER_RTT.aUp[0].WrOff        = 0;
  _SEGGER_RTT.aUp[0].RdOff        = 0;
  _SEGGER_RTT.aUp[0].Flags        = 0;

  _SEGGER_RTT.aDown[0].sName        = "Terminal";
  _SEGGER_RTT.aDown[0].pBuffer      = NULL;
  _SEGGER_RTT.aDown[0].SizeOfBuffer = 0;
  _SEGGER_RTT.aDown[0].WrOff        = 0;
  _SEGGER_RTT.aDown[0].RdOff        = 0;
  _SEGGER_RTT.aDown[0].Flags        = 0;

  _SEGGER_RTT.MaxNumUpBuffers   = 1;
  _SEGGER_RTT.MaxNumDownBuffers = 1;

  /* Zero signature, fill partial, then atomically commit 'S' */
  memset(_SEGGER_RTT.acID, 0, sizeof(_SEGGER_RTT.acID));
  memcpy(&_SEGGER_RTT.acID[1], "EGGER RTT", 9);
  __DMB();
  _SEGGER_RTT.acID[0] = 'S';
  __DMB();
}

/**
  * @brief  Lock-free, non-blocking write to RTT Channel 0 Up-Buffer.
  *         If the buffer cannot hold the full message, it is dropped instantly.
  * @param  pData: Pointer to raw bytes
  * @param  NumBytes: Number of bytes to send
  * @retval Number of bytes written
  */
unsigned RTT_Write(const char* pData, unsigned NumBytes)
{
  if (!pData || NumBytes == 0)
  {
    return 0;
  }

  unsigned WrOff = _SEGGER_RTT.aUp[0].WrOff;
  unsigned RdOff = _SEGGER_RTT.aUp[0].RdOff;
  unsigned Size  = _SEGGER_RTT.aUp[0].SizeOfBuffer;
  unsigned Avail;

  /* Calculate available free space in ring */
  if (WrOff >= RdOff)
  {
    Avail = Size - 1 - (WrOff - RdOff);
  }
  else
  {
    Avail = RdOff - WrOff - 1;
  }

  /* Drop packet if buffer full (NO_BLOCK_SKIP) */
  if (NumBytes > Avail)
  {
    return 0;
  }

  /* Copy into ring buffer (wrap if necessary) */
  unsigned Rem = Size - WrOff;
  if (Rem >= NumBytes)
  {
    memcpy(&_SEGGER_RTT.aUp[0].pBuffer[WrOff], pData, NumBytes);
    WrOff += NumBytes;
    if (WrOff == Size)
    {
      WrOff = 0;
    }
  }
  else
  {
    memcpy(&_SEGGER_RTT.aUp[0].pBuffer[WrOff], pData, Rem);
    memcpy(&_SEGGER_RTT.aUp[0].pBuffer[0], pData + Rem, NumBytes - Rem);
    WrOff = NumBytes - Rem;
  }

  /* Memory barrier before updating write offset so data is visible in RAM */
  __DMB();
  _SEGGER_RTT.aUp[0].WrOff = WrOff;

  return NumBytes;
}

/**
  * @brief  Send null-terminated string over RTT.
  */
void RTT_Print(const char *str)
{
  if (!str) return;
  RTT_Write(str, (unsigned)strlen(str));
}

/**
  * @brief  Standard printf formatted string directly over RTT.
  */
void RTT_Printf(const char *fmt, ...)
{
  char buf[128];
  va_list args;
  va_start(args, fmt);
  int len = vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  if (len > 0)
  {
    if ((unsigned)len > sizeof(buf)) len = sizeof(buf);
    RTT_Write(buf, (unsigned)len);
  }
}

/**
  * @brief  Plot signed integer in Teleplot format: ">key:value\n"
  */
void RTT_PlotInt(const char *key, int32_t val)
{
  char buf[64];
  int len = snprintf(buf, sizeof(buf), ">%s:%ld\n", key, (long)val);
  if (len > 0 && (unsigned)len < sizeof(buf))
  {
    RTT_Write(buf, (unsigned)len);
  }
}

/**
  * @brief  Plot unsigned integer in Teleplot format: ">key:value\n"
  */
void RTT_PlotUInt(const char *key, uint32_t val)
{
  char buf[64];
  int len = snprintf(buf, sizeof(buf), ">%s:%lu\n", key, (unsigned long)val);
  if (len > 0 && (unsigned)len < sizeof(buf))
  {
    RTT_Write(buf, (unsigned)len);
  }
}

/**
  * @brief  Plot float value in Teleplot format: ">key:value\n"
  *         Bypasses GCC nano.specs float suppression via integer decomposition.
  * @param  key: Variable name
  * @param  val: Float value
  * @param  decimals: Decimal precision (1 to 4)
  */
void RTT_PlotFloat(const char *key, float val, uint8_t decimals)
{
  char buf[64];
  if (!isfinite(val))
  {
    return;
  }

  int32_t sign = (val < 0.0f) ? -1 : 1;
  float abs_val = (val < 0.0f) ? -val : val;

  uint32_t mult = 100;
  if (decimals == 1) mult = 10;
  else if (decimals == 2) mult = 100;
  else if (decimals == 3) mult = 1000;
  else if (decimals >= 4) mult = 10000;

  if (abs_val > 2000000000.0f / (float)mult)
  {
    return;
  }

  int32_t int_part = (int32_t)abs_val;
  float rem = abs_val - (float)int_part;

  int32_t frac_part = (int32_t)(rem * (float)mult + 0.5f);
  if (frac_part >= (int32_t)mult)
  {
    int_part++;
    frac_part = 0;
  }

  const char *neg = (sign < 0 && (int_part != 0 || frac_part != 0)) ? "-" : "";
  int len = 0;
  if (decimals == 1)
  {
    len = snprintf(buf, sizeof(buf), ">%s:%s%ld.%01ld\n", key, neg, (long)int_part, (long)frac_part);
  }
  else if (decimals == 2)
  {
    len = snprintf(buf, sizeof(buf), ">%s:%s%ld.%02ld\n", key, neg, (long)int_part, (long)frac_part);
  }
  else if (decimals == 3)
  {
    len = snprintf(buf, sizeof(buf), ">%s:%s%ld.%03ld\n", key, neg, (long)int_part, (long)frac_part);
  }
  else
  {
    len = snprintf(buf, sizeof(buf), ">%s:%s%ld.%04ld\n", key, neg, (long)int_part, (long)frac_part);
  }

  if (len > 0 && (unsigned)len < sizeof(buf))
  {
    RTT_Write(buf, (unsigned)len);
  }
}

/**
  * @brief  Plot boolean / digital state in Teleplot format: ">key:0\n" or ">key:1\n"
  */
void RTT_PlotBool(const char *key, uint8_t val)
{
  char buf[64];
  int len = snprintf(buf, sizeof(buf), ">%s:%u\n", key, val ? 1U : 0U);
  if (len > 0 && (unsigned)len < sizeof(buf))
  {
    RTT_Write(buf, (unsigned)len);
  }
}

/* ============================================================
 * Robot-facing RTT lifecycle & live telemetry streaming
 * ============================================================ */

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

static uint32_t s_last_rtt_tick = 0;

/* Retarget libc printf() to non-blocking Segger RTT Channel 0 */
int __io_putchar(int ch)
{
  char c = (char)ch;
  if (c == '\n')
  {
    char r = '\r';
    RTT_Write(&r, 1);
  }
  RTT_Write(&c, 1);
  return ch;
}

static void rtt_stream_robot_state(uint32_t now_ms)
{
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

void RTT_RobotInit(void)
{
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

  s_last_rtt_tick = HAL_GetTick();
}

void RTT_RobotUpdate(uint32_t now_ms)
{
  loop_counter++;
  cpu_cycles = DWT->CYCCNT;

  g_bmp_telemetry.uptime_ms    = now_ms;
  g_bmp_telemetry.uptime_sec   = now_ms / 1000U;
  g_bmp_telemetry.loop_counter = loop_counter;
  g_bmp_telemetry.cpu_cycles   = cpu_cycles;

  if (rtt_telemetry_enable &&
      (now_ms - s_last_rtt_tick >= rtt_telemetry_period_ms))
  {
    s_last_rtt_tick = now_ms;
    rtt_stream_robot_state(now_ms);
  }
}

void RTT_RecordCdcTx(void)
{
  cdc_tx_packets++;
  g_bmp_telemetry.cdc_tx_packets = cdc_tx_packets;
}
