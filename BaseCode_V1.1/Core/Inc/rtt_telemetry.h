/**
  ******************************************************************************
  * @file    rtt_telemetry.h
  * @brief   Zero-Overhead Non-Blocking Segger RTT Telemetry Driver
  *          Provides lock-free Teleplot streaming over SWD to Black Magic Probe / Farpatch.
  *
  *          Usage:
  *          1. Call RTT_Init() once after clock initialization.
  *          2. Stream any variable at any frequency without CPU blocking:
  *             RTT_PlotFloat("yaw", yaw_deg, 2);
  *             RTT_PlotInt("e1", enc_count);
  *             RTT_PlotUInt("cycles", DWT->CYCCNT);
  ******************************************************************************
  */

#ifndef __RTT_TELEMETRY_H__
#define __RTT_TELEMETRY_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>
#include "config.h"

/* SEGGER RTT buffer size lives in config.h */

/* SEGGER RTT Structures */
typedef struct {
  const char*        sName;         /* Buffer name: "Terminal" */
  char*              pBuffer;       /* Pointer to ring buffer */
  unsigned           SizeOfBuffer;  /* Total buffer size in bytes */
  volatile unsigned  WrOff;         /* Write offset (MCU writes here) */
  volatile unsigned  RdOff;         /* Read offset (Probe reads here) */
  unsigned           Flags;         /* 0 = NO_BLOCK_SKIP (Never stalls CPU) */
} SEGGER_RTT_BUFFER_UP;

typedef struct {
  const char*        sName;
  char*              pBuffer;
  unsigned           SizeOfBuffer;
  volatile unsigned  WrOff;
  volatile unsigned  RdOff;
  unsigned           Flags;
} SEGGER_RTT_BUFFER_DOWN;

typedef struct {
  char                    acID[16];           /* Signature: "SEGGER RTT\0\0\0\0\0\0" */
  int                     MaxNumUpBuffers;    /* 1 */
  int                     MaxNumDownBuffers;  /* 1 */
  SEGGER_RTT_BUFFER_UP    aUp[1];
  SEGGER_RTT_BUFFER_DOWN  aDown[1];
} SEGGER_RTT_CB;

/* The exported RTT Control Block symbol discovered by BMP / Farpatch / GDB */
extern SEGGER_RTT_CB _SEGGER_RTT;

/* Live-inspectable & tunable BMP/Farpatch telemetry globals (GDB / RTT) */
typedef struct {
  volatile uint32_t uptime_ms;
  volatile uint32_t uptime_sec;
  volatile uint32_t loop_counter;
  volatile uint32_t cpu_cycles;
  volatile uint32_t rtt_tx_packets;
  volatile uint32_t cdc_tx_packets;
  char              status_banner[40];
} BmpTelemetry_t;

extern volatile BmpTelemetry_t g_bmp_telemetry;
extern volatile uint32_t       loop_counter;
extern volatile uint32_t       cpu_cycles;
extern volatile uint8_t        rtt_telemetry_enable;
extern volatile uint32_t       rtt_telemetry_period_ms;
extern volatile uint32_t       rtt_tx_packets;
extern volatile uint32_t       cdc_tx_packets;

/* Robot-level RTT lifecycle (mirrors BNO085_RobotInit / BNO085_RobotUpdate) */
void     RTT_RobotInit(void);
void     RTT_RobotUpdate(uint32_t now_ms);
void     RTT_RecordCdcTx(void);

/* Lifecycle & Low-Level Writing */
void     RTT_Init(void);
unsigned RTT_Write(const char* pData, unsigned NumBytes);
void     RTT_Print(const char *str);
void     RTT_Printf(const char *fmt, ...);

/* High-Speed Teleplot Protocol Telemetry (">key:value\n") */
void     RTT_PlotInt(const char *key, int32_t val);
void     RTT_PlotUInt(const char *key, uint32_t val);
void     RTT_PlotFloat(const char *key, float val, uint8_t decimals);
void     RTT_PlotBool(const char *key, uint8_t val);

#ifdef __cplusplus
}
#endif

#endif /* __RTT_TELEMETRY_H__ */
