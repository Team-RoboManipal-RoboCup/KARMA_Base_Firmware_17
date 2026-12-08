/**
  ******************************************************************************
  * @file    rtt_telemetry.c
  * @brief   Lock-Free Non-Blocking Segger RTT Driver Implementation
  ******************************************************************************
  */

#include "config.h"
#include "rtt_telemetry.h"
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
