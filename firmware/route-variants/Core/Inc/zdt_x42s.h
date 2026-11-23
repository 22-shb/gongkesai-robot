/**
  ******************************************************************************
  * @file    zdt_x42s.h
  * @brief   ZDT X42S driver with Emm motion and vendor-protocol diagnostics
  *
  * New chassis (confirmed 2026-10-06; front = vehicle forward direction):
  * USART2: PD5/PD6, right front = 3, right rear = 4.
  * USART3: PD8/PD9, left front = 2, left rear = 1.
  * Both buses use 115200 8N1 and are initialized by CubeMX.
  ******************************************************************************
  */

#ifndef ZDT_X42S_H
#define ZDT_X42S_H

#include "stm32f4xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ZDT_CHECKSUM_FIXED_6B (0)
#define ZDT_CHECKSUM_XOR      (1)
#define ZDT_CHECKSUM_MODE     ZDT_CHECKSUM_FIXED_6B

/* Minimum silence between two transmitted command frames on the same bus. */
#define ZDT_FRAME_GAP_MS (3U)

/* 0: position command unit is 0.1 degree; 1: unit is 0.01 degree. */
#define ZDT_POS_ANGLE_X10 (0)

#define ZDT_MAX_SPEED_DRPM (30000U)
#define ZDT_FRAME_MAX_LEN  (24U)
#define ZDT_EMM_PULSES_PER_REV (3200U)

typedef enum
{
  ZDT_BUS_RIGHT = 0,
  ZDT_BUS_LEFT  = 1,
  ZDT_BUS_ARM   = 2 /* UART4 PC10/PC11, arm IDs 1/2/3; independent of chassis. */
} zdt_bus_t;

typedef enum
{
  ZDT_DIR_CW  = 0,
  ZDT_DIR_CCW = 1
} zdt_dir_t;

typedef enum
{
  ZDT_MOVE_REL_LAST = 0,
  ZDT_MOVE_ABS_ZERO = 1,
  ZDT_MOVE_REL_NOW  = 2
} zdt_move_mode_t;

typedef enum
{
  ZDT_SYNC_NOW   = 0,
  ZDT_SYNC_CACHE = 1
} zdt_sync_t;

typedef enum
{
  ZDT_WHEEL_LF = 1,
  ZDT_WHEEL_LR = 2,
  ZDT_WHEEL_RF = 3,
  ZDT_WHEEL_RR = 4
} zdt_wheel_t;

/* Logical wheel IDs above are NOT motor addresses. New chassis address map:
 * LF=2, LR=1 on USART3; RF=3, RR=4 on USART2.
 * Keep wheel IDs stable for control arrays and wheel iteration. */
#define ZDT_MOTOR_ADDR_LF (2U)
#define ZDT_MOTOR_ADDR_LR (1U)
#define ZDT_MOTOR_ADDR_RF (3U)
#define ZDT_MOTOR_ADDR_RR (4U)

typedef struct
{
  uint16_t firmware_version;
  uint8_t hardware_series;
  uint8_t hardware_type;
  uint8_t hardware_version;
} zdt_version_t;

#define ZDT_REPLY_OK        (0x02U)
#define ZDT_REPLY_AT_ZERO   (0x12U)
#define ZDT_REPLY_AT_LIMIT  (0x22U)
#define ZDT_REPLY_ERR_PARAM (0xE2U)
#define ZDT_REPLY_ERR_FRAME (0xEEU)
#define ZDT_REPLY_DONE      (0x9FU)

#define ZDT_STATUS_ENABLED       (0x01U)
#define ZDT_STATUS_IN_POSITION   (0x02U)
#define ZDT_STATUS_STALL         (0x04U)
#define ZDT_STATUS_STALL_PROTECT (0x08U)

#define ZDT_OPTION_MOTOR_09_DEG (0x01U)
#define ZDT_OPTION_FIRMWARE_EMM (0x02U)
#define ZDT_OPTION_CLOSED_LOOP  (0x04U)
#define ZDT_OPTION_DIR_CCW      (0x10U)
#define ZDT_OPTION_BUTTON_LOCK  (0x20U)
#define ZDT_OPTION_INPUT_X10    (0x80U)

static inline bool ZDT_SpeedIsValid(uint16_t speed_drpm)
{
  return speed_drpm <= ZDT_MAX_SPEED_DRPM;
}

static inline uint16_t ZDT_RpmToDrpm(float rpm)
{
  if (rpm != rpm)
  {
    return 0U;
  }
  if (rpm < 0.0f)
  {
    rpm = -rpm;
  }
  if (rpm > 3000.0f)
  {
    rpm = 3000.0f;
  }
  return (uint16_t)((rpm * 10.0f) + 0.5f);
}

static inline uint32_t ZDT_DegToDdeg(float deg)
{
  float scale;
  float magnitude;
  float scaled;

  if (deg != deg)
  {
    return 0U;
  }

  magnitude = (deg < 0.0f) ? -deg : deg;
#if (ZDT_POS_ANGLE_X10 != 0)
  scale = 100.0f;
#else
  scale = 10.0f;
#endif
  scaled = (magnitude * scale) + 0.5f;
  if (scaled >= 4294967295.0f)
  {
    return UINT32_MAX;
  }
  return (uint32_t)scaled;
}

HAL_StatusTypeDef ZDT_Init(void);

HAL_StatusTypeDef ZDT_SetSpeed(zdt_bus_t bus, uint8_t addr, zdt_dir_t dir,
                               uint16_t accel_rpms, uint16_t speed_drpm,
                               zdt_sync_t sync);
HAL_StatusTypeDef ZDT_SetSpeedEmm(zdt_bus_t bus, uint8_t addr,
                                  zdt_dir_t dir, uint16_t speed_rpm,
                                  uint8_t accel_grade, zdt_sync_t sync);

HAL_StatusTypeDef ZDT_MovePosition(zdt_bus_t bus, uint8_t addr, zdt_dir_t dir,
                                   uint16_t accel_rpms,
                                   uint16_t decel_rpms,
                                   uint16_t max_speed_drpm,
                                   uint32_t position_ddeg,
                                   zdt_move_mode_t mode, zdt_sync_t sync);

/* Emm firmware position frame: RPM + acceleration grade + pulse count. */
HAL_StatusTypeDef ZDT_MovePositionEmm(zdt_bus_t bus, uint8_t addr,
                                      zdt_dir_t dir, uint16_t speed_rpm,
                                      uint8_t accel_grade,
                                      uint32_t pulse_count,
                                      zdt_move_mode_t mode,
                                      zdt_sync_t sync);

HAL_StatusTypeDef ZDT_Enable(zdt_bus_t bus, uint8_t addr, bool enable,
                             zdt_sync_t sync);
HAL_StatusTypeDef ZDT_Stop(zdt_bus_t bus, uint8_t addr, zdt_sync_t sync);
HAL_StatusTypeDef ZDT_ClearPosition(zdt_bus_t bus, uint8_t addr);
HAL_StatusTypeDef ZDT_TriggerSync(zdt_bus_t bus);

/* Read commands always require a unicast address in the range 1..255. */
HAL_StatusTypeDef ZDT_ReadVersion(zdt_bus_t bus, uint8_t addr,
                                  zdt_version_t *version,
                                  uint32_t timeout_ms);
/* Returns signed RAW firmware position units, without conversion:
 * Emm: 65536 units/rev; X: 0.1 degree/unit. The legacy parameter name below
 * does not specify the unit. Position-command pulse units are independent. */
HAL_StatusTypeDef ZDT_ReadPosition(zdt_bus_t bus, uint8_t addr,
                                   int64_t *position_ddeg,
                                   uint32_t timeout_ms);
/* Calibrated single-turn ABSOLUTE encoder, 0..65535 -> 0..360 degrees.
 * Does not retain a multi-turn count. Query does not enable or move motors. */
HAL_StatusTypeDef ZDT_ReadEncoder(zdt_bus_t bus, uint8_t addr,
                                  uint16_t *encoder, uint32_t timeout_ms);
HAL_StatusTypeDef ZDT_ReadStatusFlags(zdt_bus_t bus, uint8_t addr,
                                      uint8_t *flags,
                                      uint32_t timeout_ms);
HAL_StatusTypeDef ZDT_ReadOptionFlags(zdt_bus_t bus, uint8_t addr,
                                      uint8_t *flags,
                                      uint32_t timeout_ms);

/* Control reply: Addr + expected_code + status + checksum (four bytes). */
HAL_StatusTypeDef ZDT_WaitReply(zdt_bus_t bus, uint8_t addr,
                                uint8_t expected_code, uint8_t *reply_code,
                                uint32_t timeout_ms);

bool ZDT_WheelGetBusAddr(zdt_wheel_t wheel, zdt_bus_t *bus, uint8_t *addr);
void ZDT_DrainRx(zdt_bus_t bus);

HAL_StatusTypeDef ZDT_WheelEnable(zdt_wheel_t wheel, bool enable);
HAL_StatusTypeDef ZDT_WheelSetSpeed(zdt_wheel_t wheel, zdt_dir_t dir,
                                    uint16_t accel_rpms,
                                    uint16_t speed_drpm);
HAL_StatusTypeDef ZDT_WheelSetSpeedEmm(zdt_wheel_t wheel, zdt_dir_t dir,
                                       uint16_t speed_rpm,
                                       uint8_t accel_grade);
HAL_StatusTypeDef ZDT_WheelMovePosition(zdt_wheel_t wheel, zdt_dir_t dir,
                                        uint16_t accel_rpms,
                                        uint16_t decel_rpms,
                                        uint16_t max_speed_drpm,
                                        uint32_t position_ddeg,
                                        zdt_move_mode_t mode);
HAL_StatusTypeDef ZDT_WheelMovePositionEmm(zdt_wheel_t wheel,
                                           zdt_dir_t dir,
                                           uint16_t speed_rpm,
                                           uint8_t accel_grade,
                                           uint32_t pulse_count,
                                           zdt_move_mode_t mode);
HAL_StatusTypeDef ZDT_WheelStop(zdt_wheel_t wheel);
/* Foreground only. Share read-only retries across one map update. */
void ZDT_SetWheelReadRetryBudget(uint8_t retries);
/* Same raw-unit contract as ZDT_ReadPosition(). */
HAL_StatusTypeDef ZDT_WheelReadPosition(zdt_wheel_t wheel,
                                        int64_t *position_ddeg,
                                        uint32_t timeout_ms);
HAL_StatusTypeDef ZDT_WheelReadStatusFlags(zdt_wheel_t wheel,
                                           uint8_t *flags,
                                           uint32_t timeout_ms);
HAL_StatusTypeDef ZDT_WheelReadOptionFlags(zdt_wheel_t wheel,
                                           uint8_t *flags,
                                           uint32_t timeout_ms);

/* Four-wheel Emm chassis helpers.  accel_grade is the Emm acceleration
 * grade (0 = direct start, 1..255 = progressively shorter acceleration). */
HAL_StatusTypeDef ZDT_ChassisEnable(bool enable);
HAL_StatusTypeDef ZDT_ChassisForwardSpeedEmm(uint16_t speed_rpm,
                                              uint8_t accel_grade);
HAL_StatusTypeDef ZDT_ChassisForwardPositionEmm(uint16_t speed_rpm,
                                                 uint8_t accel_grade,
                                                 uint32_t pulse_count);
HAL_StatusTypeDef ZDT_ChassisStop(void);

static inline HAL_StatusTypeDef ZDT_MovePositionDeg(
    zdt_bus_t bus, uint8_t addr, float deg, float max_rpm,
    uint16_t accel_rpms, uint16_t decel_rpms, zdt_move_mode_t mode)
{
  zdt_dir_t dir;

  if ((deg != deg) || (max_rpm != max_rpm))
  {
    return HAL_ERROR;
  }
  dir = (deg >= 0.0f) ? ZDT_DIR_CW : ZDT_DIR_CCW;
  return ZDT_MovePosition(bus, addr, dir, accel_rpms, decel_rpms,
                          ZDT_RpmToDrpm(max_rpm), ZDT_DegToDdeg(deg), mode,
                          ZDT_SYNC_NOW);
}

static inline HAL_StatusTypeDef ZDT_SetSpeedRpm(zdt_bus_t bus, uint8_t addr,
                                                float rpm,
                                                uint16_t accel_rpms)
{
  zdt_dir_t dir;

  if (rpm != rpm)
  {
    return HAL_ERROR;
  }
  dir = (rpm >= 0.0f) ? ZDT_DIR_CW : ZDT_DIR_CCW;
  return ZDT_SetSpeed(bus, addr, dir, accel_rpms, ZDT_RpmToDrpm(rpm),
                      ZDT_SYNC_NOW);
}

uint8_t ZDT_BuildSpeedFrame(uint8_t *buf, uint8_t addr, zdt_dir_t dir,
                            uint16_t accel_rpms, uint16_t speed_drpm,
                            zdt_sync_t sync);
uint8_t ZDT_BuildEmmPositionFrame(uint8_t *buf, uint8_t addr,
                                  zdt_dir_t dir, uint16_t speed_rpm,
                                  uint8_t accel_grade,
                                  uint32_t pulse_count,
                                  zdt_move_mode_t mode,
                                  zdt_sync_t sync);
uint8_t ZDT_BuildEmmSpeedFrame(uint8_t *buf, uint8_t addr,
                               zdt_dir_t dir, uint16_t speed_rpm,
                               uint8_t accel_grade, zdt_sync_t sync);
HAL_StatusTypeDef ZDT_SendMulti(zdt_bus_t bus, const uint8_t *sub_frames,
                                uint16_t total_len);

#ifdef __cplusplus
}
#endif

#endif /* ZDT_X42S_H */
