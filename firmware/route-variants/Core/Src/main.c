/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "arm_motor.h"
#include "arm_action1.h"
#include "arm_button.h"
#include "arm_motor_release.h"
#include "arm_motor_test.h"
#include "arm_chassis_app.h"
#include "bno085_uart.h"
#include "chassis_motion.h"
#include "drivebase.h"
#include "imu.h"
#include "map_path.h"
#include "map_config.h"
#include "motion_control.h"
#include "oled.h"
#include "route_executor.h"
#include "route_table.h"
#include "servo_pwm.h"
#include "turn_control.h"
#include "zdt_motor_test.h"
#include <stdio.h>
#ifndef ARM_IK_TEST_MODE
#define ARM_IK_TEST_MODE (0)
#endif
#if ARM_IK_TEST_MODE
#include "arm_ik.h"
#endif

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* One-shot raised-chassis direction test.  It is intentionally enabled only
 * for the current, user-authorized test; set it back to 0 immediately after
 * recording every wheel's observed CW/CCW direction. */
#define ZDT_RAISED_WHEEL_TEST_ON_BOOT (0)
#define ZDT_RAISED_WHEEL_TEST_DEG     (20.0f)
#define ZDT_RAISED_WHEEL_TEST_RPM     (20.0f)

/* One-shot, user-authorized ground-direction check.  Positive means the
 * configured vehicle-frame left turn.  Set this back to 0 after this boot. */
#define TURN_GROUND_TEST_ON_BOOT       (0)
#define TURN_GROUND_TEST_ANGLE_DEG     (270.0f)
#define TURN_GROUND_TEST_MAX_RPM       (15U)

/* Milestone 5: repeat-turn error statistics.  Runs TURN_REPEAT_COUNT
 * alternating left/right turns and reports mean/min/max/mean-abs of the
 * final-angle error on the OLED.  Motors stay enabled across turns. */
#define TURN_REPEAT_TEST_ON_BOOT       (0)
#define TURN_REPEAT_ANGLE_DEG          (90.0f)
#define TURN_REPEAT_COUNT              (6)
#define TURN_REPEAT_MAX_RPM            (15U)
#define TURN_REPEAT_SETTLE_MS          (1000U)

/* Chassis boot motion disabled while commissioning the arm (2026-10-07). */
#define PATH_TEST_ON_BOOT   (0)
/* Map distances and speed are preserved in map_config.h/map_path.c. */

/* Stage 05 commissioning route.  Keep disabled for normal power-up; enabling
 * it authorizes 500 mm, +90 deg, 500 mm, 0 deg motion after fresh IMU and all
 * four motor feedback channels are healthy. */
#define ROUTE_TEST_ON_BOOT             (0)
#define ROUTE_TEST_START_SEGMENT       (0U)

/* 自检结果在 OLED 上停留的时间, 毫秒 */
#define ZDT_MOTOR_TEST_HOLD_MS (0U)

#if ((ARM_READ_ONLY_MODE + ARM_CHASSIS_SEQUENCE_MODE + PATH_TEST_ON_BOOT + ROUTE_TEST_ON_BOOT + TURN_GROUND_TEST_ON_BOOT + \
      TURN_REPEAT_TEST_ON_BOOT + ZDT_RAISED_WHEEL_TEST_ON_BOOT) > 1)
#error "Select only one boot mode (arm-only or chassis motion)"
#endif
#if ARM_MANUAL_RELEASE_ON_BOOT && (!ARM_READ_ONLY_MODE || ARM_SINGLE_MOTOR_TEST_MODE)
#error "Hand teaching requires the arm-only loop without motion testing"
#endif
#if ARM_CHASSIS_SEQUENCE_MODE && (ARM_MANUAL_RELEASE_ON_BOOT || ARM_SINGLE_MOTOR_TEST_MODE)
#error "Combined sequence uses its own initialization, select no arm-only mode"
#endif
#if ARM_ACTION1_MODE && (!ARM_READ_ONLY_MODE || !ARM_MANUAL_RELEASE_ON_BOOT || \
                         ARM_SINGLE_MOTOR_TEST_MODE || ARM_CHASSIS_SEQUENCE_MODE || \
                         SERVO_PWM_TEST_ON_BOOT)
#error "Taught arm action requires only the hand-teaching arm mode"
#endif
#if ARM_CHASSIS_TEACH_MODE && (!ARM_CHASSIS_SEQUENCE_MODE || ARM_READ_ONLY_MODE || \
                               SERVO_PWM_TEST_ON_BOOT)
#error "Combined taught action requires the chassis sequence target"
#endif
#if ARM_IK_TEST_MODE && (!ARM_ACTION1_MODE || !ARM_READ_ONLY_MODE || \
                             !ARM_MANUAL_RELEASE_ON_BOOT || ARM_CHASSIS_SEQUENCE_MODE)
#error "IK probe requires the isolated hand-teaching arm target"
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Watch this in the debugger: HAL_OK means the OLED acknowledged address 0x3C. */
static volatile HAL_StatusTypeDef oled_probe_status = HAL_ERROR;
static volatile HAL_StatusTypeDef bno085_uart_init_status = HAL_ERROR;
static bno085_rvc_data_t bno085_data;
static bno085_uart_status_t bno085_status;
static turn_status_t turn_status;
static chassis_motion_status_t chassis_status;
static bool bno085_has_data = false;
static bool bno085_sample_pending = false;
static bool turn_drivers_checked = false;
static bool turn_stop_seen = false;
static uint32_t oled_last_update_tick = 0U;
static char oled_line[24];
#if (ARM_READ_ONLY_MODE != 0)
/* Read these with Keil Watch. Set only arm_capture_request to 1 to capture.
 * No persistent writes. The selected motor test is separately gated by
 * ARM_SINGLE_MOTOR_TEST_MODE; the pure read-only target sets it to 0. */
volatile HAL_StatusTypeDef arm_init_status = HAL_ERROR;
volatile HAL_StatusTypeDef arm_chassis_inhibit_status = HAL_ERROR;
volatile HAL_StatusTypeDef arm_read_status[ARM_MOTOR_COUNT];
volatile HAL_StatusTypeDef arm_version_status[ARM_MOTOR_COUNT];
volatile ArmMotorReading arm_readings[ARM_MOTOR_COUNT];
volatile zdt_version_t arm_versions[ARM_MOTOR_COUNT];
volatile uint8_t arm_capture_request = 0U;
volatile uint8_t arm_capture_valid = 0U;
volatile HAL_StatusTypeDef arm_capture_status = HAL_OK;
volatile ArmMotorPose arm_initial_pose;
#if (ARM_ACTION1_MODE != 0)
volatile ArmAction1Status arm_action_status;
volatile uint8_t arm_action_request = 0U; /* Watch: 1=zero, 2=next, 9=stop, 10=zero+start. */
volatile HAL_StatusTypeDef arm_action_request_status = HAL_OK;
volatile HAL_StatusTypeDef arm_servo_status = HAL_ERROR;
#if ARM_IK_TEST_MODE
volatile ArmIK_Status arm_ik_status = ARM_IK_INVALID_ARGUMENT;
volatile ArmIK_Result arm_ik_result;
static bool arm_ik_ready = false;
#endif
#endif
#if (ARM_MANUAL_RELEASE_ON_BOOT != 0)
volatile ArmMotorReleaseStatus arm_release_status;
#endif
#if (ARM_SINGLE_MOTOR_TEST_MODE != 0)
volatile ArmMotorTestStatus arm_motion_test_status;
/* After the one-shot boot test, set 1/2/3 here to request a selected axis.
 * Requests are processed only while idle and chassis stop transmissions passed. */
volatile uint8_t arm_motion_test_request_id = 0U;
#endif
#endif
/* Watch these in the debugger when commissioning the motor buses. */
static volatile HAL_StatusTypeDef zdt_init_status = HAL_ERROR;
static volatile HAL_StatusTypeDef zdt_motion_test_status = HAL_OK;
static uint8_t zdt_motor_test_ok = 0U;
/* Milestone 5 repeat-turn statistics state. */
static bool turn_repeat_active = false;
static bool turn_repeat_waiting_done = false;
static bool turn_repeat_stats_shown = false;
static uint8_t turn_repeat_completed = 0U;
static uint8_t turn_repeat_fault_count = 0U;
static float turn_repeat_errors[TURN_REPEAT_COUNT];
static uint32_t turn_repeat_done_tick = 0U;
#if (ROUTE_TEST_ON_BOOT != 0)
static RouteStatus route_status;
static bool route_start_pending = false;
#endif
#if (PATH_TEST_ON_BOOT != 0)
static MapStatus map_status;
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if ARM_IK_TEST_MODE
static bool Arm_IK_Prepare(void)
{
  ArmIK_Config config;
  ArmIK_Result result;
  int32_t offsets[ARM_MOTOR_COUNT];
  uint8_t i;
  arm_ik_ready = false;
  /* ArmAction1_ConfirmZero already captured the actual motor-frame readings.
   * Solve in a zero-relative frame; the controller adds these offsets to its
   * captured base, so  encoder readings need not be zero or known in advance. */
  arm_ik_status = ArmIK_Init(&config, 0.0f, 0.0f, 0.0f);
  if (arm_ik_status != ARM_IK_OK) { return false; }
  arm_ik_status = ArmIK_Solve(&config, 120.0f, 0.0f, 110.0f,
                             ARM_IK_ELBOW_NEGATIVE, &result);
  if (arm_ik_status != ARM_IK_OK) { return false; }
  for (i = 0U; i < ARM_MOTOR_COUNT; i++)
  {
    float cdeg = (result.motor_deg[i] - config.motor_ref_deg[i]) * 100.0f;
    if (cdeg < -2500.0f || cdeg > 2500.0f)
    { arm_ik_status = ARM_IK_INVALID_ARGUMENT; return false; }
    offsets[i] = (int32_t)(cdeg < 0.0f ? cdeg - 0.5f : cdeg + 0.5f);
  }
  /* This probe is only the approved 10 mm downward displacement. */
  if (offsets[0] != 0 || offsets[1] < -2500 || offsets[1] > -1800 ||
      offsets[2] < 0 || offsets[2] > 200)
  { arm_ik_status = ARM_IK_INVALID_ARGUMENT; return false; }
  if (!ArmAction1_SetActionOffsetsCdeg(offsets)) { return false; }
  arm_ik_result = result;
  arm_ik_ready = true;
  return true;
}
#endif
#if (ARM_READ_ONLY_MODE != 0)
static void Arm_ReadOnly_Show(void)
{
  uint8_t index;
  OLED_NewFrame();
#if (ARM_SINGLE_MOTOR_TEST_MODE != 0)
  (void)snprintf(oled_line, sizeof(oled_line), "TEST M%u R2 PC10/11",
                (unsigned int)ARM_TEST_BOOT_AXIS_ID);
#endif
  OLED_PrintASCIIString(0U, 0U,
#if ARM_IK_TEST_MODE
                        "ARM IK CH1 20",
#elif (ARM_ACTION1_MODE != 0)
                        "ARM TEACH CH1 20",
#elif (ARM_SINGLE_MOTOR_TEST_MODE != 0)
                        oled_line,
#elif (ARM_MANUAL_RELEASE_ON_BOOT != 0)
                        "ARM HAND PC10/11",
#else
                        "ARM READ PC10/11",
#endif
                        &afont8x6,
                        OLED_COLOR_NORMAL);
  for (index = 0U; index < ARM_MOTOR_COUNT; index++)
  {
    if (arm_read_status[index] == HAL_OK)
    {
      /* Integer formatting avoids ARMCC's optional printf float support. */
      int64_t cdeg = arm_readings[index].position_units * 36000 / 65536;
      int64_t magnitude;
#if (ARM_ACTION1_MODE != 0)
      if (arm_action_status.zero_valid)
      {
        cdeg = (arm_readings[index].position_units - arm_action_status.base[index]) *
            36000 / 65536;
      }
#endif
      magnitude = (cdeg < 0) ? -cdeg : cdeg;
      if (magnitude > 99999999)
      {
        (void)snprintf(oled_line, sizeof(oled_line), "M%u: SEE WATCH",
                       (unsigned int)(index + 1U));
      }
      else
      {
        (void)snprintf(oled_line, sizeof(oled_line), "M%u:%c%ld.%02ld",
                       (unsigned int)(index + 1U), (cdeg < 0) ? '-' : '+',
                       (long)(magnitude / 100), (long)(magnitude % 100));
#if (ARM_MANUAL_RELEASE_ON_BOOT != 0)
        /* Only a current successful query is allowed to label an axis FREE. */
        (void)snprintf(oled_line, sizeof(oled_line), "M%u:%c%ld.%02ld %s",
                       (unsigned int)(index + 1U), (cdeg < 0) ? '-' : '+',
                       (long)(magnitude / 100), (long)(magnitude % 100),
                       (arm_readings[index].motor_flags & ZDT_STATUS_ENABLED) ?
                       "HOLD" : "FREE");
#endif
      }
    }
    else
    {
      (void)snprintf(oled_line, sizeof(oled_line), "M%u: %s",
                     (unsigned int)(index + 1U),
                     (arm_read_status[index] == HAL_BUSY) ? "WAIT" :
                     (arm_read_status[index] == HAL_TIMEOUT) ? "TIMEOUT" : "ERROR");
    }
    OLED_PrintASCIIString(0U, (uint8_t)(12U + index * 12U), oled_line,
                          &afont12x6, OLED_COLOR_NORMAL);
  }
#if (ARM_SINGLE_MOTOR_TEST_MODE != 0)
  if (arm_motion_test_status.state == ARM_TEST_FAULT)
  {
    (void)snprintf(oled_line, sizeof(oled_line), "M%u FAULT E%u H%u",
        (unsigned int)arm_motion_test_status.axis,
        (unsigned int)arm_motion_test_status.fault,
        (unsigned int)arm_motion_test_status.hal_status);
  }
  else
  {
    const char *stage = "WAIT";
    switch (arm_motion_test_status.state)
    {
      case ARM_TEST_CHECKING: stage = "CHECK"; break;
      case ARM_TEST_ENABLE_SETTLE: stage = "ENABLE"; break;
      case ARM_TEST_OUT: stage = "OUT ~5deg"; break;
      case ARM_TEST_PAUSE: stage = "PAUSE"; break;
      case ARM_TEST_BACK: stage = "BACK"; break;
      case ARM_TEST_DONE: stage = "DONE HOLD"; break;
      default: break;
    }
    (void)snprintf(oled_line, sizeof(oled_line), "M%u %s",
                   (unsigned int)arm_motion_test_status.axis, stage);
  }
  OLED_PrintASCIIString(0U, 50U,
      (arm_chassis_inhibit_status != HAL_OK) ? "WHEEL STOP ERROR" :
      (arm_init_status != HAL_OK) ? "INIT ERROR" : oled_line,
      &afont8x6, OLED_COLOR_NORMAL);
#elif (ARM_ACTION1_MODE != 0)
  if (arm_release_status.result != HAL_OK)
  {
    (void)snprintf(oled_line, sizeof(oled_line), "UNLOCK FAIL H%u MASK%u",
                   (unsigned int)arm_release_status.result,
                   (unsigned int)arm_release_status.released_mask);
  }
  else
  {
    switch (arm_action_status.state)
    {
      case ARM_ACTION_WAIT_ZERO:
        (void)snprintf(oled_line, sizeof(oled_line),
            ARM_IK_TEST_MODE ? "ALIGN REF PA0" : "ALIGN ZERO PA0"); break;
      case ARM_ACTION_READY:
        (void)snprintf(oled_line, sizeof(oled_line),
            ARM_IK_TEST_MODE ? "REF HOLD PA0:IK" : "LOCKED PA0:MOVE"); break;
      case ARM_ACTION_COUNTDOWN:
        (void)snprintf(oled_line, sizeof(oled_line), "START IN %u S",
                       (unsigned int)arm_action_status.countdown_seconds); break;
      case ARM_ACTION_MOVING:
        (void)snprintf(oled_line, sizeof(oled_line), "MOVING PA0:STOP"); break;
      case ARM_ACTION_DONE:
        (void)snprintf(oled_line, sizeof(oled_line), "%s",
            arm_action_status.at_action1 ?
                (ARM_IK_TEST_MODE ? "IK HOLD PA0:HOME" : "GOAL HOLD PA0:HOME") :
                (ARM_IK_TEST_MODE ? "REF HOLD PA0:IK" : "HOME HOLD PA0:GOAL")); break;
      case ARM_ACTION_STOPPED:
        (void)snprintf(oled_line, sizeof(oled_line), "STOPPED RESET"); break;
      case ARM_ACTION_FAULT:
        (void)snprintf(oled_line, sizeof(oled_line), "FAULT A%u E%u H%u",
                       (unsigned int)arm_action_status.fault_axis,
                       (unsigned int)arm_action_status.fault,
                       (unsigned int)arm_action_status.hal_status); break;
      default:
        (void)snprintf(oled_line, sizeof(oled_line), "STATE ERROR"); break;
    }
  }
  OLED_PrintASCIIString(0U, 50U,
      (arm_servo_status != HAL_OK) ? "SERVO PWM ERROR" :
      (arm_chassis_inhibit_status != HAL_OK) ? "WHEEL STOP ERROR" :
      (arm_init_status != HAL_OK) ? "INIT ERROR" : oled_line,
      &afont8x6, OLED_COLOR_NORMAL);
#elif (ARM_MANUAL_RELEASE_ON_BOOT != 0)
  if (arm_release_status.result != HAL_OK)
  {
    (void)snprintf(oled_line, sizeof(oled_line), "UNLOCK FAIL H%u MASK%u",
                   (unsigned int)arm_release_status.result,
                   (unsigned int)arm_release_status.released_mask);
  }
  else
  {
    uint8_t all_free = 1U;
    for (index = 0U; index < ARM_MOTOR_COUNT; index++)
    {
      if (arm_read_status[index] != HAL_OK ||
          (arm_readings[index].motor_flags & ZDT_STATUS_ENABLED) != 0U)
      {
        all_free = 0U;
      }
    }
    (void)snprintf(oled_line, sizeof(oled_line), "%s",
        (arm_capture_status == HAL_BUSY) ? "CAPTURE..." :
        (all_free == 0U) ? "CHECK AXIS STATUS" :
        (arm_capture_valid && arm_capture_status == HAL_OK) ? "CAPTURED IN RAM" :
        (arm_capture_valid) ? "CAP ERR OLD DATA" : "SUPPORT ARM BY HAND");
  }
  OLED_PrintASCIIString(0U, 50U,
      (arm_chassis_inhibit_status != HAL_OK) ? "WHEEL STOP ERROR" :
      (arm_init_status != HAL_OK) ? "INIT ERROR" : oled_line,
      &afont8x6, OLED_COLOR_NORMAL);
#else
  OLED_PrintASCIIString(0U, 50U,
      (arm_chassis_inhibit_status != HAL_OK) ? "WHEEL STOP ERROR" :
      (arm_init_status != HAL_OK) ? "INIT ERROR" :
      (arm_capture_status == HAL_BUSY) ? "CAPTURE..." :
      (arm_capture_valid && arm_capture_status == HAL_OK) ? "CAPTURED IN RAM" :
      (arm_capture_valid) ? "CAP ERR OLD DATA" :
      (arm_capture_status != HAL_OK) ? "CAPTURE FAILED" : "MOTOR SHAFT DEG",
      &afont8x6, OLED_COLOR_NORMAL);
#endif
  OLED_ShowFrame();
}

static void Arm_ReadOnly_Run(void)
{
  uint8_t index;
  uint32_t last_poll_tick = HAL_GetTick();
  ArmMotorReading reading;
  ArmMotorPose pose;
  zdt_version_t version;
  HAL_StatusTypeDef result;
  zdt_wheel_t wheel;

  /* Stop and disable every wheel on USART2/USART3 for arm commissioning.
   * Attempt the remaining wheels even if one transmission fails.
   * This chassis inhibition itself sends nothing to UART4. */
  arm_chassis_inhibit_status = ZDT_Init();
  if (arm_chassis_inhibit_status == HAL_OK)
  {
    for (wheel = ZDT_WHEEL_LF; wheel <= ZDT_WHEEL_RR;
         wheel = (zdt_wheel_t)((uint8_t)wheel + 1U))
    {
      result = ZDT_WheelStop(wheel);
      if (result != HAL_OK) { arm_chassis_inhibit_status = result; }
      result = ZDT_WheelEnable(wheel, false);
      if (result != HAL_OK) { arm_chassis_inhibit_status = result; }
    }
  }
  arm_init_status = ArmMotor_Init();
  for (index = 0U; index < ARM_MOTOR_COUNT; index++)
  {
    arm_read_status[index] = (arm_init_status == HAL_OK) ? HAL_BUSY : HAL_ERROR;
    arm_version_status[index] = ArmMotor_ReadVersion(
        (ArmMotorAxis)(index + 1U), &version);
    if (arm_version_status[index] == HAL_OK)
    {
      arm_versions[index] = version;
    }
  }
  index = 0U;
#if (ARM_MANUAL_RELEASE_ON_BOOT != 0)
  {
    ArmMotorReleaseStatus release_result;
    HAL_Delay(500U);
    if (arm_init_status == HAL_OK && arm_chassis_inhibit_status == HAL_OK)
    {
      (void)ArmMotorRelease_All(&release_result);
    }
    else
    {
      uint8_t release_index;
      release_result.result = HAL_ERROR;
      release_result.stop_sent_mask = 0U;
      release_result.disable_sent_mask = 0U;
      release_result.released_mask = 0U;
      for (release_index = 0U; release_index < ARM_MOTOR_COUNT; release_index++)
      {
        release_result.axis_status[release_index] = HAL_ERROR;
        release_result.flags[release_index] = 0U;
      }
    }
    arm_release_status = release_result;
  }
#endif
#if (ARM_SINGLE_MOTOR_TEST_MODE != 0)
  ArmMotorTest_Init();
  /* Allow slower driver power-up. Start only the selected axis once per boot. */
  HAL_Delay(500U);
  if ((arm_init_status == HAL_OK) && (arm_chassis_inhibit_status == HAL_OK))
  {
    (void)ArmMotorTest_Start((ArmMotorAxis)ARM_TEST_BOOT_AXIS_ID);
  }
  arm_motion_test_status = *ArmMotorTest_GetStatus();
#endif
#if (ARM_ACTION1_MODE != 0)
  {
    GPIO_InitTypeDef key_gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    key_gpio.Pin = GPIO_PIN_0;
    key_gpio.Mode = GPIO_MODE_INPUT;
    key_gpio.Pull = ARM_BUTTON_PRESSED_HIGH ? GPIO_PULLDOWN : GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &key_gpio);
    ArmButton_Init((HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ==
        (ARM_BUTTON_PRESSED_HIGH != 0), HAL_GetTick());
  }
  ArmAction1_Init();
  arm_action_status = *ArmAction1_GetStatus();
#endif
  if (oled_probe_status == HAL_OK) { Arm_ReadOnly_Show(); }
  for (;;)
  {
#if (ARM_ACTION1_MODE != 0)
    if (ArmButton_Update((HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ==
            (ARM_BUTTON_PRESSED_HIGH != 0), HAL_GetTick()))
    {
      ArmAction1State state = ArmAction1_GetStatus()->state;
      if (arm_action_request != 9U)
      {
        if (state == ARM_ACTION_WAIT_ZERO)
        { arm_action_request = ARM_IK_TEST_MODE ? 1U : 10U; }
        else if (state == ARM_ACTION_READY || state == ARM_ACTION_DONE)
        {
#if ARM_IK_TEST_MODE
          if (arm_ik_ready) { arm_action_request = 2U; }
#else
          arm_action_request = 2U;
#endif
        }
        else if (state == ARM_ACTION_COUNTDOWN || state == ARM_ACTION_MOVING)
        { arm_action_request = 9U; }
      }
    }
    if (arm_action_request != 0U)
    {
      uint8_t request = arm_action_request;
      arm_action_request = 0U;
      arm_action_request_status = HAL_ERROR;
      if (request == 9U)
      {
        ArmAction1_Stop();
        arm_action_request_status = ArmAction1_GetStatus()->stop_status;
      }
      else if (arm_servo_status == HAL_OK && arm_init_status == HAL_OK &&
               arm_chassis_inhibit_status == HAL_OK &&
               arm_release_status.result == HAL_OK &&
               arm_release_status.released_mask == 7U)
      {
#if ARM_IK_TEST_MODE
        if (request == 1U && ArmAction1_ConfirmZero())
        {
          if (Arm_IK_Prepare()) { arm_action_request_status = HAL_OK; }
          else { ArmAction1_Stop(); }
        }
        else if (request == 2U && arm_ik_ready && ArmAction1_Start())
        { arm_action_request_status = HAL_OK; }
#else
        if ((request == 1U && ArmAction1_ConfirmZero()) ||
            (request == 2U && ArmAction1_Start()) ||
            (request == 10U && ArmAction1_ConfirmZero() && ArmAction1_Start()))
        { arm_action_request_status = HAL_OK; }
#endif
      }
    }
    ArmAction1_Update(HAL_GetTick());
    arm_action_status = *ArmAction1_GetStatus();
    /* The action controller owns UART4 feedback while holding or moving. */
    if (arm_action_status.state == ARM_ACTION_READY ||
        arm_action_status.state == ARM_ACTION_COUNTDOWN ||
        arm_action_status.state == ARM_ACTION_MOVING)
    {
      uint8_t axis_index;
      for (axis_index = 0U; axis_index < ARM_MOTOR_COUNT; axis_index++)
      {
        arm_read_status[axis_index] = HAL_OK;
        arm_readings[axis_index].position_units = arm_action_status.current[axis_index];
        arm_readings[axis_index].motor_flags = arm_action_status.flags[axis_index];
      }
      if (HAL_GetTick() - last_poll_tick >= ARM_READ_PERIOD_MS)
      {
        last_poll_tick = HAL_GetTick();
        if (oled_probe_status == HAL_OK) { Arm_ReadOnly_Show(); }
      }
      HAL_Delay(1U);
      continue;
    }
#endif
#if (ARM_SINGLE_MOTOR_TEST_MODE != 0)
    if (!ArmMotorTest_IsActive() && arm_motion_test_request_id != 0U)
    {
      uint8_t requested_id = arm_motion_test_request_id;
      arm_motion_test_request_id = 0U;
      if ((arm_init_status == HAL_OK) && (arm_chassis_inhibit_status == HAL_OK))
      {
        (void)ArmMotorTest_Start((ArmMotorAxis)requested_id);
      }
    }
    ArmMotorTest_Update(HAL_GetTick());
    arm_motion_test_status = *ArmMotorTest_GetStatus();
    /* No background queries or captures during movement's quiet interval. */
    if (ArmMotorTest_IsActive())
    {
      if ((HAL_GetTick() - last_poll_tick) >= ARM_READ_PERIOD_MS)
      {
        last_poll_tick = HAL_GetTick();
        if (oled_probe_status == HAL_OK) { Arm_ReadOnly_Show(); }
      }
      HAL_Delay(1U);
      continue;
    }
#endif
    if (arm_capture_request != 0U)
    {
      arm_capture_request = 0U;
      arm_capture_status = HAL_BUSY;
      if (oled_probe_status == HAL_OK) { Arm_ReadOnly_Show(); }
      arm_capture_status = ArmMotor_ReadPose(&pose);
      if (arm_capture_status == HAL_OK)
      {
        arm_initial_pose = pose;
        arm_capture_valid = 1U;
      }
      if (oled_probe_status == HAL_OK) { Arm_ReadOnly_Show(); }
    }
    if ((HAL_GetTick() - last_poll_tick) >= ARM_READ_PERIOD_MS)
    {
      result = ArmMotor_ReadAxis((ArmMotorAxis)(index + 1U), &reading);
      arm_read_status[index] = result;
      if (result == HAL_OK) { arm_readings[index] = reading; }
      index = (uint8_t)((index + 1U) % ARM_MOTOR_COUNT);
      last_poll_tick = HAL_GetTick();
      if (oled_probe_status == HAL_OK) { Arm_ReadOnly_Show(); }
    }
    HAL_Delay(1U);
  }
}
#endif

static void OLED_PrintAngle(uint8_t y, const char *name, int16_t angle_cdeg)
{
  int32_t angle = angle_cdeg;
  char sign = '+';

  if (angle < 0)
  {
    sign = '-';
    angle = -angle;
  }

  (void)snprintf(oled_line, sizeof(oled_line), "%s:%c%ld.%02ld",
                 name, sign, (long)(angle / 100L), (long)(angle % 100L));
  OLED_PrintASCIIString(0U, y, oled_line, &afont12x6, OLED_COLOR_NORMAL);
}

static void OLED_UpdateBNO085(void)
{
  OLED_NewFrame();
  OLED_PrintASCIIString(0U, 0U, "BNO085 UART6", &afont8x6,
                        OLED_COLOR_NORMAL);

  if (bno085_uart_init_status != HAL_OK)
  {
    OLED_PrintASCIIString(0U, 16U, "UART INIT ERROR", &afont12x6,
                          OLED_COLOR_NORMAL);
  }
  else if (bno085_has_data)
  {
#if (PATH_TEST_ON_BOOT != 0)
    if ((map_status.state == MAP_FAULT) && map_status.straight_fault_valid)
    {
      /* Freeze the cause and measurements before safety stop.
       * Distances are mm; HE uses the map RIGHT-positive convention. */
      (void)snprintf(oled_line, sizeof(oled_line), "N%u R%u",
                     (unsigned int)(map_status.step_index + 1U),
                     (unsigned int)map_status.straight_fault.result);
      OLED_PrintASCIIString(0U, 10U, oled_line, &afont12x6, OLED_COLOR_NORMAL);
      (void)snprintf(oled_line, sizeof(oled_line), "D:%ld T:%ld",
                     (long)map_status.straight_fault.actual_distance_mm,
                     (long)map_status.straight_fault.target_distance_mm);
      OLED_PrintASCIIString(0U, 23U, oled_line, &afont12x6, OLED_COLOR_NORMAL);
      OLED_PrintAngle(36U, "HE",
          (int16_t)(-map_status.straight_fault.yaw_error_deg * 100.0f));
    }
    else
    {
      /* RIGHT-positive map angles, relative to the initial IMU sample. */
      OLED_PrintAngle(10U, "CUR", (int16_t)(map_status.current_heading_deg * 100.0f));
      OLED_PrintAngle(23U, "TGT", (int16_t)(map_status.planned_heading_deg * 100.0f));
      OLED_PrintAngle(36U, "ERR", (int16_t)(map_status.heading_error_deg * 100.0f));
    }
#else
    OLED_PrintAngle(10U, "YAW", bno085_data.yaw_cdeg);
    OLED_PrintAngle(23U, "PIT", bno085_data.pitch_cdeg);
    OLED_PrintAngle(36U, "ROL", bno085_data.roll_cdeg);
#endif
  }
  else
  {
    OLED_PrintASCIIString(0U, 18U, "WAIT BNO DATA", &afont12x6,
                          OLED_COLOR_NORMAL);
  }

#if (PATH_TEST_ON_BOOT != 0)
  if ((map_status.state == MAP_FAULT) && map_status.straight_fault_valid)
  {
    (void)snprintf(oled_line, sizeof(oled_line), "MS:%lu",
                   (unsigned long)map_status.straight_fault.elapsed_ms);
  }
  else if (map_status.arc_status_valid)
  {
    (void)snprintf(oled_line, sizeof(oled_line), "D:%ld T:%ld",
                   (long)map_status.arc.actual_center_mm,
                   (long)map_status.arc.target_center_mm);
  }
  else
#endif
  {
    (void)snprintf(oled_line, sizeof(oled_line), "PK:%lu",
                   (unsigned long)bno085_status.valid_packets);
  }
  OLED_PrintASCIIString(0U, 48U, oled_line, &afont8x6, OLED_COLOR_NORMAL);
  /* C: checksum, U: UART peripheral, O: receive-ring overflow.  Modulo keeps
   * the diagnostic row inside the 128-pixel display for long-running tests. */
#if (PATH_TEST_ON_BOOT != 0)
  if (map_status.arc_status_valid)
    (void)snprintf(oled_line, sizeof(oled_line), "L:%ld R:%ld A%u",
                   (long)map_status.arc.actual_left_mm, (long)map_status.arc.actual_right_mm,
                   (unsigned int)map_status.arc.fault);
  else
#endif
  (void)snprintf(oled_line, sizeof(oled_line), "C%03lu U%03lu O%03lu",
                 (unsigned long)(bno085_status.checksum_errors % 1000U),
                 (unsigned long)(bno085_status.uart_errors % 1000U),
                 (unsigned long)(bno085_status.rx_overflows % 1000U));
  OLED_PrintASCIIString(0U, 56U, oled_line, &afont8x6, OLED_COLOR_NORMAL);
#if (PATH_TEST_ON_BOOT != 0)
  (void)snprintf(oled_line, sizeof(oled_line), "M%u F%u T%u",
                 (unsigned int)map_status.state,
                 (unsigned int)map_status.fault,
                 (unsigned int)turn_status.fault);
#else
  (void)snprintf(oled_line, sizeof(oled_line), "S:%u F:%u",
                 (unsigned int)turn_status.state,
                 (unsigned int)turn_status.fault);
#endif
  OLED_PrintASCIIString(72U, 0U, oled_line, &afont8x6, OLED_COLOR_NORMAL);
  OLED_ShowFrame();
}

static void Turn_RepeatFormatErr(char *buf, size_t cap, float deg)
{
  long hun = (long)((deg * 100.0f) + ((deg < 0.0f) ? -0.5f : 0.5f));
  char sign = (hun < 0L) ? '-' : '+';
  long mag = (hun < 0L) ? -hun : hun;

  (void)snprintf(buf, cap, "%c%ld.%02ld", sign, mag / 100L, mag % 100L);
}

static void Turn_RepeatShowStats(void)
{
  float sum = 0.0f;
  float abs_sum = 0.0f;
  float min_e = 0.0f;
  float max_e = 0.0f;
  uint8_t i;
  char buf[12];

  if (turn_repeat_completed > 0U)
  {
    min_e = turn_repeat_errors[0];
    max_e = turn_repeat_errors[0];
    for (i = 0U; i < turn_repeat_completed; i++)
    {
      float e = turn_repeat_errors[i];
      float a = (e < 0.0f) ? -e : e;
      sum += e;
      abs_sum += a;
      if (e < min_e)
      {
        min_e = e;
      }
      if (e > max_e)
      {
        max_e = e;
      }
    }
  }

  OLED_NewFrame();
  (void)snprintf(oled_line, sizeof(oled_line), "REPEAT A=%d N=%u",
                 (int)TURN_REPEAT_ANGLE_DEG,
                 (unsigned int)turn_repeat_completed);
  OLED_PrintASCIIString(0U, 0U, oled_line, &afont8x6, OLED_COLOR_NORMAL);

  if (turn_repeat_completed > 0U)
  {
    Turn_RepeatFormatErr(buf, sizeof(buf),
                         sum / (float)turn_repeat_completed);
    (void)snprintf(oled_line, sizeof(oled_line), "MEAN %s", buf);
    OLED_PrintASCIIString(0U, 12U, oled_line, &afont8x6, OLED_COLOR_NORMAL);

    Turn_RepeatFormatErr(buf, sizeof(buf),
                         abs_sum / (float)turn_repeat_completed);
    (void)snprintf(oled_line, sizeof(oled_line), "MAD  %s", buf);
    OLED_PrintASCIIString(0U, 24U, oled_line, &afont8x6, OLED_COLOR_NORMAL);

    Turn_RepeatFormatErr(buf, sizeof(buf), min_e);
    (void)snprintf(oled_line, sizeof(oled_line), "MIN  %s", buf);
    OLED_PrintASCIIString(0U, 36U, oled_line, &afont8x6, OLED_COLOR_NORMAL);

    Turn_RepeatFormatErr(buf, sizeof(buf), max_e);
    (void)snprintf(oled_line, sizeof(oled_line), "MAX  %s", buf);
    OLED_PrintASCIIString(0U, 48U, oled_line, &afont8x6, OLED_COLOR_NORMAL);
  }
  else
  {
    OLED_PrintASCIIString(0U, 20U, "NO COMPLETED TURN", &afont8x6,
                          OLED_COLOR_NORMAL);
  }

  if (turn_repeat_fault_count > 0U)
  {
    (void)snprintf(oled_line, sizeof(oled_line), "FAULT x%u",
                   (unsigned int)turn_repeat_fault_count);
    OLED_PrintASCIIString(0U, 56U, oled_line, &afont8x6, OLED_COLOR_NORMAL);
  }

  OLED_ShowFrame();
  turn_repeat_stats_shown = true;
}

#if (SERVO_PWM_TEST_ON_BOOT != 0)
static void ServoPWM_ShowTarget(uint32_t channel, uint16_t target_deg)
{
  char line[24];
  if (oled_probe_status != HAL_OK) { return; }
  OLED_NewFrame();
  OLED_PrintASCIIString(0U, 0U,
      channel == TIM_CHANNEL_1 ? "SERVO PE9 CH1" : "SERVO PA2 CH3",
      &afont16x8, OLED_COLOR_NORMAL);
  (void)snprintf(line, sizeof(line), "TARGET %u DEG", (unsigned)target_deg);
  OLED_PrintASCIIString(0U, 16U, line, &afont16x8, OLED_COLOR_NORMAL);
  (void)snprintf(line, sizeof(line), "PWM %u US",
                 (unsigned)ServoPWM_AngleToPulseUs(target_deg));
  OLED_PrintASCIIString(0U, 32U, line, &afont16x8, OLED_COLOR_NORMAL);
  OLED_PrintASCIIString(0U, 48U, "SLOW 0-270 TEST", &afont16x8,
                        OLED_COLOR_NORMAL);
  OLED_ShowFrame();
}
#endif

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_USART6_UART_Init();
  MX_UART4_Init();
  MX_UART5_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
#if (ARM_ACTION1_MODE != 0) || (ARM_CHASSIS_TEACH_MODE != 0)
  /* Start the first servo at 20 deg and the second at 0 deg. */
#if (ARM_ACTION1_MODE != 0)
  arm_servo_status = ServoPWM_InitAtAngles(20U, 0U);
  if (arm_servo_status != HAL_OK) { Error_Handler(); }
#else
#if TASK1_ROUTE_YOLO
  /* Leave the servo uncommanded after a watchdog reset with a possible load. */
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) == RESET)
#endif
  if (ServoPWM_InitAtAngles(20U, 0U) != HAL_OK) { Error_Handler(); }
#endif
#endif
#if (SERVO_PWM_TEST_ON_BOOT != 0)
  /* PE9 and PA2: 50 Hz, both initially at 1500 us (135 deg). */
  if (ServoPWM_Init() != HAL_OK)
  {
    Error_Handler();
  }
#endif

  /* The MCU starts faster than some SSD1306 modules power up. */
  HAL_Delay(30U);
  oled_probe_status = HAL_I2C_IsDeviceReady(&hi2c1, 0x78U, 3U, 100U);

  if (oled_probe_status == HAL_OK)
  {
    OLED_Init();
    OLED_NewFrame();
    OLED_DrawRectangle(0U, 0U, 127U, 63U, OLED_COLOR_NORMAL);
    OLED_PrintASCIIString(28U, 24U, "OLED OK", &afont16x8,
                          OLED_COLOR_NORMAL);
    OLED_ShowFrame();
  }

#if (SERVO_PWM_TEST_ON_BOOT != 0)
  /* Dedicated commissioning mode: do not enter the chassis application. */
  if (ServoPWM_Test270(ServoPWM_ShowTarget) != HAL_OK)
  {
    Error_Handler();
  }
  else
  {
    if (oled_probe_status == HAL_OK)
    {
      OLED_NewFrame();
      OLED_PrintASCIIString(0U, 0U, "SERVO TEST DONE", &afont16x8,
                            OLED_COLOR_NORMAL);
      OLED_PrintASCIIString(0U, 20U, "BOTH AT 135 DEG", &afont16x8,
                            OLED_COLOR_NORMAL);
      OLED_PrintASCIIString(0U, 44U, "RESET TO REPEAT", &afont16x8,
                            OLED_COLOR_NORMAL);
      OLED_ShowFrame();
    }
    for (;;) { HAL_Delay(20U); }
  }
#endif

#if (ARM_CHASSIS_SEQUENCE_MODE != 0)
  ArmChassisApp_Run(oled_probe_status == HAL_OK);
#endif
#if (ARM_READ_ONLY_MODE != 0)
  /* Arm commissioning loop never reaches chassis motion startup. */
  Arm_ReadOnly_Run();
#endif

  /* Read-only ZDT discovery. It does not enable or move any motor. IDs 1/2
   * are on USART3 and IDs 3/4 are on USART2. */
  zdt_init_status = ZDT_Init();
  zdt_motor_test_ok = ZDT_MotorTest_ProbeAll();

  if (oled_probe_status == HAL_OK)
  {
    ZDT_MotorTest_ShowOnOLED();
  }

#if (ZDT_RAISED_WHEEL_TEST_ON_BOOT != 0)
  if ((zdt_init_status == HAL_OK) &&
      (zdt_motor_test_ok == ZDT_MOTOR_COUNT))
  {
    zdt_motion_test_status = ZDT_MotorTest_Wiggle(
        ZDT_RAISED_WHEEL_TEST_DEG, ZDT_RAISED_WHEEL_TEST_RPM);
    if (oled_probe_status == HAL_OK)
    {
      ZDT_MotorTest_ShowMotionResultOnOLED();
    }
  }
#endif

  if (oled_probe_status == HAL_OK)
  {
    HAL_Delay(ZDT_MOTOR_TEST_HOLD_MS);
  }

#if (ROUTE_TEST_ON_BOOT != 0)
  bno085_uart_init_status = imu_init() ? HAL_OK : HAL_ERROR;
  route_executor_init();
  route_start_pending = drive_init();
#elif (PATH_TEST_ON_BOOT != 0)
  bno085_uart_init_status = imu_init() ? HAL_OK : HAL_ERROR;
  motion_init();
  Turn_Init();
  MapPath_Init();
#else
  bno085_uart_init_status = BNO085_UART_Init();
  ChassisMotion_Init();
  Turn_Init();
  MapPath_Init();
#endif

#if (TURN_GROUND_TEST_ON_BOOT != 0)
  /* Turn_StartRelative only enters PREPARING here.  Motors are not enabled or
   * commanded until the loop has received stable, checksum-valid IMU samples. */
  (void)Turn_StartRelative(TURN_GROUND_TEST_ANGLE_DEG,
                           TURN_GROUND_TEST_MAX_RPM);
#endif

#if (TURN_REPEAT_TEST_ON_BOOT != 0)
  turn_repeat_active = true;
  turn_repeat_waiting_done = true;
  turn_repeat_completed = 0U;
  turn_repeat_fault_count = 0U;
  turn_repeat_stats_shown = false;
  (void)Turn_StartRelative(TURN_REPEAT_ANGLE_DEG, TURN_REPEAT_MAX_RPM);
#endif

#if (PATH_TEST_ON_BOOT != 0)
  if ((zdt_init_status == HAL_OK) &&
      (zdt_motor_test_ok == ZDT_MOTOR_COUNT) &&
      (bno085_uart_init_status == HAL_OK) && drive_init())
  {
    if (!MapPath_Start(map_path_steps,
                       (PATH_COMMISSIONING_STEP_COUNT == 0) ?
                       map_path_step_count : PATH_COMMISSIONING_STEP_COUNT,
                       HAL_GetTick()))
    {
      MapPath_Abort(MAP_FAULT_ARGUMENT);
    }
  }
  else
  {
    MapPath_Abort((bno085_uart_init_status == HAL_OK) ?
                  MAP_FAULT_MOTOR : MAP_FAULT_IMU);
  }
  MapPath_GetStatus(&map_status);
  if (map_status.state == MAP_FAULT)
  {
    (void)ChassisMotion_Service(HAL_GetTick());
  }
#endif

  BNO085_UART_GetStatus(&bno085_status);
  Turn_GetStatus(&turn_status);
  ChassisMotion_GetStatus(&chassis_status);
  if (oled_probe_status == HAL_OK)
  {
    OLED_UpdateBNO085();
    oled_last_update_tick = HAL_GetTick();
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
#if (ROUTE_TEST_ON_BOOT != 0)
    uint32_t now_ms = HAL_GetTick();

    imu_update();
    drive_update(now_ms);
    now_ms = HAL_GetTick();
    if (route_start_pending && imu_is_valid_at(now_ms) &&
        drive_is_healthy(now_ms))
    {
      route_start_pending = false;
      if (!route_executor_start(route_test_segments,
                                route_test_segment_count,
                                ROUTE_TEST_START_SEGMENT, now_ms))
      {
        drive_stop();
      }
    }
    route_executor_update(now_ms);
    route_executor_get_status(&route_status);
#else
    (void)BNO085_UART_Update();

    uint32_t now_ms = HAL_GetTick();
    uint32_t bno085_sample_tick = 0U;

    if (BNO085_UART_GetLatestWithTick(&bno085_data, &bno085_sample_tick))
    {
      bno085_has_data = true;
      bno085_sample_pending = true;
#if (PATH_TEST_ON_BOOT != 0)
      imu_on_rvc_sample(bno085_data.yaw_cdeg, bno085_sample_tick);
      MapPath_OnImuSample(bno085_sample_tick);
#endif
    }

    Turn_GetStatus(&turn_status);
    if ((turn_status.state == TURN_STATE_PREPARING) && !turn_drivers_checked)
    {
      if ((zdt_init_status != HAL_OK) ||
          (zdt_motor_test_ok != ZDT_MOTOR_COUNT) ||
          (ChassisMotion_EnableAndVerify() != HAL_OK))
      {
        Turn_OnMotionFault(now_ms);
      }
      else
      {
        turn_drivers_checked = true;
      }
    }

    if (bno085_sample_pending &&
        ((turn_status.state != TURN_STATE_PREPARING) || turn_drivers_checked))
    {
      Turn_OnImuSample(bno085_data.yaw_cdeg, bno085_sample_tick);
      bno085_sample_pending = false;
    }

    now_ms = HAL_GetTick();
    Turn_Update(now_ms);
    Turn_GetStatus(&turn_status);
#if (PATH_TEST_ON_BOOT != 0)
    MapPath_GetStatus(&map_status);
#endif
    if (turn_status.stop_requested)
    {
      if (!turn_stop_seen)
      {
        ChassisMotion_RequestStop();
        turn_stop_seen = true;
      }
    }
    else if ((turn_status.state == TURN_STATE_TURNING) &&
             (turn_status.output_wheel_rpm != 0.0f)
#if (PATH_TEST_ON_BOOT != 0)
             && (map_status.state == MAP_TURNING)
#endif
             )
    {
      HAL_StatusTypeDef motion_status;
      turn_stop_seen = false;
      {
        /* ArcControl owns arc and endpoint alignment wheel commands. */
        motion_status = ChassisMotion_SubmitTurnRpm(
            turn_status.output_wheel_rpm);
      }
      if (motion_status != HAL_OK)
      {
        Turn_OnMotionFault(now_ms);
        ChassisMotion_RequestStop();
      }
    }
    else
    {
      turn_stop_seen = false;
    }

    if (ChassisMotion_Service(HAL_GetTick()) != HAL_OK)
    {
      Turn_GetStatus(&turn_status);
      if ((turn_status.state == TURN_STATE_PREPARING) ||
          (turn_status.state == TURN_STATE_TURNING) ||
          (turn_status.state == TURN_STATE_STOPPING))
      {
        Turn_OnMotionFault(now_ms);
        ChassisMotion_RequestStop();
      }
    }
    Turn_GetStatus(&turn_status);
    ChassisMotion_GetStatus(&chassis_status);
    if ((turn_status.state == TURN_STATE_IDLE) ||
        (turn_status.state == TURN_STATE_DONE) ||
        (turn_status.state == TURN_STATE_FAULT))
    {
      turn_drivers_checked = false;
    }

    /* Milestone 5 repeat-turn driver: record each finished turn, then re-arm
     * the next one with the opposite sign after a settle delay. */
    if (turn_repeat_active && turn_repeat_waiting_done &&
        (turn_status.state == TURN_STATE_DONE))
    {
      turn_repeat_errors[turn_repeat_completed] =
          turn_status.turned_angle_deg - turn_status.requested_angle_deg;
      turn_repeat_completed++;
      turn_repeat_waiting_done = false;
      turn_repeat_done_tick = now_ms;

      if (turn_repeat_completed >= TURN_REPEAT_COUNT)
      {
        turn_repeat_active = false;
        Turn_RepeatShowStats();
      }
    }
    else if (turn_repeat_active && turn_repeat_waiting_done &&
             (turn_status.state == TURN_STATE_FAULT))
    {
      turn_repeat_fault_count++;
      turn_repeat_active = false;
      Turn_RepeatShowStats();
    }
    else if (turn_repeat_active && !turn_repeat_waiting_done &&
             ((now_ms - turn_repeat_done_tick) >= TURN_REPEAT_SETTLE_MS))
    {
      float angle = ((turn_repeat_completed % 2U) == 0U)
                        ? TURN_REPEAT_ANGLE_DEG
                        : -TURN_REPEAT_ANGLE_DEG;

      if (Turn_StartRelative(angle, TURN_REPEAT_MAX_RPM) == HAL_OK)
      {
        turn_repeat_waiting_done = true;
      }
      else
      {
        turn_repeat_active = false;
      }
    }

#if (PATH_TEST_ON_BOOT != 0)
    /* Selected map steps run incrementally; failures latch and stop. */
    MapPath_Update(HAL_GetTick());
    MapPath_GetStatus(&map_status);
    if (map_status.state == MAP_FAULT)
    {
      /* Dispatch the stop before the OLED can delay another loop iteration. */
      (void)ChassisMotion_Service(HAL_GetTick());
    }
#endif

    BNO085_UART_GetStatus(&bno085_status);

    if ((oled_probe_status == HAL_OK) && !turn_repeat_stats_shown &&
        ((HAL_GetTick() - oled_last_update_tick) >= 500U))
    {
      oled_last_update_tick = HAL_GetTick();
      OLED_UpdateBNO085();
    }
#endif
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
