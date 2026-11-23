/* Standalone TASK8 firmware entry. Production Core/Src/main.c is not compiled
 * into this target and is not changed by this test. */
#ifndef UART5_TASK8_STANDALONE_TEST
#error "Use the task8_grab_test Keil target for this entry"
#endif
#include "main.h"
#include "gpio.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "arm_button.h"
#include "arm_motor_release.h"
#include "uart5_task8_test.h"
#include "bno085_uart.h"
#include "chassis_motion.h"
#include "drivebase.h"
#include "imu.h"
#include "motion_control.h"
#include "servo_pwm.h"
#include "turn_control.h"
#include "oled.h"
#include <stdio.h>

static HAL_StatusTypeDef boot_status;
static bool started, oled_ready, turn_stop_seen;
static uint32_t show_tick;
static MapStatus route_snapshot;
static ArmMotorReleaseStatus release_status;

void SystemClock_Config(void);

static bool KeyPressed(void)
{
  return (HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0) == GPIO_PIN_SET) ==
      (ARM_BUTTON_PRESSED_HIGH != 0);
}

static void StopOnStartFailure(HAL_StatusTypeDef result)
{
  boot_status = result == HAL_OK ? HAL_ERROR : result;
  MapPath_Abort(MAP_FAULT_MOTOR);
  ChassisMotion_RequestStop();
  ArmAction1_Stop();
  (void)ChassisMotion_Service(HAL_GetTick());
}

static void PumpImuAndTurn(void)
{
  bno085_rvc_data_t sample;
  uint32_t received;
  turn_status_t turn;
  (void)BNO085_UART_Update();
  if (BNO085_UART_GetLatestWithTick(&sample,&received))
  {
    imu_on_rvc_sample(sample.yaw_cdeg,received);
    MapPath_OnImuSample(received);
    Turn_OnImuSample(sample.yaw_cdeg,received);
  }
  Turn_Update(HAL_GetTick());
  Turn_GetStatus(&turn);
  MapPath_GetStatus(&route_snapshot);
  if (turn.stop_requested)
  {
    if (!turn_stop_seen) { ChassisMotion_RequestStop(); turn_stop_seen = true; }
  }
  else if (turn.state == TURN_STATE_TURNING && route_snapshot.state == MAP_TURNING)
  {
    turn_stop_seen = false;
    /* A zero speed must also replace any previous nonzero turn command. */
    if (ChassisMotion_SubmitTurnRpm(turn.output_wheel_rpm) != HAL_OK)
    { Turn_OnMotionFault(HAL_GetTick()); ChassisMotion_RequestStop(); }
  }
  else turn_stop_seen = false;
}

static void Show(void)
{
  char line[24];
  const Uart5Task8Status *test = Uart5Task8Test_GetStatus();
  const ArmAction1Status *arm = ArmAction1_GetStatus();
  long yaw, error, yaw_abs, error_abs;
  MapPath_GetStatus(&route_snapshot);
  OLED_NewFrame();
  OLED_PrintASCIIString(0U,0U,"TASK8 FULL TEST",&afont8x6,OLED_COLOR_NORMAL);
  (void)snprintf(line,sizeof(line),"STEP %u/12",(unsigned)test->step);
  OLED_PrintASCIIString(0U,16U,line,&afont12x6,OLED_COLOR_NORMAL);
  if (boot_status != HAL_OK)
    (void)snprintf(line,sizeof(line),"BOOT/START FAIL H%u",(unsigned)boot_status);
  else if (!started)
    (void)snprintf(line,sizeof(line),"%s",imu_is_valid()?"ALIGN ZERO PA0 START":"WAIT IMU");
  else if (test->state == UART5_TASK8_FAULT)
    (void)snprintf(line,sizeof(line),"FAULT T%u F%u H%u",(unsigned)test->error,
        (unsigned)route_snapshot.fault,(unsigned)test->last_status);
  else if (test->state == UART5_TASK8_STOPPED)
    (void)snprintf(line,sizeof(line),"STOPPED RESET");
  else if (test->state == UART5_TASK8_DONE)
    (void)snprintf(line,sizeof(line),"UART5 RX ONLY");
  else if (test->state == UART5_TASK8_WAIT_STOP)
    (void)snprintf(line,sizeof(line),"ENDPOINT WAIT STOP");
  else if (route_snapshot.state == MAP_PAUSED)
    (void)snprintf(line,sizeof(line),"WAIT ARM ACTION1");
  else if (test->step <= 2U)
    (void)snprintf(line,sizeof(line),"EARLY ARM ACTION1");
  else if (test->early_retract_started && !test->early_retracted)
    (void)snprintf(line,sizeof(line),"ROUTE ARM RETURN");
  else if (test->step == 11U)
    (void)snprintf(line,sizeof(line),"LEFT50 ARM+SERVO70");
  else if (test->step == 12U)
    (void)snprintf(line,sizeof(line),"FORWARD660 ARM PREP");
  else
    (void)snprintf(line,sizeof(line),"ROUTE PA0:STOP");
  OLED_PrintASCIIString(0U,32U,line,&afont8x6,OLED_COLOR_NORMAL);
  if (test->error == UART5_TASK8_ERROR_ARM || arm->state == ARM_ACTION_FAULT)
    (void)snprintf(line,sizeof(line),"ARM F%u ID%u H%u",(unsigned)arm->fault,
        (unsigned)arm->fault_axis,(unsigned)arm->hal_status);
  else
  {
    yaw = (long)(route_snapshot.current_heading_deg*100.0f);
    error = (long)(route_snapshot.heading_error_deg*100.0f);
    yaw_abs = yaw < 0L ? -yaw : yaw;
    error_abs = error < 0L ? -error : error;
    (void)snprintf(line,sizeof(line),"Y:%c%ld.%02ld E:%c%ld.%02ld",
        yaw < 0L?'-':'+',yaw_abs/100L,yaw_abs%100L,
        error < 0L?'-':'+',error_abs/100L,error_abs%100L);
  }
  OLED_PrintASCIIString(0U,40U,line,&afont8x6,OLED_COLOR_NORMAL);
  OLED_PrintASCIIString(0U,50U,started?"PA0 STOP / RESET":"MANUAL ARM ZERO FIRST",
                       &afont8x6,OLED_COLOR_NORMAL);
  OLED_ShowFrame();
}

int main(void)
{
  GPIO_InitTypeDef key = {0};
  HAL_StatusTypeDef result;
  zdt_wheel_t wheel;
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init(); MX_I2C1_Init(); MX_TIM1_Init();
  MX_TIM2_Init();
  MX_USART2_UART_Init(); MX_USART3_UART_Init(); MX_USART6_UART_Init();
  MX_UART4_Init(); MX_UART5_Init(); MX_USART1_UART_Init();
  boot_status = ServoPWM_InitAtAngles(20U,0U);
  HAL_Delay(30U);
  oled_ready = HAL_I2C_IsDeviceReady(&hi2c1,0x78U,3U,100U) == HAL_OK;
  if (oled_ready) { OLED_Init(); }
  ChassisMotion_Init();
  if (boot_status == HAL_OK) boot_status = ArmMotor_Init();
  if (boot_status == HAL_OK)
  {
    for (wheel=ZDT_WHEEL_LF;wheel<=ZDT_WHEEL_RR;wheel=(zdt_wheel_t)((uint8_t)wheel+1U))
    {
      result = ZDT_WheelStop(wheel);
      if (result != HAL_OK && boot_status == HAL_OK) boot_status = result;
      result = ZDT_WheelEnable(wheel,false);
      if (result != HAL_OK && boot_status == HAL_OK) boot_status = result;
    }
  }
  /* Same manual-zero preparation as the existing taught-arm application. */
  if (boot_status == HAL_OK)
  {
    if (oled_ready)
    {
      OLED_NewFrame();
      OLED_PrintASCIIString(0U,0U,"TASK8 FULL TEST",&afont8x6,OLED_COLOR_NORMAL);
      OLED_PrintASCIIString(0U,24U,"SUPPORT ARM / RELEASE",&afont8x6,OLED_COLOR_NORMAL);
      OLED_ShowFrame();
    }
    HAL_Delay(500U);
    result = ArmMotorRelease_All(&release_status);
    if (result != HAL_OK || release_status.released_mask != 7U)
      boot_status = result == HAL_OK ? HAL_ERROR : result;
  }
  if (!imu_init() && boot_status == HAL_OK) boot_status = HAL_ERROR;
  motion_init(); Turn_Init(); MapPath_Init(); ArmAction1_Init();
  if (Uart5Task8Test_Init() != HAL_OK && boot_status == HAL_OK) boot_status = HAL_ERROR;
  __HAL_RCC_GPIOA_CLK_ENABLE();
  key.Pin = GPIO_PIN_0; key.Mode = GPIO_MODE_INPUT;
  key.Pull = ARM_BUTTON_PRESSED_HIGH ? GPIO_PULLDOWN : GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA,&key);
  ArmButton_Init(KeyPressed(),HAL_GetTick());
  show_tick = HAL_GetTick();
  if (oled_ready) Show();
  for (;;)
  {
    PumpImuAndTurn();
    if (ArmButton_Update(KeyPressed(),HAL_GetTick()))
    {
      if (!started && boot_status == HAL_OK && imu_is_valid())
      {
        if (!ArmAction1_ConfirmZero()) StopOnStartFailure(HAL_ERROR);
        else if (!drive_init()) StopOnStartFailure(HAL_ERROR);
        else
        {
          result = Uart5Task8Test_Start(HAL_GetTick());
          if (result != HAL_OK) StopOnStartFailure(result);
          else started = true;
        }
      }
      else if (started) Uart5Task8Test_Stop();
    }
    (void)ChassisMotion_Service(HAL_GetTick());
    MapPath_Update(HAL_GetTick());
    Uart5Task8Test_Update(HAL_GetTick());
    if (oled_ready && HAL_GetTick()-show_tick >= 500U)
    { Show(); show_tick = HAL_GetTick(); }
    HAL_Delay(1U);
  }
}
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
void Error_Handler(void)
{
  __disable_irq();
  for (;;) { }
}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file,uint32_t line) { (void)file; (void)line; }
#endif
