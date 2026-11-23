#ifndef ARM_CIRCLE_STANDALONE
#error "Use the isolated arm_circle_demo Keil target"
#endif
#include "main.h"
#include "gpio.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "arm_button.h"
#include "arm_motor_release.h"
#include "arm_circle_demo.h"
#include "servo_pwm.h"
#include "oled.h"
#include <stdio.h>

static HAL_StatusTypeDef boot_status;
static bool oled_ready;
static ArmMotorReleaseStatus release_status;
void SystemClock_Config(void);
static bool KeyPressed(void)
{
  return (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ==
      (ARM_BUTTON_PRESSED_HIGH != 0);
}
/* Legacy OLED API takes char*, although it only reads the string. */
static void Line(unsigned y, char *text)
{
  OLED_PrintASCIIString(0U, (uint8_t)y, text, &afont8x6, OLED_COLOR_NORMAL);
}
static void Show(void)
{
  const ArmCircleStatus *s = ArmCircleDemo_GetStatus();
  const ArmAction1Status *arm = ArmAction1_GetStatus();
  char line[28];
  OLED_NewFrame();
  Line(0U, "ARM CIRCLE R4 CONT");
  if (boot_status != HAL_OK)
  {
    (void)snprintf(line, sizeof(line), "BOOT FAIL H%u", (unsigned)boot_status);
    Line(16U, line); Line(32U, "RESET / CHECK BUS");
  }
  else switch (s->state)
  {
    case ARM_CIRCLE_TEACH_HOME:
      Line(16U, "1 ALIGN GAME ZERO"); Line(32U, "SUPPORT ARM / FREE");
      Line(48U, "PA0 SAVE HOME"); break;
    case ARM_CIRCLE_TEACH_FRONT:
      Line(16U, "2 FACE FRONT"); Line(28U, "UPPER UP FORE LEVEL");
      Line(40U, "SUPPORT ARM / FREE"); Line(52U, "PA0 SAVE FRONT"); break;
    case ARM_CIRCLE_WAIT_START:
      Line(16U, "READY TO START"); Line(32U, "RETURN NEAR GAME ZERO");
      Line(48U, "PA0 LOCK+START 5SEC"); break;
    case ARM_CIRCLE_COUNTDOWN:
      (void)snprintf(line, sizeof(line), "START IN %lu SEC", (unsigned long)s->countdown_seconds);
      Line(16U, line); Line(40U, "PA0 STOP"); break;
    case ARM_CIRCLE_RUNNING:
      (void)snprintf(line, sizeof(line), "POINT %u/%u", s->waypoint + 1U,
          (unsigned)ARM_CIRCLE_PATH_COUNT);
      Line(16U, line);
      Line(32U, s->waypoint == 0U ? "MOVE FRONT RIGHT ANG" :
          (s->waypoint == 1U ? "LEFT 90 OUTPUT DEG" :
          (s->waypoint == 2U ? "RIGHT 90 OUTPUT DEG" :
          (s->waypoint == 3U ? "RETURN FRONT" :
          (s->waypoint + 1U == ARM_CIRCLE_PATH_COUNT ? "CIRCLE CENTRE" : "CONT CIRCLE R50")))));
      Line(48U, "PA0 STOP"); break;
    case ARM_CIRCLE_DONE:
      Line(16U, "DONE FRONT HOLD"); Line(32U, "ONE CIRCLE / RESET"); break;
    case ARM_CIRCLE_STOPPED:
      Line(16U, "STOPPED HOLD"); Line(32U, "RESET TO RETEACH"); break;
    default:
      (void)snprintf(line, sizeof(line), "FAULT E%u M%u F%u", (unsigned)s->error,
          (unsigned)arm->fault_axis, (unsigned)arm->fault);
      Line(16U, line);
      (void)snprintf(line, sizeof(line), "H%u STOP H%u", (unsigned)arm->hal_status,
          (unsigned)arm->stop_status);
      Line(32U, line); Line(48U, "RESET TO RETEACH"); break;
  }
  OLED_ShowFrame();
}
int main(void)
{
  GPIO_InitTypeDef key = {0};
  HAL_StatusTypeDef result;
  zdt_wheel_t wheel;
  uint32_t show_tick;
  HAL_Init(); SystemClock_Config(); MX_GPIO_Init(); MX_I2C1_Init(); MX_TIM1_Init();
  MX_USART2_UART_Init(); MX_USART3_UART_Init(); MX_USART6_UART_Init();
  MX_UART4_Init(); MX_UART5_Init(); MX_USART1_UART_Init();
  boot_status = ServoPWM_InitCh1AtAngle(20U);
  HAL_Delay(30U);
  oled_ready = HAL_I2C_IsDeviceReady(&hi2c1, 0x78U, 3U, 100U) == HAL_OK;
  if (oled_ready) OLED_Init();
  result = ArmMotor_Init();
  if (result != HAL_OK && boot_status == HAL_OK) boot_status = result;
  if (result == HAL_OK)
  {
    for (wheel = ZDT_WHEEL_LF; wheel <= ZDT_WHEEL_RR;
         wheel = (zdt_wheel_t)((uint8_t)wheel + 1U))
    {
      result = ZDT_WheelStop(wheel);
      if (result != HAL_OK && boot_status == HAL_OK) boot_status = result;
      result = ZDT_WheelEnable(wheel, false);
      if (result != HAL_OK && boot_status == HAL_OK) boot_status = result;
    }
  }
  ArmCircleDemo_Init();
  if (boot_status == HAL_OK)
  {
    if (oled_ready)
    {
      OLED_NewFrame(); Line(0U, "ARM CIRCLE R4 CONT");
      Line(24U, "SUPPORT ARM / RELEASE"); OLED_ShowFrame();
    }
    HAL_Delay(1000U);
    result = ArmMotorRelease_All(&release_status);
    if (result != HAL_OK || release_status.released_mask != 7U)
      boot_status = result == HAL_OK ? HAL_ERROR : result;
  }
  __HAL_RCC_GPIOA_CLK_ENABLE();
  key.Pin = GPIO_PIN_0; key.Mode = GPIO_MODE_INPUT;
  key.Pull = ARM_BUTTON_PRESSED_HIGH ? GPIO_PULLDOWN : GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &key);
  ArmButton_Init(KeyPressed(), HAL_GetTick());
  show_tick = HAL_GetTick();
  if (oled_ready) Show();
  for (;;)
  {
    if (boot_status == HAL_OK)
    {
      if (ArmButton_Update(KeyPressed(), HAL_GetTick())) ArmCircleDemo_Press();
      ArmCircleDemo_Update(HAL_GetTick());
    }
    if (oled_ready && HAL_GetTick() - show_tick >= 200U)
    { Show(); show_tick = HAL_GetTick(); }
    HAL_Delay(1U);
  }
}
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clk = {0};
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE; osc.HSEState = RCC_HSE_ON;
  osc.PLL.PLLState = RCC_PLL_ON; osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLM = 8; osc.PLL.PLLN = 336; osc.PLL.PLLP = RCC_PLLP_DIV2;
  osc.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();
  clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
      RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK; clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV4; clk.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}
void Error_Handler(void) { __disable_irq(); for (;;) {} }
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) { (void)file; (void)line; }
#endif
