#include "main.h"
#include "gpio.h"
#include "i2c.h"
#include "usart.h"
#include "tim.h"
#include "servo_pwm.h"
#include "arm_button.h"
#include "task3_board.h"
#include "task3_config.h"
#include "arm_action1.h"
#include "oled.h"
#include <stdio.h>
static IWDG_HandleTypeDef watchdog;
static bool oled_ready;
extern uint8_t target_oled_io_failed;
extern void OLED_ShowNextPage(void);
void SystemClock_Config(void);
static bool pressed(void){return (HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0)==GPIO_PIN_SET)==(ARM_BUTTON_PRESSED_HIGH!=0);}
static void draw(void)
{
  static const char *const names[]={"PA0 CONFIRM ZERO","PREP OBSERVATION","WAIT TARGET / STOP",
    "SEARCH FORWARD","SLOW APPROACH","CHASSIS ALIGN X","VERIFY STILL","ALIGNED HOLD","STOPPED RESET","FAULT RESET"};
  static const char *const pick_names[]={"ALIGNED HOLD","OPENING GRIP","ACTION 2","CLOSING GRIP","ARM RECOVERING","RECOVERED HOLD"};
  char line[25];
  const char *state_name=names[task3.state];
  const ArmAction1Status *a=ArmAction1_GetStatus();
  if(task3.state==TASK3_DONE)state_name=TASK3_GRIP_CHANNEL ? pick_names[task3_pick] : "SET GRIP / HOLD";
  if(task3.state==TASK3_FAULT && task3.error==TASK3_ERR_SET_DISTANCE)state_name="SET SCAN MAX MM";
  OLED_NewFrame();OLED_PrintASCIIString(0U,0U,"TASK3 CRUISE SCAN",&afont8x6,OLED_COLOR_NORMAL);
  OLED_PrintASCIIString(0U,10U,(char *)state_name,&afont8x6,OLED_COLOR_NORMAL);
  (void)snprintf(line,sizeof(line),"S:%u A:%u X:%d",(unsigned)task3.slot,(unsigned)TASK3_SHAPE,(int)task3.dx);
  OLED_PrintASCIIString(0U,20U,line,&afont8x6,OLED_COLOR_NORMAL);
  (void)snprintf(line,sizeof(line),"F:%d Y:%d ARM HOLD",(int)task3.forward_rpm,(int)task3.dy);
  if(task3_pick>=TASK3_PICK_RECOVERING)(void)snprintf(line,sizeof(line),"F:%d / GRIP 0 DEG",(int)task3.forward_rpm);
  else if(task3_pick>=TASK3_PICK_MOVING)(void)snprintf(line,sizeof(line),"F:%d / ACTION 2",(int)task3.forward_rpm);
  OLED_PrintASCIIString(0U,30U,line,&afont8x6,OLED_COLOR_NORMAL);
  (void)snprintf(line,sizeof(line),"E:%u AX:%u ARM:%u/%u",(unsigned)task3.error,(unsigned)task3_fault_axis,(unsigned)a->fault,(unsigned)a->fault_axis);
  OLED_PrintASCIIString(0U,40U,line,&afont8x6,OLED_COLOR_NORMAL);
  (void)snprintf(line,sizeof(line),"RX:%lu TX:%lu QR:%u",(unsigned long)task3.frames,(unsigned long)task3_tx_count,task3.qr_seen?1U:0U);
  OLED_PrintASCIIString(0U,50U,line,&afont8x6,OLED_COLOR_NORMAL);
}
int main(void)
{
  GPIO_InitTypeDef key={0};uint32_t draw_ms=0U,page_ms=0U;bool reset,bus,servo_ok;
  HAL_Init();SystemClock_Config();reset=__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)!=RESET;__HAL_RCC_CLEAR_RESET_FLAGS();
  MX_GPIO_Init();MX_I2C1_Init();
  oled_ready=HAL_I2C_IsDeviceReady(&hi2c1,0x78U,2U,10U)==HAL_OK;
  if(oled_ready)OLED_Init();
  MX_TIM1_Init();
#if TASK3_GRIP_CHANNEL == 2U
  servo_ok=ServoPWM_InitAtAngles(90U,TASK3_GRIP_OPEN_DEG)==HAL_OK;
#else
  servo_ok=ServoPWM_InitCh1AtAngle(90U)==HAL_OK;
#endif
  MX_USART2_UART_Init();MX_USART3_UART_Init();MX_UART4_Init();MX_UART5_Init();
  bus=ZDT_Init()==HAL_OK;
  if(!Task3Board_Init() || !bus || !servo_ok)Task3_Fault(&task3,TASK3_ERR_IO,HAL_GetTick());
  if(reset)Task3_Fault(&task3,TASK3_ERR_PREP,HAL_GetTick());
  /* CH1 starts at90 degrees above; visual tracking never changes its angle. */
  watchdog.Instance=IWDG;watchdog.Init.Prescaler=IWDG_PRESCALER_64;watchdog.Init.Reload=1999U;
  if(HAL_IWDG_Init(&watchdog)!=HAL_OK)Error_Handler();
  key.Pin=GPIO_PIN_0;key.Mode=GPIO_MODE_INPUT;key.Pull=ARM_BUTTON_PRESSED_HIGH?GPIO_PULLDOWN:GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA,&key);ArmButton_Init(pressed(),HAL_GetTick());
  for(;;){
    Task3Board_Service();
    if(ArmButton_Update(pressed(),HAL_GetTick()))Task3Board_Key();
    if(oled_ready && !target_oled_io_failed){
      if(HAL_GetTick()-draw_ms>=250U){draw();draw_ms=HAL_GetTick();}
      if(HAL_GetTick()-page_ms>=15U){OLED_ShowNextPage();page_ms=HAL_GetTick();}
    }
    Task3Board_Service();(void)HAL_IWDG_Refresh(&watchdog);HAL_Delay(1U);
  }
}
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef o={0};RCC_ClkInitTypeDef c={0};
  __HAL_RCC_PWR_CLK_ENABLE();__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  o.OscillatorType=RCC_OSCILLATORTYPE_HSE;o.HSEState=RCC_HSE_ON;o.PLL.PLLState=RCC_PLL_ON;
  o.PLL.PLLSource=RCC_PLLSOURCE_HSE;o.PLL.PLLM=8U;o.PLL.PLLN=336U;o.PLL.PLLP=RCC_PLLP_DIV2;o.PLL.PLLQ=4U;
  if(HAL_RCC_OscConfig(&o)!=HAL_OK)Error_Handler();
  c.ClockType=RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  c.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;c.AHBCLKDivider=RCC_SYSCLK_DIV1;c.APB1CLKDivider=RCC_HCLK_DIV4;c.APB2CLKDivider=RCC_HCLK_DIV2;
  if(HAL_RCC_ClockConfig(&c,FLASH_LATENCY_5)!=HAL_OK)Error_Handler();
}
void SysTick_Handler(void){HAL_IncTick();}
void Error_Handler(void){for(;;){}}
void HardFault_Handler(void){for(;;){}}
void MemManage_Handler(void){for(;;){}}
void BusFault_Handler(void){for(;;){}}
void UsageFault_Handler(void){for(;;){}}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *f,uint32_t n){(void)f;(void)n;Error_Handler();}
#endif
