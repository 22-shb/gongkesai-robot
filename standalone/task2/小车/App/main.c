#include "main.h"
#include "gpio.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "arm_button.h"
#include "zdt_x42s.h"
#include "target_board.h"
#include "target_config.h"
#include "arm_action1.h"
#include "oled.h"
#include <stdio.h>
void SystemClock_Config(void);
#if TARGET_LASER_CALIBRATION
int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
  for(;;){__WFI();}
}
#else
static IWDG_HandleTypeDef watchdog;
static bool oled_ready,bus_ready;
extern uint8_t target_oled_io_failed;
extern void OLED_ShowNextPage(void);
static bool pressed(void){return (HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0)==GPIO_PIN_SET)==(ARM_BUTTON_PRESSED_HIGH!=0);}
static void draw(void)
{
  static const char *const states[]={"PA0 CONFIRM ZERO","PREP TASK1 VIEW","START BLUE","AIM M1+M2","SEARCH BLUE M1","VERIFY M1 STOP","BLUE DONE CAM OFF","STOPPED RESET","FAULT RESET"};
  char line[25];const ArmAction1Status *a=ArmAction1_GetStatus();
  OLED_NewFrame();OLED_PrintASCIIString(0U,0U,TARGET_CAMERA_LINK_TEST?"T2 UART5 OK TEST":"T2 V3.3 BLUE PA1",&afont8x6,OLED_COLOR_NORMAL);
  if(!TARGET_CAMERA_LINK_TEST && target.state==TARGET_FAULT){
    uint8_t axis=target.fault_axis?target.fault_axis:target_motor_fault.axis;
    (void)snprintf(line,sizeof(line),"FAULT E:%u AX:%u",(unsigned)target.error,(unsigned)axis);
    OLED_PrintASCIIString(0U,10U,line,&afont8x6,OLED_COLOR_NORMAL);
    OLED_PrintASCIIString(0U,20U,(char *)Target_ErrorName(target.error),&afont8x6,OLED_COLOR_NORMAL);
    if(target.error==TARGET_ERR_LIMIT){
      (void)snprintf(line,sizeof(line),"POS:%ld LIM:%ld",(long)target.fault_position_cdeg,(long)target.fault_limit_cdeg);
      OLED_PrintASCIIString(0U,30U,line,&afont8x6,OLED_COLOR_NORMAL);
      (void)snprintf(line,sizeof(line),"REQ:%ld TYPE:%u",(long)target.fault_request_cdeg,(unsigned)target.limit_kind);
    }else if(target.error==TARGET_ERR_MOVE_TIMEOUT && axis>=1U && axis<=2U){
      (void)snprintf(line,sizeof(line),"POS:%ld",(long)target.offset_cdeg[axis-1U]);
      OLED_PrintASCIIString(0U,30U,line,&afont8x6,OLED_COLOR_NORMAL);
      (void)snprintf(line,sizeof(line),"GOAL:%ld",(long)((target.motion_goal[axis-1U]-target.anchor[axis-1U])*36000LL/65536LL));
    }else if(target.error==TARGET_ERR_PREP){
      (void)snprintf(line,sizeof(line),"ARM:%u ERR:%u AX:%u",(unsigned)a->state,(unsigned)a->fault,(unsigned)a->fault_axis);
      OLED_PrintASCIIString(0U,30U,line,&afont8x6,OLED_COLOR_NORMAL);
      (void)snprintf(line,sizeof(line),"HAL:%u STOP:%u",(unsigned)a->hal_status,(unsigned)a->stop_status);
    }else{
      (void)snprintf(line,sizeof(line),"FROM:%u F:%02X/%02X/%02X",(unsigned)target.fault_from,(unsigned)target.flags[0],(unsigned)target.flags[1],(unsigned)target.flags[2]);
      OLED_PrintASCIIString(0U,30U,line,&afont8x6,OLED_COLOR_NORMAL);
      if(target_motor_fault.valid)(void)snprintf(line,sizeof(line),"IO:%u %02X S:%lu R:%02X",(unsigned)target_motor_fault.axis,(unsigned)target_motor_fault.command,(unsigned long)target_motor_fault.hal_status,(unsigned)target_motor_fault.reply);
      else (void)snprintf(line,sizeof(line),"IO:NO UART ERROR");
    }
    OLED_PrintASCIIString(0U,40U,line,&afont8x6,OLED_COLOR_NORMAL);
    (void)snprintf(line,sizeof(line),"SC:%u/%u AGE:%lu/%lu",(unsigned)target.stop_count[0],(unsigned)target.stop_count[1],(unsigned long)target.fault_age[0],(unsigned long)target.fault_age[1]);
    OLED_PrintASCIIString(0U,50U,line,&afont8x6,OLED_COLOR_NORMAL);return;
  }
  if(TARGET_CAMERA_LINK_TEST){
    bool replied=target_rx_frame_count && HAL_GetTick()-target_last_reply_ms<1000U;
    OLED_PrintASCIIString(0U,10U,replied?"RX MODE3 OK":"SEND OK WAIT RX",&afont8x6,OLED_COLOR_NORMAL);
  }else OLED_PrintASCIIString(0U,10U,target.search_exhausted && !target.valid_seen?"NO TARGET HOLD":(char *)states[target.state],&afont8x6,OLED_COLOR_NORMAL);
  (void)snprintf(line,sizeof(line),"C:%u X:%d Y:%d",(unsigned)target.color,
    TARGET_CAMERA_LINK_TEST?(int)target_last_reply.dx:(int)target.dx,
    TARGET_CAMERA_LINK_TEST?(int)target_last_reply.dy:(int)target.dy);
  OLED_PrintASCIIString(0U,20U,line,&afont8x6,OLED_COLOR_NORMAL);
  if(TARGET_CAMERA_LINK_TEST)(void)snprintf(line,sizeof(line),"TXERR:%lu FOUND:%u",(unsigned long)target_ok_tx_errors,(unsigned)target_last_reply.found);
  else (void)snprintf(line,sizeof(line),"E:%u ARM:%u/%u/%u",(unsigned)target.error,(unsigned)a->state,(unsigned)a->fault,(unsigned)a->fault_axis);
  OLED_PrintASCIIString(0U,30U,line,&afont8x6,OLED_COLOR_NORMAL);
  (void)snprintf(line,sizeof(line),"OK:%lu RXF:%lu",(unsigned long)target_ok_tx_count,(unsigned long)target_rx_frame_count);
  OLED_PrintASCIIString(0U,40U,line,&afont8x6,OLED_COLOR_NORMAL);
  if(TARGET_CAMERA_LINK_TEST)(void)snprintf(line,sizeof(line),"ARM OFF PWM OFF");
  else (void)snprintf(line,sizeof(line),"N:%u LIVE:%u S:0/0",(unsigned)target.stable_count,target.valid_seen?1U:0U);
  OLED_PrintASCIIString(0U,50U,line,&afont8x6,OLED_COLOR_NORMAL);
}
int main(void)
{
  GPIO_InitTypeDef key={0};uint32_t draw_ms=0,page_ms=0;bool reset;
  HAL_Init();SystemClock_Config();reset=__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)!=RESET;__HAL_RCC_CLEAR_RESET_FLAGS();
  MX_GPIO_Init();MX_I2C1_Init();
  oled_ready=HAL_I2C_IsDeviceReady(&hi2c1,0x78U,2U,10U)==HAL_OK;
  if(oled_ready)OLED_Init();
  MX_TIM1_Init();MX_UART4_Init();MX_UART5_Init();
  bus_ready=ZDT_Init()==HAL_OK;
  if(!TargetBoard_Init() || !bus_ready)Target_Fault(&target,TARGET_ERR_IO,HAL_GetTick());
  if(reset && !TARGET_CAMERA_LINK_TEST){
    /* A reset may interrupt the long preparation goal: stop M3 too, never release. */
    if(bus_ready)ArmAction1_Stop();
    Target_Fault(&target,TARGET_ERR_PREP,HAL_GetTick());
  }
  watchdog.Instance=IWDG;watchdog.Init.Prescaler=IWDG_PRESCALER_64;watchdog.Init.Reload=1999U;
  if(HAL_IWDG_Init(&watchdog)!=HAL_OK)Error_Handler();
  key.Pin=GPIO_PIN_0;key.Mode=GPIO_MODE_INPUT;key.Pull=ARM_BUTTON_PRESSED_HIGH?GPIO_PULLDOWN:GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA,&key);ArmButton_Init(pressed(),HAL_GetTick());
  for(;;){
    TargetBoard_Service();
    if(ArmButton_Update(pressed(),HAL_GetTick()))TargetBoard_Key();
    if(oled_ready && !target_oled_io_failed){
      if(HAL_GetTick()-draw_ms>=250U){draw();draw_ms=HAL_GetTick();}
      if(HAL_GetTick()-page_ms>=15U){OLED_ShowNextPage();page_ms=HAL_GetTick();}
    }
    TargetBoard_Service();(void)HAL_IWDG_Refresh(&watchdog);HAL_Delay(1U);
  }
}
#endif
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
void SysTick_Handler(void)
{
  HAL_IncTick();
#if !TARGET_LASER_CALIBRATION
  TargetBoard_LaserTick();
#endif
}
void Error_Handler(void)
{
#if !TARGET_LASER_CALIBRATION
  TargetBoard_LaserOff();
#endif
  for(;;){}
}
void HardFault_Handler(void){Error_Handler();}
void MemManage_Handler(void){Error_Handler();}
void BusFault_Handler(void){Error_Handler();}
void UsageFault_Handler(void){Error_Handler();}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *f,uint32_t n){(void)f;(void)n;Error_Handler();}
#endif
