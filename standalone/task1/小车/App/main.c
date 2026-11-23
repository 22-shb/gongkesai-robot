/* Independent fixed-312 test: confirmed zero -> view -> single-ball pick/bin. */
#include "main.h"
#include "gpio.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "arm_button.h"
#include "chassis_motion.h"
#include "zdt_x42s.h"
#include "task1_board.h"
#include "task1_sequence.h"
#include "task1_pick_place.h"
#include "task1_single_ball.h"
#include "task1_direct_config.h"
#include "uart5_task8_test.h"
#include "arm_motor_release.h"
#include "servo_pwm.h"
#include "bno085_uart.h"
#include "drivebase.h"
#include "imu.h"
#include "motion_control.h"
#include "turn_control.h"
#include "oled.h"
#include <stdio.h>

#if TASK1_VISIBLE_TARGET_SEARCH
#define TASK1_DISPLAY_TITLE "T1 YOLO DROP"
#elif TASK1_SINGLE_BALL_ENABLED
#define TASK1_DISPLAY_TITLE "PICK312 BIN B6"
#else
#define TASK1_DISPLAY_TITLE "PICK312 BIN B6"
#endif

static IWDG_HandleTypeDef watchdog;
static bool motor_bus_ready, oled_ready, boot_ok, watchdog_ready;
static bool arm_bus_ready;
static ArmMotorReleaseStatus release_status;
static HAL_StatusTypeDef boot_status;
static uint32_t show_tick;
/* Debugger-readable final vision position; the sequence owns the grab trigger. */
volatile uint8_t task1_arm_position = 0xFFU;
volatile uint8_t task1_arm_event_count;
/* Passive UART evidence: count the IRQ independently of HAL's byte callback. */
volatile uint32_t task1_uart5_irq_count;
volatile uint32_t task1_uart5_last_irq_sr;
volatile uint8_t task1_boot_stage;
void SystemClock_Config(void);

static void boot_page(uint8_t stage,char *message)
{
  task1_boot_stage=stage;
  if(!oled_ready) return;
  OLED_NewFrame();
  OLED_PrintASCIIString(0U,0U,TASK1_DISPLAY_TITLE,&afont8x6,OLED_COLOR_NORMAL);
  OLED_PrintASCIIString(0U,24U,message,&afont8x6,OLED_COLOR_NORMAL);
  OLED_ShowFrame();
}

void UART5_IRQHandler(void)
{
  ++task1_uart5_irq_count;
  task1_uart5_last_irq_sr = UART5->SR;
  HAL_UART_IRQHandler(&huart5);
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{ Task1Board_RxComplete(uart); BNO085_UART_RxComplete(uart); }
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{ Task1Board_RxError(uart); BNO085_UART_RxError(uart); }

static bool key_pressed(void)
{
  return (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ==
    (ARM_BUTTON_PRESSED_HIGH != 0);
}

static void print_m1_degrees(uint8_t y,const char *label,int64_t units)
{
  char text[25];
  int64_t tenths=units*3600LL/65536LL;
  int64_t magnitude=tenths<0?-tenths:tenths;
  (void)snprintf(text,sizeof(text),"%s:%c%ld.%ld",label,
    tenths<0?'-':'+',(long)(magnitude/10LL),(long)(magnitude%10LL));
  OLED_PrintASCIIString(0U,y,text,&afont8x6,OLED_COLOR_NORMAL);
}

static bool show_m1_arrival(Task1SequenceState phase)
{
  const Task1PickStatus *pick=Task1PickPlace_GetStatus();
  const Task1PickM1Sample *sample=&pick->m1_arrival;
  char title[25];
  if((phase!=TASK1_SEQUENCE_PICK_PLACE && phase!=TASK1_SEQUENCE_DONE &&
      phase!=TASK1_SEQUENCE_STOPPED) || !sample->valid ||
      (HAL_GetTick()/2000U)%2U==0U) return false;
  OLED_NewFrame();
  (void)snprintf(title,sizeof(title),"BALL%u M1 ARRIVAL",(unsigned)pick->position);
  OLED_PrintASCIIString(0U,0U,title,&afont8x6,OLED_COLOR_NORMAL);
  print_m1_degrees(12U,"SET",sample->target_units-sample->base_units);
  print_m1_degrees(24U,"ACT",sample->current_units-sample->base_units);
  print_m1_degrees(36U,"ZERO",sample->base_units);
  print_m1_degrees(48U,"RAW",sample->current_units);
  OLED_ShowFrame();
  return true;
}

static bool show_uart5_diagnostics(Task1SequenceState phase)
{
  char line[25];
  uint32_t page = (HAL_GetTick()/2000U)%3U;
  uint32_t sr, cr1, cr3, pin, mode, af;
  if (page == 0U || Task1Board_Status()->qr_valid ||
      (phase != TASK1_SEQUENCE_IDLE && phase != TASK1_SEQUENCE_ROUTE)) return false;
  /* Never read DR here: that would consume a pending byte or clear errors.
   * These are observations only; no UART/GPIO/NVIC configuration is changed. */
  sr = UART5->SR; cr1 = UART5->CR1; cr3 = UART5->CR3;
  pin = (GPIOD->IDR >> 2U)&1U;
  mode = (GPIOD->MODER >> 4U)&3U;
  af = (GPIOD->AFR[0] >> 8U)&15U;
  OLED_NewFrame();
  OLED_PrintASCIIString(0U,0U,page == 1U ? "UART5 RX DIAG D1" : "UART5 RX DIAG D2",
                       &afont8x6,OLED_COLOR_NORMAL);
  if (page == 1U) {
    (void)snprintf(line,sizeof(line),"RX:%lu IRQ:%lu",(unsigned long)task1_rx_bytes,
                   (unsigned long)task1_uart5_irq_count);
    OLED_PrintASCIIString(0U,12U,line,&afont8x6,OLED_COLOR_NORMAL);
    (void)snprintf(line,sizeof(line),"EN:%u RE:%u IE:%u N:%u",
      (unsigned)((cr1&USART_CR1_UE)!=0U),(unsigned)((cr1&USART_CR1_RE)!=0U),
      (unsigned)((cr1&USART_CR1_RXNEIE)!=0U),(unsigned)NVIC_GetEnableIRQ(UART5_IRQn));
    OLED_PrintASCIIString(0U,24U,line,&afont8x6,OLED_COLOR_NORMAL);
    (void)snprintf(line,sizeof(line),"PD2:%u AF:%u MD:%u",(unsigned)pin,(unsigned)af,(unsigned)mode);
    OLED_PrintASCIIString(0U,36U,line,&afont8x6,OLED_COLOR_NORMAL);
    (void)snprintf(line,sizeof(line),"SR:%04lX RS:%02lX U:%lu",(unsigned long)sr,
      (unsigned long)huart5.RxState,(unsigned long)task1_uart_errors);
  } else {
    (void)snprintf(line,sizeof(line),"BRR:%04lX CLK:%u",(unsigned long)UART5->BRR,
                   (unsigned)((RCC->APB1ENR&RCC_APB1ENR_UART5EN)!=0U));
    OLED_PrintASCIIString(0U,12U,line,&afont8x6,OLED_COLOR_NORMAL);
    (void)snprintf(line,sizeof(line),"PM:%u BP:%02lX PEND:%u",(unsigned)__get_PRIMASK(),
      (unsigned long)__get_BASEPRI(),(unsigned)NVIC_GetPendingIRQ(UART5_IRQn));
    OLED_PrintASCIIString(0U,24U,line,&afont8x6,OLED_COLOR_NORMAL);
    (void)snprintf(line,sizeof(line),"CR1:%04lX CR3:%04lX",(unsigned long)cr1,(unsigned long)cr3);
    OLED_PrintASCIIString(0U,36U,line,&afont8x6,OLED_COLOR_NORMAL);
    (void)snprintf(line,sizeof(line),"LAST:%04lX PCLK:%lu",(unsigned long)task1_uart5_last_irq_sr,
                   (unsigned long)(HAL_RCC_GetPCLK1Freq()/1000000U));
  }
  OLED_PrintASCIIString(0U,48U,line,&afont8x6,OLED_COLOR_NORMAL);
  OLED_ShowFrame();
  return true;
}

static void show(void)
{
  static const char *const names[] = {"PA0 START", "WAIT QR", "WAIT VALID XY",
    "ALIGNING", "LOST WAIT", "DONE HOLD", "NO TARGET", "FAULT RESET", "STOPPED RESET"};
  const VisionAlign *a = Task1Board_Status();
  const Uart5Task8Status *route = Uart5Task8Test_GetStatus();
  Task1SequenceState phase = Task1Sequence_State();
  const volatile uint8_t *shown_qr=a->qr_valid?a->qr:task1_link_qr;
  const char *tx_state="--";
  char line[25];
  if(show_m1_arrival(phase)) return;
  if(show_uart5_diagnostics(phase)) return;
  if(phase==TASK1_SEQUENCE_SINGLE || (phase==TASK1_SEQUENCE_DONE &&
     Task1Single_GetStatus()->phase!=SINGLE_IDLE) ||
     (phase==TASK1_SEQUENCE_FAULT && Task1Single_GetStatus()->phase!=SINGLE_IDLE &&
      (HAL_GetTick()/2000U)%2U!=0U)) {
    static const char *const single_names[]={"IDLE","LOOK","STOP/COMMIT","PICK",
      "RESTORE VIEW","BIN MOVE","DONE","NO TARGET","STOPPED","FAULT","BIN LOOK","BIN SEEN HOLD",
      "RETURN TO BALL 2","ARM FACE BIN","BIN OPEN60","BIN RETRACT","SWEEP START","TRACE VLINE ONLY"};
    const Task1SingleStatus *single=Task1Single_GetStatus();
    bool show_joint_rpm=single->phase==SINGLE_PICK &&
      (Task1PickPlace_GetStatus()->state==TASK1_PICK_MOVING ||
       Task1PickPlace_GetStatus()->state==TASK1_PICK_LIFTING);
    OLED_NewFrame();
    OLED_PrintASCIIString(0U,0U,TASK1_DISPLAY_TITLE,&afont8x6,OLED_COLOR_NORMAL);
    if(single->phase==SINGLE_FAULT) {
      bool bin_fault=single->fault_from==SINGLE_BIN_LOOK || single->fault_from==SINGLE_BIN_HOLD;
      (void)snprintf(line,sizeof(line),bin_fault && single->error==ALIGN_ERROR_TIMEOUT?
        "BIN TIMEOUT / HOLD":"FAULT P:%u E:%u",(unsigned)single->fault_from,(unsigned)single->error);
      OLED_PrintASCIIString(0U,12U,line,&afont8x6,OLED_COLOR_NORMAL);
      (void)snprintf(line,sizeof(line),"SENT:%02X HAL:%u RX:%lu",(unsigned)single->last_sent_command,
        (unsigned)single->tx_status,(unsigned long)single->rx_count);
      OLED_PrintASCIIString(0U,24U,line,&afont8x6,OLED_COLOR_NORMAL);
      (void)snprintf(line,sizeof(line),"TXage:%lums",(unsigned long)(HAL_GetTick()-single->last_tx_tick));
      OLED_PrintASCIIString(0U,36U,line,&afont8x6,OLED_COLOR_NORMAL);
      (void)snprintf(line,sizeof(line),"STOP / JAW:%u",(unsigned)Task1PickPlace_GetStatus()->jaw_angle);
      OLED_PrintASCIIString(0U,48U,line,&afont8x6,OLED_COLOR_NORMAL);OLED_ShowFrame();return;
    }
    if(single->phase==SINGLE_BIN_LOOK || single->phase==SINGLE_BIN_HOLD) {
      const Task1PickStatus *held=Task1PickPlace_GetStatus();
      OLED_PrintASCIIString(0U,12U,single->phase==SINGLE_BIN_HOLD?"BIN ALIGNED / GATE":"BIN DEADZONE <3PX",&afont8x6,OLED_COLOR_NORMAL);
      if(single->bin_found) (void)snprintf(line,sizeof(line),"X:%d Y:%d C:%u",(int)single->bin_x,(int)single->bin_y,(unsigned)single->bin_score);
      else (void)snprintf(line,sizeof(line),!single->bin_received?"BIN: NO MODE18":
        (HAL_GetTick()-single->last_rx_tick>=TASK1_SINGLE_RX_TIMEOUT_MS?"BIN: RX STALE":"BIN: REPORT NO TARGET"));
      OLED_PrintASCIIString(0U,24U,line,&afont8x6,OLED_COLOR_NORMAL);
      (void)snprintf(line,sizeof(line),"DZ:%u J:%u S:%u",(unsigned)single->bin_stable,(unsigned)held->jaw_angle,(unsigned)single->bin_size);
      OLED_PrintASCIIString(0U,36U,line,&afont8x6,OLED_COLOR_NORMAL);
      if(single->bin_received && (HAL_GetTick()/2000U)%2U==0U) {
        int forward=(int)(single->bin_forward_rpm+(single->bin_forward_rpm>=0.0f?0.5f:-0.5f));
        int right=(int)(single->bin_right_rpm+(single->bin_right_rpm>=0.0f?0.5f:-0.5f));
        (void)snprintf(line,sizeof(line),"PID CMD F:%d R:%d",forward,right);
      } else if(single->bin_received) (void)snprintf(line,sizeof(line),"TX:%lums RX:%lums",
        (unsigned long)(HAL_GetTick()-single->last_tx_tick),(unsigned long)(HAL_GetTick()-single->last_rx_tick));
      else (void)snprintf(line,sizeof(line),"CMD:%02X HAL:%u TX:%lums",(unsigned)single->last_sent_command,
        (unsigned)single->tx_status,(unsigned long)(HAL_GetTick()-single->last_tx_tick));
      OLED_PrintASCIIString(0U,48U,line,&afont8x6,OLED_COLOR_NORMAL);OLED_ShowFrame();return;
    }
    if(phase==TASK1_SEQUENCE_FAULT)
      (void)snprintf(line,sizeof(line),"FAULT E:%u",(unsigned)a->error);
    else if(single->phase==SINGLE_PICK || single->phase==SINGLE_BIN ||
            single->phase==SINGLE_FACE_BIN || single->phase==SINGLE_BIN_RELEASE ||
            single->phase==SINGLE_BIN_RETRACT) {
      const Task1PickStatus *pick=Task1PickPlace_GetStatus();
      if(pick->state==TASK1_PICK_OPENING) (void)snprintf(line,sizeof(line),"GRAB OPEN60");
      else if(pick->taught_path && (pick->state==TASK1_PICK_MOVING ||
              pick->state==TASK1_PICK_LIFTING || pick->state==TASK1_PICK_BIN_MOVING ||
              pick->state==TASK1_PICK_BIN_FACING || pick->state==TASK1_PICK_BIN_RETRACTING)) {
        static const char *const stages[]={"HOLD","LOWER","LIFT","BIN RAISE","BIN TURN","BIN LOWER"};
        (void)snprintf(line,sizeof(line),"%s %u/%u",stages[pick->path_stage],
          (unsigned)(pick->path_step+1U),(unsigned)pick->path_total);
      }
      else if(pick->state==TASK1_PICK_MOVING) (void)snprintf(line,sizeof(line),
        ArmAction1_GetStatus()->launch_stage==1U?"GRAB M2 -> M3":"GRAB M2 + M3");
      else (void)snprintf(line,sizeof(line),pick->state==TASK1_PICK_RELEASING?"BIN OPEN60":"GRAB CLOSE0 / HOLD");
    }
    else if(single->search_forward) (void)snprintf(line,sizeof(line),"SWEEP %u RPM",
      (unsigned)(single->dx==VISION_SWEEP_FAST?TASK1_SINGLE_SWEEP_FAST_RPM:TASK1_SINGLE_BALL_TRACK_RPM));
    else (void)snprintf(line,sizeof(line),"%s",single_names[single->phase]);
    OLED_PrintASCIIString(0U,12U,line,&afont8x6,OLED_COLOR_NORMAL);
    if(single->phase==SINGLE_PICK && (ArmAction1_GetStatus()->held_axes & 1U)!=0U)
      (void)snprintf(line,sizeof(line),"M1 HOLD +260deg");
    else if(single->phase==SINGLE_ANCHOR_Y || single->phase==SINGLE_TRACE_BACK)
      (void)snprintf(line,sizeof(line),"P:%u I:%u T:%u E:%u",(unsigned)Task1Trace_GetStatus()->points,(unsigned)Task1Trace_GetStatus()->index,(unsigned)Task1Trace_GetStatus()->state,(unsigned)Task1Trace_GetStatus()->error);
    else (void)snprintf(line,sizeof(line),"POS:%u WANT:%u",
      (unsigned)single->target_position,(unsigned)single->target);
    OLED_PrintASCIIString(0U,24U,line,&afont8x6,OLED_COLOR_NORMAL);
    if(show_joint_rpm)
      (void)snprintf(line,sizeof(line),"RPM M2:%u M3:%u",
        (unsigned)ArmAction1_GetStatus()->command_rpm[1],
        (unsigned)ArmAction1_GetStatus()->command_rpm[2]);
    else if(single->phase==SINGLE_PICK || single->phase==SINGLE_BIN ||
            single->phase==SINGLE_FACE_BIN || single->phase==SINGLE_BIN_RELEASE ||
            single->phase==SINGLE_BIN_RETRACT)
      (void)snprintf(line,sizeof(line),"J:%u PWM:%luus",(unsigned)Task1PickPlace_GetStatus()->jaw_angle,
        (unsigned long)__HAL_TIM_GET_COMPARE(&htim1,TIM_CHANNEL_2));
    else (void)snprintf(line,sizeof(line),"C:%u X:%d Y:%d",(unsigned)single->color,(int)single->dx,(int)single->dy);
    OLED_PrintASCIIString(0U,36U,line,&afont8x6,OLED_COLOR_NORMAL);
    if(show_joint_rpm)
      (void)snprintf(line,sizeof(line),"J:%u CH2:%s H:%u",
        (unsigned)Task1PickPlace_GetStatus()->jaw_angle,
        ((TIM1->CR1&TIM_CR1_CEN)!=0U && (TIM1->BDTR&TIM_BDTR_MOE)!=0U &&
         (TIM1->CCER&TIM_CCER_CC2E)!=0U)?"ON":"OFF",
        (unsigned)Task1PickPlace_GetStatus()->servo_status);
    else if(single->phase==SINGLE_PICK || single->phase==SINGLE_BIN ||
            single->phase==SINGLE_FACE_BIN || single->phase==SINGLE_BIN_RELEASE ||
            single->phase==SINGLE_BIN_RETRACT)
      (void)snprintf(line,sizeof(line),"CH2:%s HAL:%u",
        ((TIM1->CR1&TIM_CR1_CEN)!=0U && (TIM1->BDTR&TIM_BDTR_MOE)!=0U &&
         (TIM1->CCER&TIM_CCER_CC2E)!=0U)?"ON":"OFF",(unsigned)Task1PickPlace_GetStatus()->servo_status);
    else if(phase!=TASK1_SEQUENCE_FAULT && (HAL_GetTick()/2000U)%2U==0U)
      (void)snprintf(line,sizeof(line),"CARRY:%u RX:%lu",(unsigned)single->carrying,(unsigned long)task1_rx_bytes);
    else
      (void)snprintf(line,sizeof(line),"TX:%lu V:%lu %02X/%u",(unsigned long)single->tx_count,
        (unsigned long)single->rx_count,(unsigned)single->last_command,(unsigned)single->tx_status);
    OLED_PrintASCIIString(0U,48U,line,&afont8x6,OLED_COLOR_NORMAL);
    OLED_ShowFrame(); return;
  }
  if(task1_qr_ack_status==HAL_OK && task1_qr_acks!=0U) tx_state="TXOK";
  else if(task1_qr_ack_status==HAL_ERROR || task1_qr_ack_status==HAL_TIMEOUT) tx_state="TXERR";
  else if(task1_link_qr[0]!=0U) tx_state="WAIT";
  OLED_NewFrame();
  OLED_PrintASCIIString(0U, 0U, TASK1_DISPLAY_TITLE, &afont8x6, OLED_COLOR_NORMAL);
  if (!boot_ok) (void)snprintf(line,sizeof(line),"BOOT FAIL H%u",(unsigned)boot_status);
  else if (phase == TASK1_SEQUENCE_IDLE)
    (void)snprintf(line,sizeof(line),"%s","ZERO PA0 START");
  else if (phase == TASK1_SEQUENCE_ROUTE) {
    if(route->step==2U && !route->qr_received)
      (void)snprintf(line,sizeof(line),"STEP2 WAIT QR");
    else if(route->step==2U && route->early_retract_started)
      (void)snprintf(line,sizeof(line),"STEP2 ARM RETURN");
    else (void)snprintf(line,sizeof(line),"ROUTE STEP %u/%u",(unsigned)route->step,
      (unsigned)UART5_TASK8_TOTAL_STEPS);
  }
  else if (phase == TASK1_SEQUENCE_WAIT_ARM)
    (void)snprintf(line,sizeof(line),"OBSERVE ARM");
  else if (phase == TASK1_SEQUENCE_FAULT)
    (void)snprintf(line,sizeof(line),"FAULT T%u A%u V%u",(unsigned)route->error,
      (unsigned)ArmAction1_GetStatus()->fault,(unsigned)a->error);
  else if (phase == TASK1_SEQUENCE_PICK_PLACE) {
    static const char *const pick_names[]={"WAIT","OPEN 60","PICK MOVE","CLAMP 0",
      "BIN MOVE","RELEASE 60","DONE","STOPPED","FAULT"};
    const Task1PickStatus *pick=Task1PickPlace_GetStatus();
    (void)snprintf(line,sizeof(line),"BALL%u %s",(unsigned)pick->position,
      pick_names[pick->state]);
  }
  else if(phase==TASK1_SEQUENCE_DONE)
    (void)snprintf(line,sizeof(line),"%s",a->result==0U?"NO TARGET":"PICK PLACE DONE");
  else (void)snprintf(line, sizeof(line), "%s", names[a->state]);
  OLED_PrintASCIIString(0U, 12U, line, &afont8x6, OLED_COLOR_NORMAL);
#if TASK1_DIRECT_FIXED_QR
  (void)snprintf(line,sizeof(line),"TASK:%u%u%u FIXED E:%u",(unsigned)shown_qr[0],
    (unsigned)shown_qr[1],(unsigned)shown_qr[2],(unsigned)a->error);
  (void)tx_state;
#else
  (void)snprintf(line, sizeof(line), "QR:%u%u%u %s E:%u", (unsigned)shown_qr[0],
    (unsigned)shown_qr[1], (unsigned)shown_qr[2], tx_state, (unsigned)a->error);
#endif
  OLED_PrintASCIIString(0U, 24U, line, &afont8x6, OLED_COLOR_NORMAL);
  if(phase==TASK1_SEQUENCE_WAIT_ARM)
    (void)snprintf(line,sizeof(line),"ARM:%u ZERO:%u POS:%u",
      (unsigned)ArmAction1_GetStatus()->state,(unsigned)ArmAction1_GetStatus()->zero_valid,
      (unsigned)ArmAction1_GetStatus()->at_action1);
  else if(a->state==ALIGN_FAULT && a->error==ALIGN_ERROR_UART)
    (void)snprintf(line,sizeof(line),"U:%lu H:%03lX R:%lu",
      (unsigned long)task1_uart_errors,(unsigned long)task1_uart_error_bits,
      (unsigned long)task1_uart_rearm_errors);
  else (void)snprintf(line, sizeof(line), "X:%d Y:%d", (int)a->dx, (int)a->dy);
  OLED_PrintASCIIString(0U, 36U, line, &afont8x6, OLED_COLOR_NORMAL);
  if(phase==TASK1_SEQUENCE_WAIT_ARM) {
    chassis_motion_status_t wait_motion;
    ChassisMotion_GetStatus(&wait_motion);
    (void)snprintf(line,sizeof(line),"STOP:%u P:%u M:%u",(unsigned)wait_motion.stop_confirmed,
      (unsigned)wait_motion.stop_pending,(unsigned)wait_motion.motion_pending);
  }
  else if (a->result == 0xFFU)
    (void)snprintf(line, sizeof(line), "RX:%lu U:%lu", (unsigned long)task1_rx_bytes,
                   (unsigned long)task1_uart_errors);
  else (void)snprintf(line, sizeof(line), "POS:%u HANDOFF:%u", (unsigned)a->result,
                     (unsigned)task1_arm_event_count);
  OLED_PrintASCIIString(0U, 48U, line, &afont8x6, OLED_COLOR_NORMAL);
  OLED_ShowFrame();
}


int main(void)
{
  GPIO_InitTypeDef key = {0};
  uint8_t position;
  HAL_StatusTypeDef result;
  zdt_wheel_t wheel;
  bool watchdog_reset;
  HAL_Init(); SystemClock_Config();
  watchdog_reset = __HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET;
  __HAL_RCC_CLEAR_RESET_FLAGS();
  MX_GPIO_Init();
  /* Clear a retained teaching screen before any motor UART transactions. */
  MX_I2C1_Init();
  oled_ready=HAL_I2C_IsDeviceReady(&hi2c1,0x78U,2U,30U)==HAL_OK;
  if(oled_ready) OLED_Init();
  boot_page(1U,"INIT UART / PWM");
  MX_TIM1_Init();
  MX_USART2_UART_Init(); MX_USART3_UART_Init(); MX_UART4_Init();
  MX_UART5_Init(); MX_USART6_UART_Init(); MX_USART1_UART_Init();
  ChassisMotion_Init();
  boot_status = Task1Board_Init() ? HAL_OK : HAL_ERROR;
  Task1Board_PollRx();
  boot_page(2U,"INIT MOTOR BUS");
  result = ArmMotor_Init();
  if (result == HAL_OK) motor_bus_ready = arm_bus_ready = true;
  else boot_status = result;
  boot_page(3U,"STOP CHASSIS");
  ChassisMotion_RequestStop();
  if (ChassisMotion_Service(HAL_GetTick()) != HAL_OK) boot_status = HAL_ERROR;
  Task1Board_PollRx();
  if (watchdog_reset) boot_status = HAL_ERROR; /* Never auto-release on watchdog reset. */
  if (boot_status == HAL_OK) {
    for (wheel=ZDT_WHEEL_LF;wheel<=ZDT_WHEEL_RR;wheel=(zdt_wheel_t)((uint8_t)wheel+1U)) {
      result=ZDT_WheelStop(wheel);
      if (result!=HAL_OK) boot_status=result;
      result=ZDT_WheelEnable(wheel,false);
      if (result!=HAL_OK) boot_status=result;
    }
  }
  if (!watchdog_reset) {
    result=ServoPWM_InitAtAngles(20U,0U);
    if (result!=HAL_OK) boot_status=result;
  }
  Task1Board_PollRx();
  if (boot_status==HAL_OK) {
    if (oled_ready) {
      OLED_NewFrame();
      OLED_PrintASCIIString(0U,0U,TASK1_DISPLAY_TITLE,&afont8x6,OLED_COLOR_NORMAL);
      OLED_PrintASCIIString(0U,24U,"SUPPORT ARM / RELEASE",&afont8x6,OLED_COLOR_NORMAL);
      OLED_ShowFrame();
    }
    {
      uint32_t prepare_tick=HAL_GetTick();
      while(HAL_GetTick()-prepare_tick<500U) {
        Task1Board_PollRx(); HAL_Delay(1U);
      }
    }
    boot_page(4U,"CHECK ARM RELEASE");
    result=ArmMotorRelease_All(&release_status);
    if (result!=HAL_OK || release_status.released_mask!=7U)
      boot_status=result==HAL_OK?HAL_ERROR:result;
  }
  Task1Board_PollRx();
  /* Direct test does not initialize or wait for the route IMU. */
  boot_page(5U,"INIT TASK / WAIT PA0");
  ArmAction1_Init();
  if (watchdog_reset && arm_bus_ready) ArmAction1_Stop();
  Task1Sequence_Init();
  boot_ok=boot_status==HAL_OK && Task1Sequence_State()==TASK1_SEQUENCE_IDLE;
  if (!boot_ok) Task1Board_Fault(ALIGN_ERROR_MOTOR);
  /* Enable after the original bounded boot-release sequence. */
  watchdog.Instance = IWDG;
  watchdog.Init.Prescaler = IWDG_PRESCALER_64;
  watchdog.Init.Reload = 1999U; /* Approximately 4 s; reset never auto-releases arm. */
  if (HAL_IWDG_Init(&watchdog) != HAL_OK) Error_Handler();
  watchdog_ready = true;
  __HAL_RCC_GPIOA_CLK_ENABLE();
  key.Pin = GPIO_PIN_0; key.Mode = GPIO_MODE_INPUT;
  key.Pull = ARM_BUTTON_PRESSED_HIGH ? GPIO_PULLDOWN : GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &key);
  ArmButton_Init(key_pressed(), HAL_GetTick());
  task1_boot_stage=6U;
  for (;;) {
    Task1Board_PollRx();
    if (ArmButton_Update(key_pressed(), HAL_GetTick())) {
      if (boot_ok && Task1Sequence_State()==TASK1_SEQUENCE_IDLE) {
        if (!ArmAction1_ConfirmZero() || !drive_init() || ServoPWM_SetAngle(TIM_CHANNEL_1,70U)!=HAL_OK ||
            ServoPWM_SetAngle(TIM_CHANNEL_2,60U)!=HAL_OK) {
          boot_ok=false; boot_status=HAL_ERROR; Task1Board_Fault(ALIGN_ERROR_MOTOR);
        } else {
          Task1Board_PollRx();
          if (!Task1Sequence_Start(HAL_GetTick())) { boot_ok=false; boot_status=HAL_ERROR; }
        }
      } else if (Task1Sequence_State()!=TASK1_SEQUENCE_IDLE) Task1Sequence_Stop();
    }
    Task1Sequence_Update(HAL_GetTick());
    if (Task1Sequence_TakeAlignmentResult(&position)) {
      task1_arm_position = position;
      /* Position 0 is diagnostic only and must never trigger a grab. */
      if (position >= 1U && position <= 3U) ++task1_arm_event_count;
    }
    if (oled_ready && HAL_GetTick()-show_tick >= 250U) {
      show(); show_tick = HAL_GetTick();
    }
    (void)HAL_IWDG_Refresh(&watchdog);
    HAL_Delay(1U);
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clock = {0};
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState = RCC_HSE_ON; osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLM = 8U; osc.PLL.PLLN = 336U;
  osc.PLL.PLLP = RCC_PLLP_DIV2; osc.PLL.PLLQ = 4U;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();
  clock.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clock.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clock.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clock.APB1CLKDivider = RCC_HCLK_DIV4; clock.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

void Error_Handler(void)
{
  /* Keep SysTick/interrupts available for bounded UART stop retries.
   * Watchdog reset returns to boot stop and requires a new PA0 start. */
  boot_page(0xFFU,"BOOT ERROR");
  if (arm_bus_ready) ArmAction1_Stop();
  for (;;) {
    if (motor_bus_ready) {
      ChassisMotion_RequestStop();
      (void)ChassisMotion_Service(HAL_GetTick());
    }
    if (!watchdog_ready) __NOP();
  }
}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{ (void)file; (void)line; Error_Handler(); }
#endif
