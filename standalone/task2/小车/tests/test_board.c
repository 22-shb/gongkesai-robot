#include "main.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../App/target_board.c"
MockRegisters mock_uart5;
UART_HandleTypeDef huart5;
static ArmAction1Status arm;
static uint32_t tick,masked;
static GPIO_PinState laser_pin;
static unsigned laser_starts;
static unsigned io_ops,servo_inits,arm_stops,motor_moves[3],camera_requests;
static unsigned motor_reply_waits,motor_queries,camera_stops;
static unsigned staged_mask,sync_triggers;static uint16_t staged_rpm[2];
static unsigned servo_sets,servo_boot_waits;
static bool servo_zero_pending;
static uint8_t fail_speed_axis;static bool fail_sync;
static bool prep_done;
static uint8_t fail_read_axis;
static uint8_t last_handshake[6];
static FILE *command_capture;
uint32_t HAL_GetTick(void){return tick;}
void HAL_GPIO_WritePin(GPIO_TypeDef *port,uint16_t pin,GPIO_PinState state)
{
  assert(port==GPIOA && pin==GPIO_PIN_1);
  if(state==GPIO_PIN_SET){assert(masked && laser_pin==GPIO_PIN_RESET);++laser_starts;}
  laser_pin=state;
}
uint32_t __get_PRIMASK(void){return masked;}
void __disable_irq(void){masked=1;}
void __set_PRIMASK(uint32_t p){masked=p;}
void HAL_NVIC_SetPriority(uint32_t irq,uint32_t pre,uint32_t sub){(void)pre;(void)sub;assert(irq==53);}
void HAL_NVIC_EnableIRQ(uint32_t irq){assert(irq==53);}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t *p,uint16_t n,uint32_t ms)
{(void)ms;assert(!masked && u==&huart5 && p[0]==0xA5 && p[3]==0x5A);assert(n==4||n==6);if(n==6){assert(p[1]==3 && p[2]>=1 && p[2]<=3 && p[4]=='O' && p[5]=='K');memcpy(last_handshake,p,6);++camera_requests;}else ++camera_stops;if(command_capture)assert(fwrite(p,1,n,command_capture)==n);++io_ops;return HAL_OK;}
HAL_StatusTypeDef ServoPWM_InitAtAngles(uint16_t a,uint16_t b){assert(a==0&&b==0);++servo_inits;servo_zero_pending=true;return HAL_OK;}
HAL_StatusTypeDef ServoPWM_SetAngle(uint32_t channel,uint16_t angle)
{assert((channel==TIM_CHANNEL_1 || channel==TIM_CHANNEL_2) && angle==0 && servo_inits);++servo_sets;return HAL_OK;}
void HAL_Delay(uint32_t ms){assert(ms==1000 && servo_zero_pending && arm.state==ARM_ACTION_WAIT_ZERO);servo_zero_pending=false;++servo_boot_waits;}
void ArmAction1_Init(void){memset(&arm,0,sizeof(arm));}
const ArmAction1Status *ArmAction1_GetStatus(void){return &arm;}
bool ArmAction1_ConfirmZero(void){return true;}
bool ArmAction1_MoveToOffsetsCoordinatedCdeg(const int32_t p[3],const uint16_t rpm[3])
{assert(servo_sets>=2 && servo_boot_waits && p[0]==26000 && p[1]==-15300 && p[2]==37800 && rpm[2]==20);arm.state=ARM_ACTION_MOVING;return true;}
void ArmAction1_Update(uint32_t now){(void)now;if(prep_done)arm.state=ARM_ACTION_DONE;}
bool ArmAction1_VerifyHold(void){return true;}
void ArmAction1_Stop(void){++arm_stops;arm.state=ARM_ACTION_STOPPED;}
HAL_StatusTypeDef ZDT_Stop(zdt_bus_t bus,uint8_t addr,zdt_sync_t sync)
{assert(bus==ZDT_BUS_ARM && addr>=1 && addr<=2 && sync==ZDT_SYNC_NOW && !masked);++io_ops;return HAL_OK;}
HAL_StatusTypeDef ZDT_WaitReply(zdt_bus_t bus,uint8_t addr,uint8_t code,uint8_t *reply,uint32_t ms)
{(void)ms;assert(bus==ZDT_BUS_ARM && addr>=1 && addr<=2 && (code==0xFE||code==0xFD));*reply=0xFFU;++motor_reply_waits;++io_ops;return HAL_TIMEOUT;}
HAL_StatusTypeDef ZDT_MovePositionEmm(zdt_bus_t bus,uint8_t addr,zdt_dir_t dir,uint16_t rpm,uint8_t accel,uint32_t pulses,zdt_move_mode_t mode,zdt_sync_t sync)
{(void)rpm;(void)accel;assert(bus==ZDT_BUS_ARM && addr>=1 && addr<=2 && pulses>0 && mode==ZDT_MOVE_REL_NOW && sync==ZDT_SYNC_NOW && !masked);assert(dir==ZDT_DIR_CCW);++motor_moves[addr-1];++io_ops;return HAL_OK;}
HAL_StatusTypeDef ZDT_SetSpeedEmm(zdt_bus_t bus,uint8_t addr,zdt_dir_t dir,uint16_t rpm,uint8_t accel,zdt_sync_t sync)
{assert(bus==ZDT_BUS_ARM && addr>=1 && addr<=2 && sync==ZDT_SYNC_CACHE && !masked);assert(rpm<=25 && accel==100);if(rpm)assert(dir==ZDT_DIR_CCW);++io_ops;if(addr==fail_speed_axis)return HAL_TIMEOUT;staged_rpm[addr-1]=rpm;staged_mask|=1U<<(addr-1);return HAL_OK;}
HAL_StatusTypeDef ZDT_TriggerSync(zdt_bus_t bus)
{unsigned axis;assert(bus==ZDT_BUS_ARM && staged_mask==3 && !masked);++io_ops;if(fail_sync)return HAL_TIMEOUT;for(axis=0;axis<2;axis++)if(staged_rpm[axis])++motor_moves[axis];staged_mask=0;++sync_triggers;return HAL_OK;}
HAL_StatusTypeDef ZDT_ReadPosition(zdt_bus_t bus,uint8_t addr,int64_t *pos,uint32_t ms)
{(void)ms;assert(bus==ZDT_BUS_ARM && addr>=1 && addr<=3 && !masked);++io_ops;++motor_queries;if(addr==fail_read_axis)return HAL_TIMEOUT;*pos=arm.current[addr-1];return HAL_OK;}
HAL_StatusTypeDef ZDT_ReadStatusFlags(zdt_bus_t bus,uint8_t addr,uint8_t *flags,uint32_t ms)
{(void)ms;assert(bus==ZDT_BUS_ARM && addr>=1 && addr<=3 && !masked);*flags=3;++io_ops;return HAL_OK;}
static void inject(uint8_t b)
{unsigned before=io_ops;mock_uart5.SR=USART_SR_RXNE;mock_uart5.DR=b;UART5_IRQHandler();mock_uart5.SR=0;assert(io_ops==before);}
static void packet_color(uint8_t color,int16_t dx,int16_t dy,uint32_t t)
{
  uint8_t b[14]={0xA3,0xB3,3,3,1,90,0,0,0,0,80,0,0,0xC3};unsigned i;
  tick=t;b[3]=color;b[6]=(uint8_t)dx;b[7]=(uint8_t)((uint16_t)dx>>8);b[8]=(uint8_t)dy;b[9]=(uint8_t)((uint16_t)dy>>8);
  for(i=2;i<12;i++){b[12]=(uint8_t)(b[12]+b[i]);}
  for(i=0;i<14;i++)inject(b[i]);
}
static void packet(int16_t dx,int16_t dy,uint32_t t){packet_color(3U,dx,dy,t);}
static void service(uint32_t t){tick=t;TargetBoard_Service();}
int main(void)
{
  unsigned i,before;
  assert(TargetBoard_Init());assert(target.state==TARGET_IDLE && servo_inits==1 && servo_boot_waits==1 && !servo_sets && !motor_moves[0] && !motor_moves[1]);
  TargetBoard_Key();assert(target.state==TARGET_PREP && servo_inits==1 && !camera_requests);
  packet(80,80,10);TargetBoard_Service();assert(!camera_requests && !motor_moves[0]);
  prep_done=true;
  for(i=20;i<=600;i+=10)service(i);
  assert(target.state==TARGET_TRACK && camera_requests==1);
  packet(80,80,650);TargetBoard_Service();assert(motor_moves[0]==1 && motor_moves[1]==1 && motor_moves[2]==0);
  for(i=0;i<300;i++)inject(0xCC);
  assert(rx_error && target_rx_overflows>0);service(660);assert(target.stopping && !target.stable_count && head==tail);
  before=motor_moves[0];packet(80,80,670);TargetBoard_Service();assert(motor_moves[0]==before);
  for(i=680;i<=1000;i+=10)service(i);
  packet(80,80,1010);TargetBoard_Service();assert(motor_moves[0]==before+1);
  mock_uart5.SR=USART_SR_ORE;UART5_IRQHandler();mock_uart5.SR=0;service(1020);assert(target_rx_errors==1 && target.stopping);
  packet(0,0,1030);service(1150);assert(target.stable_count==0); /* aged queue not alignment */
  TargetBoard_Key();assert(target.state==TARGET_STOPPED && servo_inits==1 && !motor_moves[2]);
  assert(motor_reply_waits==0 && motor_queries==0);
  assert(TargetBoard_Init());TargetBoard_Key();
  for(i=1300;i<=1900;i+=10)service(i);
  assert(target.state==TARGET_TRACK);before=motor_moves[0];
  {unsigned old_camera_stops=camera_stops;
   for(i=0;i<30;i++){packet(80,80,2000+120*i);TargetBoard_Service();}
   assert(target.state==TARGET_TRACK && target.error==TARGET_OK && motor_moves[0]>=before+30);
   assert(camera_stops==old_camera_stops && motor_reply_waits==0 && motor_queries==0);
  }
  puts("PASS real board: zero ACK waits/position polls in aiming, continuous camera-driven writes despite no replies, initial preparation unchanged");
  command_capture=fopen("docs/camera-run-command-stream.bin","wb");assert(command_capture);
  assert(TargetBoard_Init());TargetBoard_Key();service(6000);service(6200);
  {unsigned j;uint32_t time=6350;unsigned initial_stops=camera_stops,initial_requests=camera_requests;
   for(j=0;j<5;j++){packet_color(3,0,0,time);TargetBoard_Service();time+=50;}
   assert(target.state==TARGET_VERIFY && camera_stops==initial_stops);
   assert(laser_pin==GPIO_PIN_RESET && laser_starts==0);
   for(j=0;j<4;j++){service(time);time+=50;}
   assert(target.state==TARGET_DONE && camera_stops==initial_stops+1 && motor_reply_waits==0 && motor_queries>=3);
   assert(laser_pin==GPIO_PIN_SET && laser_starts==1);
   tick+=TARGET_LASER_PULSE_MS-1U;TargetBoard_LaserTick();
   assert(laser_pin==GPIO_PIN_SET);
   ++tick;TargetBoard_LaserTick();
   assert(laser_pin==GPIO_PIN_RESET);
   time=tick+50U;
   {unsigned old_sync=sync_triggers,old_queries=motor_queries,old_sets=servo_sets;
    for(j=0;j<50;j++){packet_color((uint8_t)(j%3+1),80,80,time);TargetBoard_Service();time+=50;}
    assert(target.state==TARGET_DONE && target.color==3 && sync_triggers==old_sync && motor_queries==old_queries && servo_sets==old_sets && camera_requests==initial_requests);
    assert(laser_pin==GPIO_PIN_RESET && laser_starts==1);
   }
  }
  assert(fclose(command_capture)==0);command_capture=NULL;
  puts("PASS real board single blue: fresh M1 stationary confirmation then camera STOP, DONE ignores late frames, no red/green/scan/servo corrections");
  assert(TargetBoard_Init());TargetBoard_Key();service(10000);service(10200);
  fail_read_axis=1;
  for(i=0;i<5;i++){packet(0,0,10350+50*i);TargetBoard_Service();}
  assert(target.state==TARGET_VERIFY);
  for(i=10600;i<=13600;i+=50)service(i);
  assert(target.state==TARGET_FAULT && target.error==TARGET_ERR_STOP && target.fault_axis==1 && target_motor_fault.command==0x36);
  fail_read_axis=0;
  puts("PASS real board missing M1 feedback: explicit E6 AX1 STOP TIMEOUT, never false DONE");
  assert(sync_triggers>30);
  {unsigned previous=sync_triggers;fail_speed_axis=2;assert(!track_axes(-25,-25));assert(sync_triggers==previous);fail_speed_axis=0;staged_mask=0;
   fail_sync=true;assert(!track_axes(-25,-25));fail_sync=false;staged_mask=0;}
  puts("PASS speed pair: both cached before one sync trigger,25RPM cap, partial UART write never triggers pair");
  return 0;
}
