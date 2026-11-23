#include "main.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../App/task3_board.c"
MockRegisters mock_uart5;
UART_HandleTypeDef huart5;
static ArmAction1Status mock_arm;
static chassis_motion_status_t mock_car;
static uint32_t tick,masked;
static bool prep_done;
static unsigned io_ops,arm_moves,car_moves,cam_starts,cam_selects,grip_calls;
static uint16_t last_grip;
static float last_wheels[4];
static int64_t positions[7];
static uint8_t fail_read;
uint32_t HAL_GetTick(void){return tick;}
uint32_t __get_PRIMASK(void){return masked;}
void __disable_irq(void){masked=1U;}
void __set_PRIMASK(uint32_t p){masked=p;}
void HAL_NVIC_SetPriority(uint32_t irq,uint32_t pre,uint32_t sub){(void)pre;(void)sub;assert(irq==53U);}
void HAL_NVIC_EnableIRQ(uint32_t irq){assert(irq==53U);}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t *p,uint16_t n,uint32_t ms)
{
  (void)ms;assert(!masked && u==&huart5);
  if(n==2U){
    assert(p[0]=='O' && p[1]=='K' && mock_arm.state==ARM_ACTION_DONE && cam_selects==1U);
    ++cam_starts;
  }else{
    assert(n==4U && p[0]==0xA5U && p[3]==0x5AU);
    if(p[1]==TASK3_SCAN_MODE){assert(p[2]==TASK3_SHAPE && !cam_starts);++cam_selects;}
    else assert((p[1]==0U || p[1]==1U) && !p[2]);
  }
  ++io_ops;return HAL_OK;
}
HAL_StatusTypeDef ServoPWM_SetAngle(uint32_t channel,uint16_t angle)
{
  assert(channel==TIM_CHANNEL_2);
  assert(angle==(grip_calls ? 0U : 90U));
  if(grip_calls)assert(mock_arm.state==ARM_ACTION_DONE && arm_moves==8U);
  last_grip=angle;
  ++grip_calls;
  return HAL_OK;
}
void ArmAction1_Init(void){memset(&mock_arm,0,sizeof(mock_arm));}
const ArmAction1Status *ArmAction1_GetStatus(void){return &mock_arm;}
bool ArmAction1_ConfirmZero(void){mock_arm.state=ARM_ACTION_READY;mock_arm.zero_valid=1U;memcpy(mock_arm.base,positions,sizeof(mock_arm.base));return true;}
bool ArmAction1_MoveToOffsetsCoordinatedCdeg(const int32_t p[3],const uint16_t rpm[3])
{
  if(arm_moves==8U){
    assert(grip_calls==2U && last_grip==0U && tick-grip_tick>=TASK3_GRIP_SETTLE_MS);
    assert(p[0]==26280 && p[1]==-12988 && p[2]==37268);
    assert(mock_arm.target[0]==(int64_t)p[0]*65536/36000);
    assert(rpm[0]==18 && rpm[1]==6 && rpm[2]==6);
    for(unsigned wheel=0;wheel<4;wheel++)assert(last_wheels[wheel]==0.0f);
  }else{
    if(!arm_moves)assert(p[0]==26000 && p[1]==11000 && p[2]==9000);
    else assert(grip_calls==1U && last_grip==TASK3_GRIP_OPEN_DEG);
    assert(rpm[0]==18 && rpm[1]==18 && rpm[2]==20);
  }
  for(unsigned axis=0;axis<3;axis++)mock_arm.target[axis]=(int64_t)p[axis]*65536/36000;
  ++arm_moves;
  mock_arm.state=ARM_ACTION_MOVING;return true;
}
void ArmAction1_Update(uint32_t now){(void)now;if(prep_done){mock_arm.state=ARM_ACTION_DONE;memcpy(positions,mock_arm.target,sizeof(mock_arm.target));memcpy(mock_arm.current,positions,sizeof(mock_arm.current));}}
bool ArmAction1_VerifyHold(void){return true;}
void ArmAction1_Stop(void){mock_arm.state=ARM_ACTION_STOPPED;mock_arm.stop_status=HAL_OK;}
HAL_StatusTypeDef ZDT_Stop(zdt_bus_t bus,uint8_t addr,zdt_sync_t sync)
{assert(bus==ZDT_BUS_ARM && addr>=1U && addr<=3U && sync==ZDT_SYNC_NOW && !masked);++io_ops;return HAL_OK;}
HAL_StatusTypeDef ZDT_ReadPosition(zdt_bus_t bus,uint8_t addr,int64_t *pos,uint32_t ms)
{(void)ms;assert(bus==ZDT_BUS_ARM && addr>=1 && addr<=3 && !masked);++io_ops;if(addr==fail_read)return HAL_TIMEOUT;*pos=positions[addr-1];return HAL_OK;}
HAL_StatusTypeDef ZDT_ReadStatusFlags(zdt_bus_t bus,uint8_t addr,uint8_t *flags,uint32_t ms)
{(void)ms;assert(bus==ZDT_BUS_ARM && addr>=1 && addr<=3 && !masked);*flags=3U;++io_ops;return HAL_OK;}
HAL_StatusTypeDef ZDT_WheelReadPosition(zdt_wheel_t wheel,int64_t *pos,uint32_t ms)
{(void)ms;assert(wheel>=1 && wheel<=4 && !masked);*pos=positions[wheel+2];++io_ops;return HAL_OK;}
HAL_StatusTypeDef ZDT_WheelReadStatusFlags(zdt_wheel_t wheel,uint8_t *flags,uint32_t ms)
{(void)ms;assert(wheel>=1 && wheel<=4 && !masked);*flags=3U;++io_ops;return HAL_OK;}
void ChassisMotion_Init(void){memset(&mock_car,0,sizeof(mock_car));}
HAL_StatusTypeDef ChassisMotion_EnableAndVerify(void){mock_car.drivers_ready=true;return HAL_OK;}
HAL_StatusTypeDef ChassisMotion_SubmitWheelRpm(float lf,float lr,float rf,float rr)
{assert(lf>= -TASK3_ALIGN_MAX_RPM && lf<=TASK3_SEARCH_RPM && lf==lr && lf==rf && lf==rr);last_wheels[0]=lf;last_wheels[1]=lr;last_wheels[2]=rf;last_wheels[3]=rr;mock_car.stop_confirmed=false;++car_moves;++io_ops;return HAL_OK;}
void ChassisMotion_RequestStop(void){mock_car.stop_pending=true;memset(last_wheels,0,sizeof(last_wheels));++io_ops;}
HAL_StatusTypeDef ChassisMotion_Service(uint32_t now)
{(void)now;if(mock_car.stop_pending){mock_car.stop_pending=false;mock_car.stop_confirmed=true;}return HAL_OK;}
void ChassisMotion_GetStatus(chassis_motion_status_t *s){*s=mock_car;}
HAL_StatusTypeDef ChassisMotion_PollHealth(uint32_t now){(void)now;return HAL_OK;}
static void inject(uint8_t b)
{
  unsigned before=io_ops;mock_uart5.SR=USART_SR_RXNE;mock_uart5.DR=b;UART5_IRQHandler();mock_uart5.SR=0;
  assert(io_ops==before); /* ISR never executes motor/UART TX work. */
}

static void packet(uint8_t mode,uint8_t shape,uint8_t valid,int16_t dx,int16_t dy,uint16_t slot,uint32_t t)
{
  uint8_t b[14]={0xA3,0xB3,0,0,0,0,0,0,0,0,0,0,0,0xC3};unsigned i;
  tick=t;b[2]=mode;b[3]=shape;b[4]=valid;b[5]=valid?90U:0U;
  b[6]=(uint8_t)dx;b[7]=(uint8_t)((uint16_t)dx>>8);b[8]=(uint8_t)dy;b[9]=(uint8_t)((uint16_t)dy>>8);b[10]=(uint8_t)slot;
  for(i=2;i<12;i++)b[12]=(uint8_t)(b[12]+b[i]);
  for(i=0;i<14;i++)inject(b[i]);
}
static void service(uint32_t t){tick=t;Task3Board_Service();}
static void frame(uint8_t valid,int16_t dx,uint16_t slot,uint32_t t)
{
  packet(TASK3_SCAN_MODE,TASK3_SHAPE,valid,dx,valid?60:0,slot,t);
  service(t);
}
static void setup(void)
{
  tick=0U;prep_done=false;fail_read=0U;
  io_ops=arm_moves=car_moves=cam_starts=cam_selects=grip_calls=0U;
  memset(positions,0,sizeof(positions));
  assert(Task3Board_Init());
  Task3Board_Key();
  assert(task3.state==TASK3_PREP);
  prep_done=true;
  service(100);
  assert(task3.state==TASK3_WAIT && cam_starts==1U && arm_moves==1U);
  for(uint32_t t=150;t<=1100;t+=50)frame(0,0,1,t);
  assert(task3.state==TASK3_SEARCH && car_moves && last_wheels[0]==TASK3_SEARCH_RPM);
  for(unsigned wheel=1;wheel<4;wheel++)assert(last_wheels[wheel]==last_wheels[0]);
}
int main(void)
{
  setup();
  frame(1,60,3,1150);
  assert(task3.state==TASK3_APPROACH && last_wheels[0]==TASK3_APPROACH_RPM && arm_moves==1U);
  packet(TASK3_SCAN_MODE,TASK3_SHAPE,1,40,60,3,1190);
  packet(TASK3_SCAN_MODE,TASK3_SHAPE,0,0,0,1,1191);
  service(1191);
  assert(task3.target_seen && task3.slot==3 && task3.state==TASK3_WAIT && last_wheels[0]==0.0f);
  frame(1,-50,3,1200);
  assert(last_wheels[0]==0.0f && arm_moves==1U);
  for(uint32_t t=1250;t<=2250;t+=50)frame(1,-50,3,t);
  assert(task3.state==TASK3_TRACK && last_wheels[0]<0.0f && arm_moves==1U);
  for(uint32_t t=2300;t<=3400;t+=50)frame(1,0,3,t);
  assert(task3.state==TASK3_DONE && task3.slot==3 && last_wheels[0]==0.0f);
  for(uint32_t t=3450;t<=5450;t+=50)service(t);
  assert(task3_pick==TASK3_PICK_RECOVERED && grip_calls==2U && last_grip==TASK3_GRIP_CLOSE_DEG);
  assert(arm_moves==9U && task3.slot==3);
  setup();
  positions[3]=400000;
  for(uint32_t t=1150;t<=1550;t+=50)frame(0,0,1,t);
  assert(task3.error==TASK3_ERR_LIMIT && last_wheels[0]==0.0f && !grip_calls);
  setup();
  for(uint32_t t=1150;t<=2600 && task3.state!=TASK3_DONE;t+=50)frame(1,0,1,t);
  assert(task3.state==TASK3_DONE && task3_pick==TASK3_PICK_OPENING);
  service(tick+TASK3_GRIP_SETTLE_MS);
  assert(task3_pick==TASK3_PICK_MOVING && grip_calls==1U);
  Task3Board_Key();
  service(tick+1000);
  assert(task3.state==TASK3_STOPPED && mock_arm.state==ARM_ACTION_STOPPED && grip_calls==1U);
  puts("PASS: forward wheels, early brake, encoder limit, action 2, closed-grip recovery and PA0 stop");
  return 0;
}
