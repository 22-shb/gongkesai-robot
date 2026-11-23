#include "task1_board.h"
#include "task1_single_ball.h"
#include "chassis_motion.h"
#include "usart.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart5 = {.instance=5U}, huart2 = {.instance=2U};
static uint32_t now;
static uint8_t *rx_address;
static chassis_motion_status_t motion;
static HAL_StatusTypeDef rx_status, service_status, enable_status, health_status;
static HAL_StatusTypeDef tx_status;
static unsigned ack_transmits;
static uint8_t single_command[4];
static unsigned single_transmits;
static unsigned submits, stops, services, aborts, checks;
static bool defer_stop;
static float sent[4];
#define CHECK(condition) do { assert(condition); ++checks; } while (0)
uint32_t HAL_GetTick(void) { return now; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *u, uint8_t *data, uint16_t len)
{
  assert(u==&huart5 && len==1U); rx_address=data;
  /* The real UART_Start_Receive_IT clears ErrorCode before arming RX. */
  if(rx_status==HAL_OK) { u->ErrorCode=HAL_UART_ERROR_NONE; u->RxState=HAL_UART_STATE_BUSY_RX; }
  return rx_status;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u)
{ assert(u==&huart5); ++aborts; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t *data,
                                   uint16_t size,uint32_t timeout)
{
  assert(u==&huart5 && (size==2U || size==4U) && timeout==10U);
  if(size==4U) {
    assert(data[0]==0xA5U && data[3]==0x5AU);
    memcpy(single_command,data,4U); ++single_transmits; return tx_status;
  }
  assert(data[0]=='o' && data[1]=='k'); ++ack_transmits; return tx_status;
}
void test_clear_ore(UART_HandleTypeDef *u) { assert(u==&huart5); }
void HAL_NVIC_SetPriority(int irq, unsigned p, unsigned s) { assert(irq==5 && p==1U && s==0U); }
void HAL_NVIC_EnableIRQ(int irq) { assert(irq==5); }
HAL_StatusTypeDef ChassisMotion_EnableAndVerify(void) { return enable_status; }
void ChassisMotion_GetStatus(chassis_motion_status_t *s) { *s=motion; }
void ChassisMotion_RequestStop(void) { ++stops; motion.stop_pending=true; motion.stop_confirmed=false; }
HAL_StatusTypeDef ChassisMotion_SubmitWheelRpm(float lf, float lr, float rf, float rr)
{
  float rpm[4]={lf,lr,rf,rr}; unsigned i;
  assert(!motion.stop_pending && !motion.fault_latched);
  for(i=0U;i<4U;++i) assert(rpm[i]==floorf(rpm[i]) && fabsf(rpm[i])<=TASK1_SINGLE_SWEEP_FAST_RPM);
  (void)memcpy(sent,rpm,sizeof(sent)); ++submits; motion.stop_confirmed=false;
  return HAL_OK;
}
HAL_StatusTypeDef ChassisMotion_Service(uint32_t tick)
{
  assert(tick==now); ++services;
  if (motion.stop_pending && service_status==HAL_OK && !defer_stop) {
    motion.stop_confirmed=true; motion.stop_pending=false;
  }
  if (service_status!=HAL_OK) motion.fault_latched=true;
  return service_status;
}
HAL_StatusTypeDef ChassisMotion_PollHealth(uint32_t tick) { assert(tick==now); return health_status; }
static void receive(const uint8_t *bytes, size_t n)
{
  size_t i;
  for(i=0U;i<n;++i) {
    *rx_address=bytes[i]; huart5.RxState=HAL_UART_STATE_READY;
    Task1Board_RxComplete(&huart5);
  }
}
static const uint8_t qr[14]={0xA3,0xB3,1,3,1,3,0,0,0,0,0,0,8,0xC3};
static const uint8_t xy[14]={0xA3,0xB3,2,3,1,1,20,0,0xF6,0xFF,30,0,0x2E,0xC3};
static void setup(void)
{
  now=0U; rx_status=service_status=enable_status=health_status=tx_status=HAL_OK;
  ack_transmits=0U;
  (void)memset(&motion,0,sizeof(motion));
  submits=stops=services=aborts=0U; defer_stop=false;
  CHECK(Task1Board_Init()); Task1Board_Service();
  CHECK(stops==1U && motion.stop_confirmed);
  now=50U; receive(qr,sizeof(qr)); Task1Board_Service();
  CHECK(Task1Board_Status()->qr_valid && Task1Board_Status()->stop);
  CHECK(Task1Board_Start());
}

static void receive_xy(int16_t dx, int16_t dy)
{
  uint8_t frame[14];
  unsigned i;
  (void)memcpy(frame,xy,sizeof(frame));
  frame[6]=(uint8_t)dx; frame[7]=(uint8_t)((uint16_t)dx>>8);
  frame[8]=(uint8_t)dy; frame[9]=(uint8_t)((uint16_t)dy>>8);
  frame[12]=0U;
  for(i=2U;i<12U;++i) frame[12]=(uint8_t)(frame[12]+frame[i]);
  receive(frame,sizeof(frame));
}

static void exact_center_tests(void)
{
  static const int16_t errors[][2]={{5,-7},{1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1}};
  unsigned i,j;
  uint8_t pos;
  for(i=0U;i<sizeof(errors)/sizeof(errors[0]);++i) {
    float peak=0.0f;
    setup(); now=100U;
    receive_xy(errors[i][0],errors[i][1]); Task1Board_Service();
    CHECK(Task1Board_Status()->state==ALIGN_ALIGNING);
    CHECK(!Task1Board_Status()->stop && submits>0U);
    for(j=0U;j<4U;++j) if(fabsf(sent[j])>peak) peak=fabsf(sent[j]);
    CHECK(peak>=1.0f && peak<=12.0f);
    /* Exact zero stops immediately; only the camera's final result ends task. */
    now+=60U; receive_xy(0,0); Task1Board_Service();
    CHECK(Task1Board_Status()->stop && motion.stop_confirmed);
    CHECK(Task1Board_Status()->state==ALIGN_ALIGNING && !Task1Board_TakeResult(&pos));
    for(j=0U;j<4U;++j) {
      now+=60U; receive_xy(0,0); Task1Board_Service();
    }
    CHECK(Task1Board_Status()->state==ALIGN_ALIGNING);
    receive((const uint8_t *)"1111111111",10U); Task1Board_Service();
    CHECK(Task1Board_Status()->state==ALIGN_DONE && Task1Board_TakeResult(&pos) && pos==1U);
  }
}

static void qr_handshake_retry_tests(void)
{
  setup();
  CHECK(ack_transmits==1U && task1_qr_acks==1U);
  now+=500U; receive(qr,sizeof(qr)); Task1Board_PollRx();
  CHECK(ack_transmits==2U && task1_qr_acks==2U);
  Task1Board_Fault(ALIGN_ERROR_MOTOR);
  now+=500U; receive(qr,sizeof(qr)); Task1Board_PollRx();
  CHECK(ack_transmits==3U && Task1Board_Status()->state==ALIGN_FAULT);
  CHECK(Task1Board_Status()->error==ALIGN_ERROR_MOTOR);

  CHECK(Task1Board_Init()); ack_transmits=0U;
  Task1Board_Fault(ALIGN_ERROR_MOTOR);
  receive(qr,sizeof(qr)); Task1Board_PollRx();
  CHECK(ack_transmits==1U && task1_qr_ack_status==HAL_OK);
  CHECK(task1_link_qr[0]==3U && task1_link_qr[1]==1U && task1_link_qr[2]==3U);
  CHECK(Task1Board_Status()->state==ALIGN_FAULT && !Task1Board_Status()->qr_valid);
  CHECK(Task1Board_Status()->stop && !Task1Board_Start());
  receive(qr,sizeof(qr)); Task1Board_PollRx();
  CHECK(ack_transmits==1U); /* Bound duplicate ACKs to one per 100ms. */
  now+=100U; Task1Board_PollRx(); CHECK(ack_transmits==2U);

  CHECK(Task1Board_Init()); ack_transmits=0U;
  receive((const uint8_t *)"313\r\n",5U); Task1Board_PollRx();
  CHECK(ack_transmits==1U);
  now+=500U; receive((const uint8_t *)"313\r\n",5U); Task1Board_PollRx();
  CHECK(ack_transmits==2U && Task1Board_Status()->qr[0]==3U);

  setup(); now+=50U; receive_xy(20,-10); Task1Board_PollRx();
  now+=500U; receive(qr,sizeof(qr)); Task1Board_PollRx();
  CHECK(ack_transmits==1U); /* Camera has reached BALL: stop re-acknowledging. */
}

static void inject_rx_error(uint32_t error)
{
  /* HAL IRQ receives an errored byte, calls RxComplete, then ErrorCallback.
   * Rearming inside RxComplete must not erase the pending ORE/FE/NE bits. */
  *rx_address=0xA3U; huart5.ErrorCode=error;
  huart5.RxState=HAL_UART_STATE_READY;
  Task1Board_RxComplete(&huart5);
  CHECK(huart5.ErrorCode==error);
  Task1Board_RxError(&huart5);
}

static void uart_recovery_tests(void)
{
  unsigned before;
  setup(); CHECK(Task1Board_Init());
  receive(qr,sizeof(qr)); Task1Board_PollRx();
  now=100U; inject_rx_error(HAL_UART_ERROR_ORE); Task1Board_PollRx();
  CHECK(Task1Board_Status()->state==ALIGN_IDLE && Task1Board_Status()->qr_valid);
  CHECK(Task1Board_Status()->error==ALIGN_ERROR_NONE && task1_uart_errors==1U);
  CHECK(task1_uart_error_bits==HAL_UART_ERROR_ORE && task1_uart_rearm_errors==0U);
  now+=500U; receive(qr,sizeof(qr)); Task1Board_PollRx();
  CHECK(task1_qr_acks==2U && Task1Board_Start());

  now+=100U; receive_xy(20,-10); Task1Board_Service();
  CHECK(!Task1Board_Status()->stop); before=submits;
  now+=100U; inject_rx_error(HAL_UART_ERROR_FE); Task1Board_Service();
  CHECK(Task1Board_Status()->state==ALIGN_LOST_WAIT && motion.stop_confirmed);
  CHECK(!Task1Board_Status()->xy_valid && submits==before);
  now+=50U; Task1Board_Service(); CHECK(submits==before);
  now+=50U; receive_xy(20,-10); Task1Board_Service();
  CHECK(Task1Board_Status()->state==ALIGN_ALIGNING && submits>before);

  /* Three errors within one second still latch a real link fault. */
  setup(); now=100U; inject_rx_error(HAL_UART_ERROR_NE); Task1Board_PollRx();
  now+=100U; inject_rx_error(HAL_UART_ERROR_FE); Task1Board_PollRx();
  now+=100U; inject_rx_error(HAL_UART_ERROR_ORE); Task1Board_Service();
  CHECK(Task1Board_Status()->state==ALIGN_FAULT && motion.stop_confirmed);
  CHECK(Task1Board_Status()->error==ALIGN_ERROR_UART);
  CHECK(task1_uart_error_bits==(HAL_UART_ERROR_NE|HAL_UART_ERROR_FE|HAL_UART_ERROR_ORE));
  now+=100U; receive_xy(20,-10); Task1Board_Service();
  CHECK(Task1Board_Status()->state==ALIGN_FAULT && !Task1Board_Start());

  /* Isolated errors outside the burst window recover, including tick wrap. */
  setup(); now=0xFFFFFF00U;
  inject_rx_error(HAL_UART_ERROR_ORE); Task1Board_PollRx();
  now+=1100U; inject_rx_error(HAL_UART_ERROR_FE); Task1Board_PollRx();
  now+=1100U; inject_rx_error(HAL_UART_ERROR_NE); Task1Board_PollRx();
  CHECK(Task1Board_Status()->state!=ALIGN_FAULT);

  /* A receive gap cannot splice two partial ASCII result bursts together. */
  setup(); now=100U; receive_xy(20,-10); Task1Board_Service();
  receive((const uint8_t *)"11",2U); Task1Board_PollRx();
  inject_rx_error(HAL_UART_ERROR_NE); Task1Board_Service();
  now+=50U; receive((const uint8_t *)"1",1U); Task1Board_Service();
  CHECK(Task1Board_Status()->state!=ALIGN_DONE && !task1_result_ready);

  /* Error without RXNE leaves a transfer armed; HAL clears NE after callback. */
  setup(); huart5.ErrorCode=HAL_UART_ERROR_NE;
  huart5.RxState=HAL_UART_STATE_BUSY_RX;
  Task1Board_RxError(&huart5); huart5.ErrorCode=HAL_UART_ERROR_NONE;
  Task1Board_Service();
  CHECK(Task1Board_Status()->state==ALIGN_LOST_WAIT && task1_uart_rearm_errors==0U);
  now+=100U; receive_xy(20,-10); Task1Board_Service();
  CHECK(Task1Board_Status()->state==ALIGN_ALIGNING && !Task1Board_Status()->stop);

  setup(); now=100U; rx_status=HAL_ERROR;
  inject_rx_error(HAL_UART_ERROR_ORE); Task1Board_Service();
  CHECK(Task1Board_Status()->state==ALIGN_FAULT && motion.stop_confirmed);
  CHECK(task1_uart_rearm_errors>0U && (task1_uart_error_bits&TASK1_UART_DIAG_REARM)!=0U);
}

int main(void)
{
  uint8_t pos;
  unsigned old_submits, old_services, i;
  {
    VisionEvent event;
    uint8_t frame[14]={0xA3,0xB3,7,2,1,17,5,0,0,0,20,0,0,0xC3};
    setup();
    for(i=2U;i<12U;++i) frame[12]=(uint8_t)(frame[12]+frame[i]);
    receive(frame,14U); Task1Board_PollRx();
    CHECK(Task1Board_TakeSingleEvent(&event));
    CHECK(event.type==VISION_SINGLE_XY && event.position==2U && event.sequence==17U && event.want==1U);
    CHECK(!Task1Board_TakeSingleEvent(&event));
    CHECK(Task1Board_SendSingleCommand(0x72U,17U)==HAL_OK);
    CHECK(single_transmits!=0U && single_command[1]==0x72U && single_command[2]==17U);
  }
  uart_recovery_tests(); qr_handshake_retry_tests(); exact_center_tests();
  setup(); now=100U; receive(xy,sizeof(xy)); Task1Board_Service();
  CHECK(submits==1U && sent[0]>0.0f && sent[1]>=0.0f);
  now=110U; receive((const uint8_t *)"1111111111",10U);
  receive(xy,sizeof(xy)); Task1Board_Service();
  CHECK(Task1Board_Status()->state==ALIGN_DONE && motion.stop_confirmed);
  CHECK(Task1Board_TakeResult(&pos) && pos==1U);
  CHECK(!Task1Board_TakeResult(&pos));
  old_submits=submits; old_services=services;
  receive((const uint8_t *)"111",3U); Task1Board_Service();
  CHECK(submits==old_submits && services>old_services && !Task1Board_TakeResult(&pos));
  CHECK(!Task1Board_Start());
  /* Bare ASCII QR, optional CRLF, repeated QR, and exactly two-byte ACK. */
  tx_status=HAL_OK; now=0U; CHECK(Task1Board_Init()); ack_transmits=0U;
  receive((const uint8_t *)"31",2U); Task1Board_PollRx();
  CHECK(!Task1Board_Status()->qr_valid && ack_transmits==0U);
  now=5U; receive((const uint8_t *)"3",1U); Task1Board_PollRx();
  CHECK(!Task1Board_Status()->qr_valid && ack_transmits==0U);
  now=25U; Task1Board_PollRx();
  CHECK(Task1Board_Status()->qr_valid && Task1Board_Status()->qr[0]==3U);
  CHECK(task1_qr_acks==1U && ack_transmits==1U);
  receive(qr,sizeof(qr)); Task1Board_PollRx();
  CHECK(ack_transmits==1U);
  CHECK(Task1Board_Start());
  now=50U; receive(xy,sizeof(xy)); Task1Board_Service();
  now=60U; receive((const uint8_t *)"1111111111",10U); Task1Board_Service();
  CHECK(Task1Board_TakeResult(&pos) && pos==1U && ack_transmits==1U);

  now=0U; CHECK(Task1Board_Init()); ack_transmits=0U;
  receive((const uint8_t *)"111\r\n",5U); Task1Board_PollRx();
  CHECK(Task1Board_Status()->qr_valid && Task1Board_Status()->qr[2]==1U);
  CHECK(ack_transmits==1U && !Task1Board_TakeResult(&pos));
  CHECK(Task1Board_Init()); ack_transmits=0U;
  receive((const uint8_t *)"3134",4U); now=30U; Task1Board_PollRx();
  now=50U; Task1Board_PollRx();
  CHECK(!Task1Board_Status()->qr_valid && ack_transmits==0U);

  CHECK(Task1Board_Init()); ack_transmits=0U; tx_status=HAL_BUSY;
  receive(qr,sizeof(qr)); Task1Board_PollRx();
  CHECK(ack_transmits==1U && task1_qr_acks==0U);
  now+=99U; Task1Board_PollRx(); CHECK(ack_transmits==1U);
  tx_status=HAL_OK; now+=1U; Task1Board_PollRx();
  CHECK(ack_transmits==2U && task1_qr_acks==1U);
  CHECK(Task1Board_Init()); tx_status=HAL_ERROR;
  receive(qr,sizeof(qr)); Task1Board_PollRx();
  CHECK(Task1Board_Status()->state==ALIGN_FAULT && task1_qr_acks==0U);
  tx_status=HAL_OK;
  old_submits=submits; old_services=services;
  receive((const uint8_t *)"111",3U); Task1Board_Service();
  CHECK(submits==old_submits && services>old_services && !Task1Board_TakeResult(&pos));
  CHECK(!Task1Board_Start());

  setup(); now=100U; receive(xy,sizeof(xy)); Task1Board_Service();
  now=120U; receive((const uint8_t *)"777",3U); receive(xy,sizeof(xy));
  old_submits=submits; Task1Board_Service();
  CHECK(Task1Board_Status()->stop && submits==old_submits && motion.stop_confirmed);
  now=180U; receive(xy,sizeof(xy)); Task1Board_Service();
  CHECK(submits>old_submits);
  now=480U; old_submits=submits; Task1Board_Service();
  CHECK(Task1Board_Status()->state==ALIGN_LOST_WAIT && motion.stop_confirmed && submits==old_submits);

  setup(); now=100U; receive(xy,sizeof(xy)); Task1Board_Service();
  now=110U; defer_stop=true; receive((const uint8_t *)"222",3U); Task1Board_Service();
  CHECK(motion.stop_pending && !Task1Board_TakeResult(&pos));
  i=stops; Task1Board_Service(); CHECK(stops==i);
  defer_stop=false; Task1Board_Service(); CHECK(Task1Board_TakeResult(&pos) && pos==2U);

  setup(); now=100U; receive(xy,sizeof(xy)); Task1Board_Service();
  now=110U; receive((const uint8_t *)"333",3U); service_status=HAL_ERROR;
  Task1Board_Service(); CHECK(Task1Board_Status()->state==ALIGN_FAULT && !Task1Board_TakeResult(&pos));

  setup(); now=100U; receive(xy,sizeof(xy)); Task1Board_Service();
  for(i=0U;i<2200U;++i) receive((const uint8_t *)"7",1U);
  Task1Board_Service();
  CHECK(task1_queue_overflows>0U && Task1Board_Status()->state==ALIGN_FAULT && motion.stop_confirmed);
  CHECK(!Task1Board_Start());

  setup(); Task1Board_RxError(&huart2); Task1Board_Service();
  CHECK(task1_uart_errors==0U && Task1Board_Status()->state!=ALIGN_FAULT);
  Task1Board_RxError(&huart5); Task1Board_Service();
  CHECK(aborts==1U && Task1Board_Status()->state==ALIGN_FAULT && motion.stop_confirmed);

  setup(); rx_status=HAL_ERROR; receive(xy,1U); Task1Board_Service();
  CHECK(Task1Board_Status()->state==ALIGN_FAULT);

  setup(); now=100U; receive(xy,sizeof(xy)); health_status=HAL_ERROR;
  Task1Board_Service(); CHECK(Task1Board_Status()->state==ALIGN_FAULT && motion.stop_confirmed);

  setup(); now=100U; receive((const uint8_t *)"000",3U); Task1Board_Service();
  CHECK(Task1Board_Status()->state==ALIGN_NO_TARGET && Task1Board_TakeResult(&pos) && pos==0U);

  setup(); Task1Board_Stop(); old_submits=submits;
  now=100U; receive(xy,sizeof(xy)); Task1Board_Service();
  CHECK(Task1Board_Status()->state==ALIGN_STOPPED && submits==old_submits && motion.stop_confirmed);

  /* Route-only reception must never stop or service the chassis. */
  setup();
  CHECK(Task1Board_Init());
  motion.stop_confirmed=false;
  old_submits=submits; old_services=services; i=stops;
  now=100U; receive(qr,sizeof(qr)); receive(xy,sizeof(xy));
  receive((const uint8_t *)"111",3U); Task1Board_PollRx();
  CHECK(Task1Board_Status()->state==ALIGN_IDLE && Task1Board_Status()->qr_valid);
  CHECK(stops==i && services==old_services && submits==old_submits);
  CHECK(!Task1Board_TakeResult(&pos));
  printf("UART/motor bridge: PASS (%u checks)\n",checks); return 0;
}
