#include "task1_board.h"
#include "task1_config.h"
#include "usart.h"
#include "chassis_motion.h"
#include "robot_config.h"
#include <math.h>

/* Startup arm release/zero verification includes bounded blocking UART I/O.
 * 2047 entries cover over 3 s of the observed ~45 fps, 14-byte vision stream. */
#define RX_CAPACITY 2048U
#define RX_RECOVERABLE_ERRORS (HAL_UART_ERROR_PE | HAL_UART_ERROR_NE | \
                               HAL_UART_ERROR_FE | HAL_UART_ERROR_ORE)
#define RX_ERROR_BURST_MS 1000U
#define RX_ERROR_BURST_LIMIT 3U
typedef struct { uint32_t tick; uint8_t byte; } RxEntry;
static volatile RxEntry queue[RX_CAPACITY];
static volatile uint16_t head, tail;
static volatile bool uart_failed, overflow;
static volatile bool rx_gap;
static uint32_t rx_error_window_tick;
static uint8_t rx_error_burst;
static uint8_t rx_byte;
static VisionProtocol parser;
static VisionAlign align;
static VisionEvent single_event;
static bool single_pending;
static bool initialized, motors_enabled;
static bool fixed_task;
static bool qr_ack_pending;
static uint8_t qr_ack_attempts;
static uint32_t qr_ack_tick;
static bool qr_link_received, qr_ball_seen;
volatile uint32_t task1_rx_bytes, task1_uart_errors, task1_queue_overflows;
volatile uint32_t task1_uart_error_bits, task1_uart_rearm_errors;
volatile uint32_t task1_qr_acks;
volatile uint8_t task1_link_qr[3];
volatile HAL_StatusTypeDef task1_qr_ack_status;
volatile uint8_t task1_result_ready, task1_result_position;

static uint32_t lock(void)
{ uint32_t mask = __get_PRIMASK(); __disable_irq(); return mask; }
static void unlock(uint32_t mask) { __set_PRIMASK(mask); }

static void rearm_failed(void)
{
  uart_failed=true; ++task1_uart_errors; ++task1_uart_rearm_errors;
  task1_uart_error_bits |= TASK1_UART_DIAG_REARM;
}

void Task1Board_RxComplete(UART_HandleTypeDef *uart)
{
  uint16_t next;
  if (uart != &huart5) return;
  ++task1_rx_bytes;
  /* HAL invokes RxComplete before ErrorCallback for RXNE plus an error.
   * Receive_IT clears ErrorCode: do not erase ORE before HAL tests it, and
   * never enqueue the errored byte. ErrorCallback rearms after HAL cleanup. */
  if (uart->ErrorCode != HAL_UART_ERROR_NONE) return;
  next = (uint16_t)((head+1U) & (RX_CAPACITY-1U));
  if (next == tail) { overflow = true; ++task1_queue_overflows; }
  else {
    queue[head].tick = HAL_GetTick(); queue[head].byte = rx_byte;
    __DMB(); head = next;
  }
  if (HAL_UART_Receive_IT(&huart5, &rx_byte, 1U) != HAL_OK) {
    rearm_failed();
  }
}

void Task1Board_RxError(UART_HandleTypeDef *uart)
{
  uint32_t error, now;
  if (uart != &huart5) return;
  error=uart->ErrorCode; now=HAL_GetTick();
  ++task1_uart_errors;
  task1_uart_error_bits |= error!=HAL_UART_ERROR_NONE ? error : TASK1_UART_DIAG_UNKNOWN;
  rx_gap=true;
  if (error==HAL_UART_ERROR_NONE || (error & ~RX_RECOVERABLE_ERRORS)!=0U) {
    uart_failed=true; return;
  }
  if (rx_error_burst==0U || now-rx_error_window_tick>=RX_ERROR_BURST_MS) {
    rx_error_window_tick=now; rx_error_burst=0U;
  }
  if (rx_error_burst<RX_ERROR_BURST_LIMIT) ++rx_error_burst;
  if (rx_error_burst>=RX_ERROR_BURST_LIMIT) uart_failed=true;
  /* HAL has now finished its ORE cleanup. Rearm here, not after the main
   * loop's blocking motor/OLED work. No TX, waits or parsing in the ISR. */
  __HAL_UART_CLEAR_OREFLAG(&huart5);
  if (uart->RxState==HAL_UART_STATE_READY) {
    if (HAL_UART_Receive_IT(&huart5,&rx_byte,1U)!=HAL_OK) rearm_failed();
  } else if (uart->RxState!=HAL_UART_STATE_BUSY_RX) rearm_failed();
}

static bool pop(RxEntry *entry)
{
  uint32_t mask = lock();
  if (tail == head) { unlock(mask); return false; }
  entry->tick = queue[tail].tick; entry->byte = queue[tail].byte;
  tail = (uint16_t)((tail+1U) & (RX_CAPACITY-1U));
  unlock(mask); return true;
}

bool Task1Board_Init(void)
{
  head = tail = 0U; uart_failed = overflow = false;
  rx_gap=false; rx_error_burst=0U; rx_error_window_tick=0U;
  initialized = motors_enabled = false;
  fixed_task=false;
  task1_rx_bytes = task1_uart_errors = task1_queue_overflows = 0U;
  task1_uart_error_bits=task1_uart_rearm_errors=0U;
  task1_qr_acks=0U; qr_ack_pending=false; qr_ack_attempts=0U; qr_ack_tick=0U;
  qr_link_received=qr_ball_seen=false;
  task1_link_qr[0]=task1_link_qr[1]=task1_link_qr[2]=0U;
  task1_qr_ack_status=HAL_BUSY;
  task1_result_ready = 0U; task1_result_position = 0xFFU;
  single_pending=false;
  VisionProtocol_Init(&parser);
  VisionProtocol_EnableQrText(&parser,true);
  if (!VisionAlign_Init(&align, &TASK1_ALIGN_CONFIG) ||
      TASK1_ALIGN_CONFIG.max_wheel_rpm > ROBOT_MAX_WHEEL_RPM) {
    VisionAlign_Fault(&align, ALIGN_ERROR_CONFIG); return false;
  }
  /* Receive immediately, before display, manual preparation or PA0 start. */
  HAL_NVIC_SetPriority(UART5_IRQn, 1U, 0U);
  HAL_NVIC_EnableIRQ(UART5_IRQn);
  if (HAL_UART_Receive_IT(&huart5, &rx_byte, 1U) != HAL_OK) {
    VisionAlign_Fault(&align, ALIGN_ERROR_UART); return false;
  }
  initialized = true; return true;
}

bool Task1Board_SetAssumedQr(const uint8_t digits[3])
{
  uint8_t i;
  if(!initialized || align.state!=ALIGN_IDLE || digits==0) return false;
  for(i=0U;i<3U;++i) if(digits[i]<1U || digits[i]>3U) return false;
  for(i=0U;i<3U;++i) align.qr[i]=digits[i];
  align.qr_valid=true; fixed_task=true; qr_ack_pending=false;
  return true;
}

bool Task1Board_Start(void)
{
  /* Do not authorize movement if RX already failed before the key press. */
  if (!initialized || align.state != ALIGN_IDLE || uart_failed || overflow) return false;
  if (ChassisMotion_EnableAndVerify() != HAL_OK) {
    VisionAlign_Fault(&align, ALIGN_ERROR_MOTOR); return false;
  }
  motors_enabled = true;
  return VisionAlign_Start(&align, HAL_GetTick());
}

bool Task1Board_StartSingle(void)
{
  if(!initialized || align.state!=ALIGN_IDLE || !align.qr_valid || uart_failed || overflow)
    return false;
  if(ChassisMotion_EnableAndVerify()!=HAL_OK) {
    VisionAlign_Fault(&align,ALIGN_ERROR_MOTOR); return false;
  }
  single_pending=false; motors_enabled=true;
  return true;
}

bool Task1Board_TakeSingleEvent(VisionEvent *event)
{
  if(!single_pending || event==0) return false;
  *event=single_event; single_pending=false; return true;
}

HAL_StatusTypeDef Task1Board_SendSingleCommand(uint8_t command, uint8_t token)
{
  uint8_t frame[4]={0xA5U,command,token,0x5AU};
  if(!initialized || uart_failed || overflow) return HAL_ERROR;
  return HAL_UART_Transmit(&huart5,frame,4U,10U);
}

void Task1Board_Stop(void)
{ VisionAlign_Stop(&align); task1_result_ready=0U; }
void Task1Board_Fault(AlignError error)
{ VisionAlign_Fault(&align, error); task1_result_ready=0U; }
const VisionAlign *Task1Board_Status(void) { return &align; }

static void on_event(const VisionEvent *event)
{
  uint8_t i;
  bool same_qr=true;
  if(fixed_task && event->type==VISION_QR) return;
  if(event->type==VISION_MIDDLE_MARK || event->type==VISION_BIN_ALIGN || event->type==VISION_ANCHOR_Y || event->type==VISION_RETURN_Y || event->type==VISION_BIN_PIXEL || event->type==VISION_SINGLE_SEARCH_FORWARD || event->type==VISION_SINGLE_XY || event->type==VISION_SINGLE_READY ||
     event->type==VISION_SINGLE_COMMITTED) {
    single_event=*event; single_pending=true;
    if(qr_link_received) {
      qr_ball_seen=true; qr_ack_pending=false;
      VisionProtocol_EnableQrText(&parser,false);
    }
    return;
  }
  if(event->type==VISION_QR) {
    if(!qr_link_received) {
      for(i=0U;i<3U;++i) task1_link_qr[i]=event->qr[i];
      qr_link_received=true;
    }
    for(i=0U;i<3U;++i) if(task1_link_qr[i]!=event->qr[i]) same_qr=false;
    if(same_qr && !qr_ball_seen && !qr_ack_pending) {
      /* The camera repeats QR until it sees ok. Re-acknowledge the same code,
       * even if an earlier successful local TX was lost on the return wire. */
      qr_ack_pending=true; qr_ack_attempts=0U;
    }
  } else if(qr_link_received &&
            ((event->type==VISION_XY && event->want==task1_link_qr[0]) ||
             event->type==VISION_LOST)) {
    qr_ball_seen=true; qr_ack_pending=false;
    VisionProtocol_EnableQrText(&parser,false);
  }
  VisionAlign_OnEvent(&align,event);
}

static void reply_qr_ok(void)
{
  static uint8_t ack[2]={'o','k'};
  HAL_StatusTypeDef status;
  uint32_t now=HAL_GetTick();
  /* A QR acknowledgment confirms communication, never authorizes motion.
   * Keep control faults latched while allowing the startup handshake to work. */
  if(!initialized || !qr_ack_pending || qr_ball_seen || uart_failed ||
     align.state==ALIGN_STOPPED) return;
  if((qr_ack_attempts!=0U || task1_qr_acks!=0U) && now-qr_ack_tick<100U) return;
  qr_ack_tick=now;
  ++qr_ack_attempts;
  /* Foreground only, bounded two-byte TX; RX remains continuously armed. */
  status=HAL_UART_Transmit(&huart5,ack,2U,10U);
  task1_qr_ack_status=status;
  if(status==HAL_OK) { qr_ack_pending=false; ++task1_qr_acks; }
  else if(status!=HAL_BUSY || qr_ack_attempts>=3U) {
    qr_ack_pending=false; ++task1_uart_errors;
    task1_uart_error_bits |= TASK1_UART_DIAG_TX;
    Task1Board_Fault(ALIGN_ERROR_UART);
  }
}

void Task1Board_PollRx(void)
{
  RxEntry entry;
  VisionEvent event;
  uint16_t count = 0U;
  uint32_t mask;
  bool failed, full, gap;
  mask = lock();
  failed = uart_failed; full = overflow; gap=rx_gap;
  uart_failed = false; overflow = false; rx_gap=false;
  if (failed || full || gap) tail = head;
  unlock(mask);
  if (failed || full || gap) {
    single_pending=false;
    if (failed || full)
      VisionAlign_Fault(&align, full ? ALIGN_ERROR_OVERFLOW : ALIGN_ERROR_UART);
    else {
      /* An isolated damaged byte invalidates cached XY immediately. During
       * alignment stop, reset PID and require fresh XY; during the route the
       * vision controller is IDLE, so its validated QR/route are retained. */
      event.type=VISION_LOST; event.tick=HAL_GetTick();
      VisionAlign_OnEvent(&align,&event);
    }
    VisionProtocol_Init(&parser);
    VisionProtocol_EnableQrText(&parser,!qr_ball_seen);
    if (failed) {
      /* Recovery runs in the foreground. The task remains faulted until reset. */
      if (HAL_UART_AbortReceive(&huart5)!=HAL_OK) rearm_failed();
      __HAL_UART_CLEAR_OREFLAG(&huart5);
      if (HAL_UART_Receive_IT(&huart5, &rx_byte, 1U) != HAL_OK) rearm_failed();
    }
  }
  /* Bound per-pass work even under a continuous malformed input stream. */
  while (count < RX_CAPACITY && pop(&entry)) {
    if (VisionProtocol_Feed(&parser, entry.byte, entry.tick, &event))
      on_event(&event);
    ++count;
  }
  mask=lock(); full=head!=tail; unlock(mask);
  if(!full && VisionProtocol_Poll(&parser,HAL_GetTick(),&event)) on_event(&event);
  reply_qr_ok();
}

void Task1Board_Service(void)
{
  chassis_motion_status_t motion;
  HAL_StatusTypeDef result;
  float rpm[4];
  float peak = 0.0f, rpm_scale = 1.0f;
  bool rounded_stop = true;
  uint8_t i;
  Task1Board_PollRx();
  VisionAlign_Update(&align, HAL_GetTick());
  ChassisMotion_GetStatus(&motion);
  if (motion.fault_latched) VisionAlign_Fault(&align, ALIGN_ERROR_MOTOR);
  /* Without this, Kp=0.30 at 1px becomes 0 RPM at the motor boundary,
   * even though the camera is still waiting for exact-zero alignment.
   * Scale the entire vector, not individual wheels, to retain its direction.
   * Never promote an explicit stop, zero vector, stale data or fault. */
  for (i = 0U; i < 4U; ++i)
    if (fabsf(align.wheel_rpm[i]) > peak) peak = fabsf(align.wheel_rpm[i]);
  if (!align.stop && peak > 0.0f && peak < TASK1_ALIGN_MIN_PEAK_RPM)
    rpm_scale = fminf(TASK1_ALIGN_MIN_PEAK_RPM, align.config.max_wheel_rpm) / peak;
  for (i = 0U; i < 4U; ++i) {
    float magnitude = floorf(fabsf(align.wheel_rpm[i])*rpm_scale+0.5f);
    rpm[i] = align.wheel_rpm[i] < 0.0f ? -magnitude : magnitude;
    if (magnitude != 0.0f) rounded_stop = false;
  }
  if (align.stop || rounded_stop) {
    /* Do not reset a pending stop's retry timing on every foreground pass. */
    if (!motion.stop_pending && !motion.stop_confirmed) ChassisMotion_RequestStop();
  } else if (!motion.stop_pending) {
    result = ChassisMotion_SubmitWheelRpm(rpm[0], rpm[1], rpm[2], rpm[3]);
    if (result != HAL_OK && result != HAL_BUSY) {
      VisionAlign_Fault(&align, ALIGN_ERROR_MOTOR); ChassisMotion_RequestStop();
    }
  }
  /* Also run in terminal states: a stop request must actually be transmitted. */
  result = ChassisMotion_Service(HAL_GetTick());
  if (result != HAL_OK) VisionAlign_Fault(&align, ALIGN_ERROR_MOTOR);
  if (motors_enabled && VisionAlign_IsActive(&align)) {
    result = ChassisMotion_PollHealth(HAL_GetTick());
    if (result != HAL_OK && result != HAL_BUSY) {
      VisionAlign_Fault(&align, ALIGN_ERROR_MOTOR);
      ChassisMotion_RequestStop();
      (void)ChassisMotion_Service(HAL_GetTick());
    }
  }
  ChassisMotion_GetStatus(&motion);
  /* This confirms stop command transmission, not independent wheel velocity.
   * Never hand a failed stop to an arm task as successful alignment. */
  if (motion.stop_confirmed && !motion.fault_latched && !task1_result_ready &&
      (align.state == ALIGN_DONE || align.state == ALIGN_NO_TARGET)) {
    uint8_t position;
    if (VisionAlign_TakeResult(&align, &position)) {
      task1_result_position = position; task1_result_ready = 1U;
    }
  }
}

bool Task1Board_TakeResult(uint8_t *position)
{
  if (!task1_result_ready || position == 0) return false;
  *position = task1_result_position; task1_result_ready = 0U; return true;
}
