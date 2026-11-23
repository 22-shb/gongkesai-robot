#include "task1_single_ball.h"
#include "task1_board.h"
#include "task1_pick_place.h"
#include "task1_taught_path.h"
#include "chassis_motion.h"
#include "robot_config.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <limits.h>

static Task1SingleStatus status;
static VisionEvent observation;
static uint32_t started,phase_tick,last_rx,last_tx,hold_tick,errors_seen;
static bool have_observation,have_tx,result_pending;
static bool commit_sent;
static float sweep_wheel_rpm[4];
static uint32_t sweep_dispatch_tick;
static bool sweep_motion_active;
static float travel_limit_mm;
#define TASK1_VISION_START_TIMEOUT_MS 5000U
#if TASK1_TRACE_RETURN
static void start_anchor(uint32_t now);
static int64_t forward_return_origin[4];
#endif
#if TASK1_BIN_CLOSED_LOOP && TASK1_TRACE_RETURN
static int64_t bin_origin[4];
#endif
#if !TASK1_POST_PICK_BIN_VISION
static int32_t view_pose[3];
#endif


#if TASK1_BIN_CLOSED_LOOP
typedef struct {
  float integral_rpm,previous,derivative;
  bool initialized;
} BinAxisPid;
static BinAxisPid bin_x_pid,bin_y_pid;
static uint32_t bin_pid_tick;
static bool bin_pid_sample;
static float bin_limit(float value,float limit)
{ return value>limit?limit:(value< -limit?-limit:value); }
static void bin_pid_reset(void)
{
  (void)memset(&bin_x_pid,0,sizeof(bin_x_pid));
  (void)memset(&bin_y_pid,0,sizeof(bin_y_pid));
  bin_pid_sample=false;
  status.bin_forward_rpm=status.bin_right_rpm=0.0f;
}
static float bin_pid_axis(BinAxisPid *axis,int error,float dt)
{
  float e=(float)error,output;
  if(abs(error)<=TASK1_BIN_TOL_PX) {
    (void)memset(axis,0,sizeof(*axis));return 0.0f;
  }
  if(!axis->initialized || dt<=0.0f ||
     dt>0.001f*(float)TASK1_SINGLE_RX_TIMEOUT_MS || e*axis->previous<0.0f) {
    (void)memset(axis,0,sizeof(*axis));axis->initialized=true;
  } else {
    float alpha=dt/(TASK1_BIN_D_FILTER_S+dt);
    float trial,raw;
    axis->derivative+=alpha*((e-axis->previous)/dt-axis->derivative);
    trial=bin_limit(axis->integral_rpm+TASK1_BIN_KI*e*dt,TASK1_BIN_I_LIMIT_RPM);
    raw=TASK1_BIN_KP*e+trial+TASK1_BIN_KD*axis->derivative;
    /* Do not accumulate farther into saturation. Reset on sign changes,
     * target loss, stale data and entering the alignment tolerance. */
    if(!((raw>TASK1_BIN_MAX_RPM && e>0.0f) ||
         (raw< -TASK1_BIN_MAX_RPM && e<0.0f))) axis->integral_rpm=trial;
  }
  axis->previous=e;
  output=TASK1_BIN_KP*e+axis->integral_rpm+TASK1_BIN_KD*axis->derivative;
  /* D/I history cannot command away from the current error. Emm commands
   * are integer RPM; the bounded I term can lift a persistent 5px error
   * from the old fixed 1RPM command toward 2RPM. */
  if(e>0.0f && output<TASK1_BIN_MIN_RPM) output=TASK1_BIN_MIN_RPM;
  if(e<0.0f && output> -TASK1_BIN_MIN_RPM) output= -TASK1_BIN_MIN_RPM;
  return bin_limit(output,TASK1_BIN_MAX_RPM);
}
static void bin_pid_update(uint32_t tick)
{
  float dt=bin_pid_sample?(float)(tick-bin_pid_tick)*0.001f:0.0f;
  status.bin_forward_rpm=TASK1_BIN_FORWARD_SIGN*bin_pid_axis(&bin_x_pid,status.bin_x,dt);
  status.bin_right_rpm=TASK1_BIN_RIGHT_SIGN*bin_pid_axis(&bin_y_pid,status.bin_y,dt);
  bin_pid_tick=tick;bin_pid_sample=true;
}
#endif

static void stop_chassis(void)
{
  chassis_motion_status_t chassis;
  (void)memset(sweep_wheel_rpm,0,sizeof(sweep_wheel_rpm));
  sweep_motion_active=false;
  ChassisMotion_GetStatus(&chassis);
  if(!chassis.stop_pending && !chassis.stop_confirmed) ChassisMotion_RequestStop();
}
static void fault(AlignError error)
{
  if(status.phase!=SINGLE_FAULT) status.fault_from=status.phase;
  status.error=error; status.phase=SINGLE_FAULT;
#if TASK1_BIN_CLOSED_LOOP
  bin_pid_reset();
#endif
  status.search_forward=false;
  result_pending=false;
  Task1Board_Fault(error); Task1PickPlace_Stop();
  stop_chassis(); (void)ChassisMotion_Service(HAL_GetTick());
  /* Terminal hold: stop coordinate requests as well as chassis motion. */
  if(Task1Board_SendSingleCommand(0x70U,status.token)==HAL_OK) {
    status.last_sent_command=0x70U;status.last_tx_tick=HAL_GetTick();++status.tx_count;
  }
}
static bool command(uint8_t cmd,uint32_t now)
{
  HAL_StatusTypeDef result;
  /* Callers may have spent time reading wheel/arm feedback since their
   * loop timestamp. Throttle from the actual UART attempt, not that cache. */
  now=HAL_GetTick();
  if(have_tx && now-last_tx<100U) return true;
  result=Task1Board_SendSingleCommand(cmd,status.token);
  status.last_command=cmd; status.tx_status=(uint8_t)result;
  if(result!=HAL_OK && result!=HAL_BUSY) { fault(ALIGN_ERROR_UART); return false; }
  if(result==HAL_OK) {
    last_tx=HAL_GetTick(); have_tx=true; ++status.tx_count;
    status.last_tx_tick=last_tx;status.last_sent_command=cmd;
    if(cmd==TASK1_SWEEP_COMMIT_COMMAND) commit_sent=true;
  }
  return true;
}
static bool check_vision_link(uint32_t now,bool fresh)
{
  uint32_t timeout=TASK1_VISION_START_TIMEOUT_MS;
  uint32_t reference=phase_tick;
  if(fresh || travel_limit_mm<=0.0f) return true;
  if(status.rx_count!=0U && last_rx-phase_tick<0x80000000U) {
    timeout=TASK1_SINGLE_RX_TIMEOUT_MS;
    reference=last_rx;
  }
  if(now-reference<timeout) return true;
  fault(ALIGN_ERROR_UART);
  return false;
}
static void request(uint8_t slot,uint32_t now)
{
  ++status.token; status.requested_slot=slot; status.phase=SINGLE_LOOK;
  status.search_forward=false;
  status.color=0U; have_observation=false; have_tx=false; phase_tick=now;
  commit_sent=false;
  stop_chassis();
}
static bool aligned_xy(void)
{
  return abs(observation.dx)<=TASK1_SINGLE_X_TOL_PX &&
         abs(observation.dy)<=TASK1_SINGLE_Y_TOL_PX;
}
static bool service_motion_limited(float forward,float right,uint32_t now,float limit_rpm,bool ramp)
{
  chassis_motion_status_t chassis;
  HAL_StatusTypeDef result;
  float rpm[4];
  float peak=0.0f, scale=1.0f;
  uint8_t i;
  bool stopped=true, ramp_pending=false;
  ChassisMotion_GetStatus(&chassis);
  if(chassis.fault_latched) { fault(ALIGN_ERROR_MOTOR); return false; }
  if(travel_limit_mm>0.0f && forward>0.0f) {
    float travelled,left,remaining,mm_per_second_per_rpm,max_forward,applied_forward;
    if(!Task1Trace_Displacement(&travelled,&left)) { fault(ALIGN_ERROR_MOTOR); return false; }
    /* Budget for an older encoder sample and a dispatch interval before
     * braking, then leave room for the existing 3 RPM / 40 ms ramp. */
    mm_per_second_per_rpm=3.14159265f*ROBOT_WHEEL_DIAMETER_MM/(60.0f*ROBOT_GEAR_RATIO);
    applied_forward=0.25f*(sweep_wheel_rpm[0]+sweep_wheel_rpm[1]+
                          sweep_wheel_rpm[2]+sweep_wheel_rpm[3]);
    remaining=travel_limit_mm-travelled-0.5f*ROBOT_MOTION_DISTANCE_TOLERANCE_MM;
    remaining-=fmaxf(0.0f,applied_forward)*mm_per_second_per_rpm*0.001f*
               (TASK1_TRACE_FRESH_MS+TASK1_SINGLE_SWEEP_RAMP_INTERVAL_MS);
    if(remaining<=0.0f) forward=0.0f;
    else {
      max_forward=sqrtf(2.0f*remaining*
          TASK1_SINGLE_SWEEP_RAMP_STEP_RPM/
          (mm_per_second_per_rpm*0.001f*TASK1_SINGLE_SWEEP_RAMP_INTERVAL_MS));
      forward=fminf(forward,fmaxf(1.0f,max_forward));
    }
  }
  rpm[0]=rpm[3]=forward+right;
  rpm[1]=rpm[2]=forward-right;
  /* Wait for the previous ramp step to be sent before queuing the next one. */
  if(!ramp || (!chassis.motion_pending && !chassis.stop_pending &&
       (!sweep_motion_active || now-sweep_dispatch_tick>=TASK1_SINGLE_SWEEP_RAMP_INTERVAL_MS))) {
    for(i=0U;i<4U;++i) if(fabsf(rpm[i])>peak) peak=fabsf(rpm[i]);
    if(peak>limit_rpm) scale=limit_rpm/peak;
    for(i=0U;i<4U;++i) {
      float value=rpm[i]*scale;
      if(ramp) {
        float previous=sweep_wheel_rpm[i];
        float step=TASK1_SINGLE_SWEEP_RAMP_STEP_RPM;
        if(previous*value<0.0f) value=0.0f;
        if(value>previous+step) value=previous+step;
        if(value<previous-step) value=previous-step;
      }
      rpm[i]=value<0.0f ? -floorf(-value+0.5f) : floorf(value+0.5f);
      if(rpm[i]!=0.0f) stopped=false;
    }
    if(stopped) stop_chassis();
    else if(!chassis.stop_pending) {
      result=ChassisMotion_SubmitWheelRpm(rpm[0],rpm[1],rpm[2],rpm[3]);
      if(result!=HAL_OK && result!=HAL_BUSY) { fault(ALIGN_ERROR_MOTOR); return false; }
      if(ramp && result==HAL_OK) {
        (void)memcpy(sweep_wheel_rpm,rpm,sizeof(sweep_wheel_rpm));
        sweep_motion_active=true;
        sweep_dispatch_tick=now;
        ramp_pending=true;
      }
    }
  }
  ramp_pending|=ramp && chassis.motion_pending;
  result=ChassisMotion_Service(now);
  if(result!=HAL_OK) { fault(ALIGN_ERROR_MOTOR); return false; }
  if(ramp_pending) {
    ChassisMotion_GetStatus(&chassis);
    if(!chassis.motion_pending) sweep_dispatch_tick=HAL_GetTick();
  }
  result=ChassisMotion_PollHealth(HAL_GetTick());
  if(result!=HAL_OK && result!=HAL_BUSY) { fault(ALIGN_ERROR_MOTOR); return false; }
  return true;
}
static bool service_motion(float forward,float right,uint32_t now)
{
  return service_motion_limited(forward,right,now,TASK1_SINGLE_MAX_RPM,false);
}
static bool save_view_pose(void)
{
#if TASK1_POST_PICK_BIN_VISION
  return ArmAction1_VerifyHold();
#else
  const ArmAction1Status *arm=ArmAction1_GetStatus();
  uint8_t i;
  if(!ArmAction1_VerifyHold()) return false;
  for(i=0U;i<3U;++i) {
    int64_t delta=arm->target[i]-arm->base[i];
    int64_t scaled;
    if(delta>3909374676LL || delta< -3909374676LL) return false;
    scaled=delta*36000LL;
    scaled=(scaled+(scaled>=0?32768LL:-32768LL))/65536LL;
    if(scaled>INT32_MAX || scaled<INT32_MIN) return false;
    view_pose[i]=(int32_t)scaled;
  }
  return true;
#endif
}
void Task1Single_Init(void)
{
#if TASK1_TRACE_RETURN
  Task1Trace_Init();
#endif
  (void)memset(&status,0,sizeof(status));
  (void)memset(sweep_wheel_rpm,0,sizeof(sweep_wheel_rpm));
  sweep_motion_active=false;
  travel_limit_mm=0.0f;
  have_observation=have_tx=result_pending=false;
  commit_sent=false;
  status.picked_slot=0xFFU;
#if TASK1_BIN_CLOSED_LOOP
  bin_pid_reset();
#endif
}
void Task1Single_SetTravelLimit(float distance_mm) { travel_limit_mm=distance_mm; }
bool Task1Single_Start(uint32_t now)
{
  if(status.phase!=SINGLE_IDLE || !Task1Board_Status()->qr_valid || !save_view_pose() ||
     !Task1Board_StartSingle()) return false;
  status.target=Task1Board_Status()->qr[0]; status.current_slot=2U;
  started=hold_tick=now; errors_seen=task1_uart_errors;
  #if TASK1_TRACE_RETURN
  start_anchor(now);
  return status.phase!=SINGLE_FAULT;
  #else
  request(2U,now);
  /* Start the wire handshake in the handoff call itself, not one update later.
   * BUSY remains pending and is retried by Update; no observation means no RPM. */
  return command(TASK1_SWEEP_LOOK_COMMAND,now);
  #endif
}
void Task1Single_Stop(void)
{
#if TASK1_TRACE_RETURN
  Task1Trace_Stop();
#endif
  if(status.phase==SINGLE_FAULT || status.phase==SINGLE_STOPPED) return;
  status.phase=SINGLE_STOPPED; result_pending=false;
  status.search_forward=false;
  Task1PickPlace_Stop(); stop_chassis();
  (void)ChassisMotion_Service(HAL_GetTick());
}
const Task1SingleStatus *Task1Single_GetStatus(void) { return &status; }
bool Task1Single_TakeResult(uint8_t *slot)
{
  if(!result_pending || slot==0) return false;
  *slot=status.picked_slot; result_pending=false; return true;
}

#if TASK1_POST_PICK_BIN_VISION && !TASK1_COMPLETE_FLOW
static void start_bin_vision(uint32_t now)
{
  ++status.token;status.requested_slot=0U;status.phase=SINGLE_BIN_LOOK;
  status.bin_found=false;status.bin_score=status.bin_stable=0U;
  have_tx=false;have_observation=false;commit_sent=false;phase_tick=now;hold_tick=now;
  stop_chassis();
  (void)command(0x75U,now);
}
static void update_bin_vision(uint32_t now)
{
  VisionEvent event;const Task1PickStatus *pick;bool had=false;
  if(task1_uart_errors!=errors_seen) {
    errors_seen=task1_uart_errors;status.bin_found=false;status.bin_stable=0U;
    status.phase=SINGLE_BIN_LOOK;
  }
  /* UART feedback/health must still be checked while stationary and loaded. */
  if(!service_motion(0.0f,0.0f,HAL_GetTick())) return;
  Task1PickPlace_Update(HAL_GetTick());pick=Task1PickPlace_GetStatus();
  if(pick->state!=TASK1_PICK_WAIT_TRANSFER || pick->jaw_angle!=0U) {
    fault(ALIGN_ERROR_MOTOR);return;
  }
  while(Task1Board_TakeSingleEvent(&event)) {
    int dx,dy;
    if(event.type!=VISION_BIN_PIXEL || event.sequence!=status.token ||
       event.tick-phase_tick>=0x80000000U || HAL_GetTick()-event.tick>=TASK1_SINGLE_RX_TIMEOUT_MS) continue;
    had=true;last_rx=event.tick;status.last_rx_tick=event.tick;++status.rx_count;
    if(event.want==0U || event.position<60U) {
      status.bin_found=false;status.bin_stable=0U;status.bin_score=0U;status.phase=SINGLE_BIN_LOOK;
      continue;
    }
    dx=(int)event.dx-status.bin_x;dy=(int)event.dy-status.bin_y;
    if(!status.bin_found || dx*dx+dy*dy>144 ||
       (uint32_t)event.size*100U<(uint32_t)status.bin_size*75U ||
       (uint32_t)event.size*100U>(uint32_t)status.bin_size*125U) status.bin_stable=0U;
    status.bin_found=true;status.bin_x=event.dx;status.bin_y=event.dy;
    status.bin_size=event.size;status.bin_score=event.position;
    if(status.bin_stable<5U) ++status.bin_stable;
    status.phase=status.bin_stable>=5U?SINGLE_BIN_HOLD:SINGLE_BIN_LOOK;
  }
  now=HAL_GetTick();
  if(!had && now-last_rx>=TASK1_SINGLE_RX_TIMEOUT_MS) {
    status.bin_found=false;status.bin_stable=0U;status.bin_score=0U;status.phase=SINGLE_BIN_LOOK;
  }
  (void)command(0x75U,now); /* Detection only: no wheel or bin-pose target. */
}
#endif

#if TASK1_COMPLETE_FLOW
static void begin_transfer_phase(Task1SinglePhase phase,uint32_t now)
{
  status.phase=phase;phase_tick=now;have_tx=false;have_observation=false;
  status.search_forward=false;
#if TASK1_BIN_CLOSED_LOOP
  bin_pid_reset();
#endif
}
static void start_return_y(uint32_t now)
{
  ++status.token;status.requested_slot=2U;status.return_stable=0U;
  begin_transfer_phase(SINGLE_RETURN_Y,now);
#if TASK1_TRACE_RETURN
  (void)memcpy(forward_return_origin,Task1Trace_GetStatus()->current,sizeof(forward_return_origin));
#endif
  stop_chassis();(void)command(TASK1_RETURN_COMMAND,now);
}
static bool transfer_phase(void)
{
  return status.phase==SINGLE_RETURN_Y || status.phase==SINGLE_FACE_BIN ||
    status.phase==SINGLE_BIN_LOOK || status.phase==SINGLE_BIN_HOLD ||
    status.phase==SINGLE_BIN_RELEASE || status.phase==SINGLE_BIN_RETRACT;
}
static bool stopped_confirmed(void)
{
  chassis_motion_status_t chassis;
  ChassisMotion_GetStatus(&chassis);
  return chassis.stop_confirmed && !chassis.stop_pending && !chassis.motion_pending;
}
static void update_transfer(uint32_t now)
{
  const Task1PickStatus *pick;
  VisionEvent event;
  bool new_sample=false;
  uint32_t limit=status.phase==SINGLE_RETURN_Y?TASK1_RETURN_TIMEOUT_MS:
    ((status.phase==SINGLE_BIN_LOOK || status.phase==SINGLE_BIN_HOLD)?
      TASK1_BIN_OBSERVE_TIMEOUT_MS:TASK1_TRANSFER_ARM_TIMEOUT_MS);
  if(now-started>=TASK1_COMPLETE_TIMEOUT_MS || now-phase_tick>=limit) {
    fault(ALIGN_ERROR_TIMEOUT);return;
  }
  if(task1_uart_errors!=errors_seen) {
    errors_seen=task1_uart_errors;have_observation=false;
    status.return_stable=status.bin_stable=0U;status.bin_found=false;stop_chassis();
#if TASK1_BIN_CLOSED_LOOP
    bin_pid_reset();
#endif
  }
  /* Renew BIN75 before potentially blocking arm/wheel readbacks, not
   * only after them. The same token is retained throughout the bin phase. */
  if((status.phase==SINGLE_BIN_LOOK || status.phase==SINGLE_BIN_HOLD) &&
     !command(0x75U,HAL_GetTick())) return;
  /* Loaded arm progression/release is allowed only behind a healthy stop
   * barrier. Check wheels before PickPlace_Update can launch a next leg. */
  if(status.phase!=SINGLE_RETURN_Y
#if TASK1_BIN_CLOSED_LOOP
     && status.phase!=SINGLE_BIN_LOOK && status.phase!=SINGLE_BIN_HOLD
#endif
     ) {
    if(!service_motion(0.0f,0.0f,HAL_GetTick()) || !stopped_confirmed()) return;
  }
  Task1PickPlace_Update(HAL_GetTick());pick=Task1PickPlace_GetStatus();
  if(pick->state==TASK1_PICK_FAULT || pick->state==TASK1_PICK_STOPPED) {
    fault(ALIGN_ERROR_MOTOR);return;
  }
  if(status.phase==SINGLE_RETURN_Y) {
    float forward=0.0f;
    bool fresh;
    if(pick->state!=TASK1_PICK_WAIT_TRANSFER || pick->jaw_angle!=0U) {
      fault(ALIGN_ERROR_MOTOR);return;
    }
    while(Task1Board_TakeSingleEvent(&event)) {
      if(event.type!=VISION_RETURN_Y || event.sequence!=status.token ||
         event.tick-phase_tick>=0x80000000U || HAL_GetTick()-event.tick>=TASK1_SINGLE_RX_TIMEOUT_MS)
        continue;
      if(have_observation && event.tick==last_rx) continue;
      if(have_observation && event.tick-last_rx>=TASK1_SINGLE_RX_TIMEOUT_MS) status.return_stable=0U;
      observation=event;last_rx=event.tick;status.last_rx_tick=event.tick;have_observation=true;new_sample=true;
      status.dx=event.dx;status.dy=event.dy;++status.rx_count;
      if(event.want!=1U || abs(event.dx)>TASK1_SINGLE_X_TOL_PX) status.return_stable=0U;
      else if(status.return_stable<TASK1_RETURN_STABLE_FRAMES) ++status.return_stable;
    }
    now=HAL_GetTick();
    fresh=have_observation && now-last_rx<TASK1_SINGLE_RX_TIMEOUT_MS;
    if(!check_vision_link(now,fresh)) return;
    if(!fresh) {
      status.return_stable=0U;have_observation=false;
    } else if(observation.want==2U) {
#if TASK1_TRACE_RETURN
      if(status.picked_slot==1U) {
        unsigned i;
        const Task1TraceStatus *trace=Task1Trace_GetStatus();
        if(now-trace->tick>=TASK1_TRACE_FRESH_MS){fault(ALIGN_ERROR_TIMEOUT);return;}
        for(i=0U;i<4U;++i){
          if(llabs(trace->current[i]-forward_return_origin[i])>=TASK1_TRACE_MAX_TRAVEL_UNITS) {
            fault(ALIGN_ERROR_TIMEOUT);return;
          }
        }
        forward=TASK1_RETURN_MAX_RPM;
      }
#endif
    } else if(observation.want==1U && abs(observation.dx)>TASK1_SINGLE_X_TOL_PX) {
      forward=TASK1_SINGLE_FORWARD_SIGN*TASK1_RETURN_KP*(float)observation.dx;
      if(fabsf(forward)<1.0f) forward=forward<0.0f?-1.0f:1.0f;
    }
    if(!command(TASK1_RETURN_COMMAND,now) ||
       !service_motion_limited(forward,0.0f,HAL_GetTick(),TASK1_RETURN_MAX_RPM,fresh)) return;
    /* Vertical-line alignment only: DX drives, DY is display-only. */
    if(!new_sample || status.return_stable<TASK1_RETURN_STABLE_FRAMES ||
       HAL_GetTick()-last_rx>=TASK1_SINGLE_RX_TIMEOUT_MS || !stopped_confirmed()) return;
#if TASK1_TRACE_RETURN
    if(!Task1Trace_Stable()) return;
#endif
    /* Stop camera reports before moving the loaded arm; no new arm motion on BUSY. */
    have_tx=false;
    if(!command(0x70U,HAL_GetTick()) || status.tx_status!=HAL_OK) return;
    if(!Task1PickPlace_FaceBin()) { fault(ALIGN_ERROR_MOTOR);return; }
    begin_transfer_phase(SINGLE_FACE_BIN,HAL_GetTick());return;
  }
  if(pick->jaw_angle!=0U && status.phase!=SINGLE_BIN_RELEASE && status.phase!=SINGLE_BIN_RETRACT) {
    fault(ALIGN_ERROR_MOTOR);return;
  }
  if(status.phase==SINGLE_FACE_BIN) {
    if(!command(0x70U,HAL_GetTick())) return;
    if(pick->state==TASK1_PICK_WAIT_BIN_VISION && stopped_confirmed()) {
#if TASK1_FIXED_DROP
      if(!Task1PickPlace_StartFixedDrop()){fault(ALIGN_ERROR_MOTOR);return;}
      begin_transfer_phase(SINGLE_BIN_RELEASE,HAL_GetTick());
#else
      ++status.token;status.requested_slot=0U;status.bin_found=false;
      status.bin_stable=status.bin_score=0U;
      begin_transfer_phase(SINGLE_BIN_LOOK,HAL_GetTick());
      status.bin_received=false;
#if TASK1_BIN_CLOSED_LOOP && TASK1_TRACE_RETURN
      (void)memcpy(bin_origin,Task1Trace_GetStatus()->current,sizeof(bin_origin));
#endif
      (void)command(0x75U,HAL_GetTick());
#endif
    }
    return;
  }
  if(status.phase==SINGLE_BIN_LOOK || status.phase==SINGLE_BIN_HOLD) {
    if(pick->state!=TASK1_PICK_WAIT_BIN_VISION) { fault(ALIGN_ERROR_MOTOR);return; }
    while(Task1Board_TakeSingleEvent(&event)) {
#if !TASK1_BIN_CLOSED_LOOP
      int dx,dy;
#endif
      if(event.type!=
#if TASK1_BIN_CLOSED_LOOP
         VISION_BIN_ALIGN
#else
         VISION_BIN_PIXEL
#endif
         || event.sequence!=status.token ||
         event.tick-phase_tick>=0x80000000U || HAL_GetTick()-event.tick>=TASK1_SINGLE_RX_TIMEOUT_MS)
        continue;
      if(have_observation && event.tick==last_rx) continue;
      if(have_observation && event.tick-last_rx>=TASK1_SINGLE_RX_TIMEOUT_MS) {
        status.bin_found=false;status.bin_stable=0U;
#if TASK1_BIN_CLOSED_LOOP
        bin_pid_reset();
#endif
      }
      last_rx=event.tick;status.last_rx_tick=event.tick;have_observation=true;new_sample=true;++status.rx_count;
      status.bin_received=true;
      if(event.want==0U || event.position<TASK1_BIN_MIN_SCORE) {
        status.bin_found=false;status.bin_stable=0U;status.bin_score=0U;
#if TASK1_BIN_CLOSED_LOOP
        bin_pid_reset();
#endif
        continue;
      }
#if TASK1_BIN_CLOSED_LOOP
      /* R4.9: SIZE is diagnostic only. A valid fresh bucket in the strict
       * <3px X/Y deadzone is sufficient once chassis stop is confirmed. */
      if(abs(event.dx)>TASK1_BIN_TOL_PX || abs(event.dy)>TASK1_BIN_TOL_PX)
        status.bin_stable=0U;
#else
      dx=(int)event.dx-status.bin_x;dy=(int)event.dy-status.bin_y;
      if(!status.bin_found || dx*dx+dy*dy>144 ||
         (uint32_t)event.size*100U<(uint32_t)status.bin_size*75U ||
         (uint32_t)event.size*100U>(uint32_t)status.bin_size*125U) status.bin_stable=0U;
#endif
      status.bin_found=true;status.bin_x=event.dx;status.bin_y=event.dy;
      status.bin_size=event.size;status.bin_score=event.position;
      if(status.bin_stable<TASK1_BIN_STABLE_FRAMES
#if TASK1_BIN_CLOSED_LOOP
         && abs(event.dx)<=TASK1_BIN_TOL_PX && abs(event.dy)<=TASK1_BIN_TOL_PX
#endif
         ) ++status.bin_stable;
    }
    if(!have_observation || HAL_GetTick()-last_rx>=TASK1_SINGLE_RX_TIMEOUT_MS) {
      have_observation=false;status.bin_found=false;status.bin_stable=0U;
    }
    if(!command(0x75U,HAL_GetTick())) return;
#if TASK1_BIN_CLOSED_LOOP
    {
      float forward=0.0f,right=0.0f;
#if TASK1_TRACE_RETURN
      unsigned wheel;
      const Task1TraceStatus *trace=Task1Trace_GetStatus();
      for(wheel=0U;wheel<4U;++wheel) {
        float delta=(float)((double)trace->current[wheel]-(double)bin_origin[wheel]);
        float distance=fabsf(delta)*(3.14159265359f*ROBOT_WHEEL_DIAMETER_MM/(65536.0f*ROBOT_GEAR_RATIO));
        if(distance>=TASK1_BIN_MAX_WHEEL_MM) {fault(ALIGN_ERROR_TIMEOUT);return;}
      }
#endif
      if(have_observation && status.bin_found && HAL_GetTick()-last_rx<TASK1_SINGLE_RX_TIMEOUT_MS) {
        /* Integrate once per new camera report, never once per MCU loop. */
        if(new_sample) bin_pid_update(last_rx);
        forward=status.bin_forward_rpm;right=status.bin_right_rpm;
      } else bin_pid_reset();
      if(!service_motion(forward,right,HAL_GetTick())) return;
    }
#endif
    if(!new_sample || !status.bin_found || status.bin_stable<TASK1_BIN_STABLE_FRAMES ||
       HAL_GetTick()-last_rx>=TASK1_SINGLE_RX_TIMEOUT_MS || !stopped_confirmed()) return;
    have_tx=false;
    if(!command(0x70U,HAL_GetTick()) || status.tx_status!=HAL_OK) return;
    if(!Task1PickPlace_ReleaseAtBin()) { fault(ALIGN_ERROR_MOTOR);return; }
    begin_transfer_phase(SINGLE_BIN_RELEASE,HAL_GetTick());return;
  }
  if(!command(0x70U,HAL_GetTick())) return;
  if(status.phase==SINGLE_BIN_RELEASE && pick->state==TASK1_PICK_DONE) {
    status.carrying=false;
    if(!stopped_confirmed()) return;
    if(!Task1PickPlace_ReturnFromBin()) { fault(ALIGN_ERROR_MOTOR);return; }
    begin_transfer_phase(SINGLE_BIN_RETRACT,HAL_GetTick());
  } else if(status.phase==SINGLE_BIN_RETRACT && pick->state==TASK1_PICK_DONE) {
    status.phase=SINGLE_DONE;
  }
}
#endif

#if TASK1_TRACE_RETURN
static void start_anchor(uint32_t now)
{
  ++status.token;status.requested_slot=2U;status.return_stable=0U;
  begin_transfer_phase(SINGLE_ANCHOR_Y,now);stop_chassis();
}
#if !R41_BALL_ONLY
static void start_trace_back(uint32_t now)
{
  if(!Task1Trace_BeginReplay()){fault(ALIGN_ERROR_MOTOR);return;}
  ++status.token;begin_transfer_phase(SINGLE_TRACE_BACK,now);
  stop_chassis();(void)command(TASK1_RETURN_COMMAND,now);
}
#endif
static void update_trace_phases(uint32_t now)
{
  VisionEvent event;const Task1PickStatus *pick;
  float rpm[4]={0.0f,0.0f,0.0f,0.0f};
  bool fresh;
  if(now-started>=TASK1_COMPLETE_TIMEOUT_MS || now-phase_tick>=60000U){fault(ALIGN_ERROR_TIMEOUT);return;}
  if(task1_uart_errors!=errors_seen){
    errors_seen=task1_uart_errors;have_observation=false;status.return_stable=0U;stop_chassis();
  }
  if(status.phase==SINGLE_ANCHOR_Y){
    const ArmAction1Status *arm=ArmAction1_GetStatus();
    if(arm->state!=ARM_ACTION_DONE || !arm->zero_valid){fault(ALIGN_ERROR_MOTOR);return;}
    if(now-hold_tick>=100U){if(!ArmAction1_VerifyHold()){fault(ALIGN_ERROR_MOTOR);return;}hold_tick=HAL_GetTick();}
    while(Task1Board_TakeSingleEvent(&event)){
      if(event.type==VISION_SINGLE_XY && event.want==0U && event.position==2U &&
         event.sequence==status.token && event.tick-phase_tick<0x80000000U &&
         HAL_GetTick()-event.tick<TASK1_SINGLE_RX_TIMEOUT_MS) {
        have_observation=true;
        last_rx=event.tick;
      }
    }
    /* Establish the encoder start with the car stopped. A ball need not
     * be visible yet, since the camera assigns positions during the sweep. */
    if(!command(TASK1_SWEEP_START_COMMAND,HAL_GetTick()) ||
       !service_motion(0.0f,0.0f,HAL_GetTick()))return;
    if(!check_vision_link(HAL_GetTick(),have_observation &&
                         HAL_GetTick()-last_rx<TASK1_SINGLE_RX_TIMEOUT_MS)) return;
    if(have_observation && HAL_GetTick()-last_rx<TASK1_SINGLE_RX_TIMEOUT_MS &&
       stopped_confirmed() && Task1Trace_Stable()){
      if(!Task1Trace_SetVerifiedAnchor()){fault(ALIGN_ERROR_CONFIG);return;}
      request(2U,HAL_GetTick());
      (void)command(TASK1_SWEEP_LOOK_COMMAND,HAL_GetTick());
    }
    return;
  }
  /* The camera can report the middle during encoder-guided reacquisition.
   * Do not return all the way to the initial pose if it is already visible. */
  if(!command(TASK1_RETURN_COMMAND,HAL_GetTick()))return;
  Task1PickPlace_Update(HAL_GetTick());pick=Task1PickPlace_GetStatus();
  if(pick->state!=TASK1_PICK_WAIT_TRANSFER || pick->jaw_angle!=0U){fault(ALIGN_ERROR_MOTOR);return;}
  while(Task1Board_TakeSingleEvent(&event)){
    if(event.type!=VISION_RETURN_Y || event.sequence!=status.token ||
       event.tick-phase_tick>=0x80000000U || HAL_GetTick()-event.tick>=TASK1_SINGLE_RX_TIMEOUT_MS)continue;
    if(have_observation && event.tick==last_rx)continue;
    last_rx=event.tick;status.last_rx_tick=event.tick;have_observation=true;
    status.dx=event.dx;status.dy=event.dy;++status.rx_count;
    observation=event;
  }
  now=HAL_GetTick();
  fresh=have_observation && now-last_rx<TASK1_SINGLE_RX_TIMEOUT_MS;
  if(!check_vision_link(now,fresh)) return;
  if(fresh && observation.want==1U){
    /* Keep the current wheel ramp and return token through the visual handoff. */
    Task1Trace_Stop();
    status.phase=SINGLE_RETURN_Y;
    status.return_stable=0U;
    phase_tick=now;
    return;
  }
  if(fresh && observation.want==2U && !Task1Trace_ReplayRpm(rpm)){
    fault(ALIGN_ERROR_MOTOR);return;
  }
  /* Replay returns the same signed speed for all four wheels. */
  if(!service_motion_limited(rpm[0],0.0f,HAL_GetTick(),TASK1_RETURN_MAX_RPM,fresh)) return;
  if(Task1Trace_GetStatus()->state==TRACE_AT_ANCHOR && stopped_confirmed() && Task1Trace_Stable())
    start_return_y(HAL_GetTick()); /* One post-grab return; verify fresh middle on the line. */
}

#endif

void Task1Single_Update(uint32_t now)
{
  VisionEvent event;
  chassis_motion_status_t chassis;
  const ArmAction1Status *arm;
  const Task1PickStatus *pick;
  float rpm=0.0f, right=0.0f;
  bool new_observation=false;
  status.search_forward=false;
  Task1Board_PollRx();
  if(status.phase==SINGLE_IDLE) return;
  if(status.phase==SINGLE_DONE || status.phase==SINGLE_NO_TARGET ||
     status.phase==SINGLE_STOPPED || status.phase==SINGLE_FAULT) {
    stop_chassis(); (void)ChassisMotion_Service(HAL_GetTick());
    if(status.phase==SINGLE_DONE) {
      Task1PickPlace_Update(HAL_GetTick());
      if(Task1PickPlace_GetStatus()->state==TASK1_PICK_FAULT) fault(ALIGN_ERROR_MOTOR);
    }
    return;
  }
  if(Task1Board_Status()->state==ALIGN_FAULT) {
    fault(Task1Board_Status()->error); return;
  }
#if TASK1_COMPLETE_FLOW
  if(travel_limit_mm>0.0f &&
     (status.phase==SINGLE_FACE_BIN || status.phase==SINGLE_BIN_RELEASE ||
      status.phase==SINGLE_BIN_RETRACT)) {
    /* Parked arm work uses the stop and driver-health gates in update_transfer.
     * Refresh encoder displacement before handing the chassis back to the map. */
    update_transfer(HAL_GetTick());
    return;
  }
#endif
#if TASK1_TRACE_RETURN
  now=HAL_GetTick();
  if(!Task1Trace_Poll(now)){fault(ALIGN_ERROR_MOTOR);return;}
  now=HAL_GetTick();
  if(travel_limit_mm>0.0f && Task1Trace_GetStatus()->state!=TRACE_EMPTY) {
    float travelled,left;
    if(!Task1Trace_Displacement(&travelled,&left)) { fault(ALIGN_ERROR_MOTOR); return; }
    if(travelled>travel_limit_mm+ROBOT_MOTION_DISTANCE_TOLERANCE_MM ||
       travelled< -ROBOT_MOTION_DISTANCE_TOLERANCE_MM) {
      fault(ALIGN_ERROR_TIMEOUT); return;
    }
  }
  if((status.phase==SINGLE_LOOK || status.phase==SINGLE_COMMIT) && Task1Trace_GetStatus()->state==TRACE_RECORD)
    if(!Task1Trace_Record()){fault(ALIGN_ERROR_MOTOR);return;}
  if(status.phase==SINGLE_ANCHOR_Y || status.phase==SINGLE_TRACE_BACK){update_trace_phases(now);return;}
#endif
#if TASK1_COMPLETE_FLOW
  if(transfer_phase()) { update_transfer(now);return; }
#elif TASK1_POST_PICK_BIN_VISION
  if(status.phase==SINGLE_BIN_LOOK || status.phase==SINGLE_BIN_HOLD) {
    update_bin_vision(now);return;
  }
#endif
  if(now-started>=TASK1_SINGLE_TASK_TIMEOUT_MS || now-phase_tick>=
     ((status.phase==SINGLE_PICK || status.phase==SINGLE_BIN)?
       TASK1_SINGLE_ARM_PHASE_TIMEOUT_MS:TASK1_SINGLE_PHASE_TIMEOUT_MS)) {
    fault(ALIGN_ERROR_TIMEOUT); return;
  }
  if(task1_uart_errors!=errors_seen) {
    errors_seen=task1_uart_errors; have_observation=false;
    stop_chassis();
  }
  while(Task1Board_TakeSingleEvent(&event)) {
    if(event.type!=VISION_SINGLE_XY && event.type!=VISION_SINGLE_READY &&
#if TASK1_VISIBLE_TARGET_SEARCH
       event.type!=VISION_SINGLE_SEARCH_FORWARD &&
#endif
       event.type!=VISION_SINGLE_COMMITTED) continue;
    if(event.sequence==status.token &&
       event.tick-phase_tick<0x80000000U && now-event.tick<TASK1_SINGLE_RX_TIMEOUT_MS) {
      if((status.phase==SINGLE_COMMIT && event.want!=0U && event.position!=status.target_position) ||
         (event.type==VISION_SINGLE_COMMITTED && !commit_sent)) {
        have_observation=false;continue;
      }
#if TASK1_VISIBLE_TARGET_SEARCH
      /* An old slot-scanning camera cannot steer to or commit a wrong color. */
      if(event.want!=0U && event.want!=status.target) {
        have_observation=false;continue;
      }
#endif
      observation=event; last_rx=event.tick;status.last_rx_tick=event.tick; have_observation=true; new_observation=true;
      status.dx=event.dx; status.dy=event.dy; status.color=event.want;
      ++status.rx_count;
    }
  }
  if(status.phase==SINGLE_LOOK || status.phase==SINGLE_COMMIT) {
    float motion_limit=TASK1_SINGLE_BALL_TRACK_RPM;
    bool fresh=have_observation && now-last_rx<TASK1_SINGLE_RX_TIMEOUT_MS;
    ArmAction1_Update(now); arm=ArmAction1_GetStatus();
    if(!arm->zero_valid || arm->state!=ARM_ACTION_DONE) { fault(ALIGN_ERROR_MOTOR); return; }
    if(now-hold_tick>=ARM_ACTION1_POLL_MS) {
      if(!ArmAction1_VerifyHold()) { fault(ALIGN_ERROR_MOTOR); return; }
      hold_tick=HAL_GetTick();
    }
    /* Arm feedback uses bounded UART transactions; recheck RX age after it,
     * before any wheel command or stop/commit decision. */
    now=HAL_GetTick();
    fresh=have_observation && now-last_rx<TASK1_SINGLE_RX_TIMEOUT_MS;
    if(!check_vision_link(now,fresh)) return;
    if(status.phase==SINGLE_LOOK) {
      if(!command(TASK1_SWEEP_LOOK_COMMAND,now)) return;
      if(fresh && (observation.type==VISION_SINGLE_READY ||
                   (observation.type==VISION_SINGLE_COMMITTED && commit_sent)) && observation.want!=0U &&
         aligned_xy()) {
#if TASK1_TRACE_RETURN
        if(Task1Trace_GetStatus()->state!=TRACE_RECORD){
          fault(ALIGN_ERROR_CONFIG);return;
        }
#endif
        status.target_position=observation.position;
        status.phase=SINGLE_COMMIT; have_tx=false;
      }
#if TASK1_VISIBLE_TARGET_SEARCH
      else if(fresh && observation.type==VISION_SINGLE_SEARCH_FORWARD &&
              observation.want==status.target) {
        /* Vehicle forward: all signed wheel RPM inputs are positive.
         * Do not apply image-axis signs or the lateral wheel pattern. */
        if(observation.dx==VISION_SWEEP_FAST) motion_limit=TASK1_SINGLE_SWEEP_FAST_RPM;
        rpm=motion_limit;status.search_forward=true;
      }
#endif
      else if(fresh && (observation.type==VISION_SINGLE_XY || observation.type==VISION_SINGLE_READY)) {
        if(observation.want!=0U) {
          if(abs(observation.dx)>TASK1_SINGLE_X_TOL_PX) {
            rpm=TASK1_SINGLE_FORWARD_SIGN*TASK1_SINGLE_KP*(float)observation.dx;
            if(fabsf(rpm)<1.0f) rpm=rpm<0.0f?-1.0f:1.0f;
            if(fabsf(rpm)>motion_limit) rpm=rpm<0.0f?-motion_limit:motion_limit;
          }
          if(abs(observation.dy)>TASK1_SINGLE_Y_TOL_PX) {
            right=TASK1_SINGLE_RIGHT_SIGN*TASK1_SINGLE_KP_Y*(float)observation.dy;
            if(fabsf(right)<1.0f) right=right<0.0f?-1.0f:1.0f;
            if(fabsf(right)>motion_limit) right=right<0.0f?-motion_limit:motion_limit;
          }
        }
#if !TASK1_VISIBLE_TARGET_SEARCH
        else if(status.requested_slot!=status.current_slot) {
          rpm=(status.requested_slot>status.current_slot ? 1.0f:-1.0f)*
            TASK1_SINGLE_FORWARD_SIGN*TASK1_SINGLE_SEARCH_RPM;
        }
#endif
      }
    }
    if(!service_motion_limited(rpm,right,HAL_GetTick(),motion_limit,fresh)) return;
#if TASK1_TRACE_RETURN
    if(travel_limit_mm>0.0f && status.phase==SINGLE_LOOK && status.search_forward &&
       HAL_GetTick()-last_rx<TASK1_SINGLE_RX_TIMEOUT_MS &&
       stopped_confirmed() && Task1Trace_Stable()) {
      float travelled,left;
      if(Task1Trace_Displacement(&travelled,&left) &&
         travelled>=travel_limit_mm-ROBOT_MOTION_DISTANCE_TOLERANCE_MM) {
        have_tx=false;
        if(!command(0x70U,HAL_GetTick()) || status.tx_status!=HAL_OK) return;
        status.search_forward=false;
        status.phase=SINGLE_NO_TARGET;
        return;
      }
    }
#endif
    if(status.phase!=SINGLE_COMMIT) return;
    ChassisMotion_GetStatus(&chassis);
    if(!chassis.stop_confirmed || chassis.stop_pending || chassis.motion_pending) return;
    /* Wheel service/health can block. Re-evaluate the actual report age
     * at the stop barrier before transmitting a grab commit. */
    now=HAL_GetTick();
    fresh=have_observation && now-last_rx<TASK1_SINGLE_RX_TIMEOUT_MS;
    if(!fresh || !aligned_xy() || (observation.type!=VISION_SINGLE_READY &&
                  observation.type!=VISION_SINGLE_COMMITTED)) {
      /* A new token clears the old authorization and retains the row IDs. */
      request(status.requested_slot,now);return;
    }
    if(!command(TASK1_SWEEP_COMMIT_COMMAND,now)) return;
    if(!commit_sent || !new_observation || observation.type!=VISION_SINGLE_COMMITTED) return;
    if(HAL_GetTick()-last_rx>=TASK1_SINGLE_RX_TIMEOUT_MS){
      request(status.requested_slot,HAL_GetTick());return;
    }
    if(observation.want==0U || (status.colors[observation.position-1U]!=0U &&
       status.colors[observation.position-1U]!=observation.want)) {
      fault(ALIGN_ERROR_CONFIG); return;
    }
    {
      uint8_t i;
      for(i=0U;i<3U;++i) if(i!=observation.position-1U && status.colors[i]==observation.want) {
        fault(ALIGN_ERROR_CONFIG); return;
      }
    }
    status.current_slot=observation.position;
    status.colors[status.current_slot-1U]=observation.want;
    if(status.carrying) {
      if(status.current_slot!=2U || !Task1PickPlace_ContinueToBin()) {
        fault(ALIGN_ERROR_MOTOR); return;
      }
      status.phase=SINGLE_BIN; phase_tick=now; have_tx=false;
    } else if(observation.want==status.target) {
#if TASK1_TRACE_RETURN
      if(!Task1Trace_Stable())return;
      if(!Task1Trace_Freeze()){fault(ALIGN_ERROR_MOTOR);return;}
#endif
      /* READY and COMMITTED agree on the physical target position. */
#if TASK1_TRACE_RETURN
      status.picked_slot=status.target_position;
#else
      status.picked_slot=status.current_slot;
#endif
      if(!Task1PickPlace_StartDeferred(2U,now)) { fault(ALIGN_ERROR_MOTOR); return; }
      result_pending=true;
      status.phase=SINGLE_PICK; phase_tick=now; have_tx=false;
    } else if(status.current_slot==2U) request(1U,now);
    else if(status.current_slot==1U) request(3U,now);
    else { status.phase=SINGLE_NO_TARGET; stop_chassis(); }
    return;
  }
  if(!service_motion(0.0f,0.0f,HAL_GetTick())) return;
  if(!command(0x70U,now)) return; /* Pause vision while arm/camera moves. */
  Task1PickPlace_Update(HAL_GetTick()); pick=Task1PickPlace_GetStatus();
  if(pick->state==TASK1_PICK_FAULT || pick->state==TASK1_PICK_STOPPED) {
    fault(ALIGN_ERROR_MOTOR); return;
  }
  if(status.phase==SINGLE_PICK && pick->state==TASK1_PICK_WAIT_TRANSFER) {
    status.carrying=true;
#if R41_BALL_ONLY
    /* The taught lift has returned to the observation pose with the jaw closed. */
    if(pick->jaw_angle!=0U) { fault(ALIGN_ERROR_MOTOR); return; }
    if(!stopped_confirmed() || status.tx_status!=HAL_OK) return;
    status.phase=SINGLE_DONE;
#elif TASK1_COMPLETE_FLOW
#if TASK1_TRACE_RETURN
    if(status.picked_slot==2U) {
      /* Middle target: already at its grab pose. No replay or visual return. */
      if(!stopped_confirmed())return;
      have_tx=false;
      if(!command(0x70U,HAL_GetTick()) || status.tx_status!=HAL_OK)return;
      if(!Task1PickPlace_FaceBin()){fault(ALIGN_ERROR_MOTOR);return;}
      begin_transfer_phase(SINGLE_FACE_BIN,HAL_GetTick());
    } else if(status.picked_slot==1U) start_return_y(HAL_GetTick());
    else start_trace_back(HAL_GetTick());
#else
    start_return_y(HAL_GetTick());
#endif
#elif TASK1_POST_PICK_BIN_VISION
    start_bin_vision(HAL_GetTick());
#else
    if(status.current_slot==2U) {
      if(!Task1PickPlace_ContinueToBin()) { fault(ALIGN_ERROR_MOTOR); return; }
      status.phase=SINGLE_BIN; phase_tick=now;
    } else {
#if TASK1_TAUGHT_PATH_ENABLED
      if(!ArmAction1_MoveToOffsetsCoordinatedCdeg(view_pose,TASK1_TAUGHT_RPM_LIMITS)) {
#else
      if(!ArmAction1_MoveToOffsetsCdeg(view_pose)) {
#endif
        fault(ALIGN_ERROR_MOTOR); return;
      }
      status.phase=SINGLE_RESTORE_VIEW; phase_tick=now;
    }
#endif
  } else if(status.phase==SINGLE_RESTORE_VIEW && ArmAction1_GetStatus()->state==ARM_ACTION_DONE) {
    if(!ArmAction1_VerifyHold()) { fault(ALIGN_ERROR_MOTOR); return; }
    request(2U,now);
  } else if(status.phase==SINGLE_BIN && pick->state==TASK1_PICK_DONE) {
    status.carrying=false; status.phase=SINGLE_DONE;
  }
}
