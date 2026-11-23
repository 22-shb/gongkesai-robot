#include "target_control.h"
#include "target_config.h"
#include <string.h>
static int64_t abs64(int64_t x){return x<0?-x:x;}
static int32_t limit(int32_t x,int32_t cap){return x>cap?cap:(x< -cap?-cap:x);}
static bool aiming(const TargetControl *c){return c->state>=TARGET_QUIET && c->state<=TARGET_VERIFY;}
static void clear(TargetControl *c){c->stable_count=0U;c->stable_ms=0U;}
static bool stop(TargetControl *c,uint32_t now)
{
  if(c->stopping)return true;
  c->stopping=true;c->stop_ms=now;c->active_mask=0U;
  c->speed_rpm[0]=c->speed_rpm[1]=0;
  return c->io.stop(); /* write only: no reply or position confirmation */
}
void Target_Init(TargetControl *c,TargetIO io,uint8_t color)
{memset(c,0,sizeof(*c));c->io=io;c->color=color;}
const char *Target_ErrorName(TargetError error)
{
  static const char *const names[]={"NONE","PREP FAILED","UART WRITE FAILED","FEEDBACK FAILED","ANGLE LIMIT",
    "M3 HOLD DRIFT","STOP TIMEOUT","PHASE TIMEOUT","SEARCH EXHAUSTED","MOVE TIMEOUT","TASK2 QR COLOR"};
  return (unsigned)error<sizeof(names)/sizeof(names[0])?names[error]:"UNKNOWN ERROR";
}
void Target_Fault(TargetControl *c,TargetError error,uint32_t now)
{Target_FaultAxis(c,error,0U,now);}
void Target_FaultAxis(TargetControl *c,TargetError error,uint8_t axis,uint32_t now)
{
  uint8_t i;bool was_active=c->state!=TARGET_IDLE;
  if(c->state==TARGET_FAULT)return;
  c->fault_from=c->state;c->fault_axis=axis;c->fault_tick=now;
  for(i=0U;i<3U;i++)c->fault_age[i]=now-c->feedback_ms[i];
  c->state=TARGET_FAULT;c->error=error;clear(c);
  if(was_active){(void)c->io.stop();c->stopping=true;c->active_mask=0U;}
  /* Preserve camera stream: a controller error never starts another WAIT_OK. */
}
bool Target_Start(TargetControl *c,uint32_t now)
{
  if(c->state!=TARGET_IDLE)return false;
  if(c->color<1U || c->color>3U){Target_Fault(c,TARGET_ERR_QR_COLOR,now);return false;}
  c->state=TARGET_PREP;c->state_ms=now;
  if(!c->io.camera(0U) || !c->io.prepare()){Target_Fault(c,TARGET_ERR_PREP,now);return false;}
  return true;
}
void Target_Prepared(TargetControl *c,const int64_t pos[3],uint32_t now)
{
  uint8_t i;if(c->state!=TARGET_PREP)return;
  for(i=0U;i<3U;i++){c->anchor[i]=c->position[i]=pos[i];c->feedback_ms[i]=now;c->feedback_valid[i]=true;c->flags[i]=3U;}
  c->stopping=false;
  if(!stop(c,now)){Target_Fault(c,TARGET_ERR_IO,now);return;}
  c->state=TARGET_QUIET;c->state_ms=now;
}
void Target_Stop(TargetControl *c,uint32_t now)
{
  if(c->state==TARGET_IDLE || c->state>=TARGET_DONE)return;
  if(!c->io.stop() || !c->io.camera(0U)){Target_Fault(c,TARGET_ERR_IO,now);return;}
  c->state=TARGET_STOPPED;c->stopping=true;c->active_mask=0U;clear(c);
}
bool Target_Stopped(const TargetControl *c,uint32_t now)
{return c->state==TARGET_DONE || (c->stopping && c->stop_count[0]>=3U && c->feedback_valid[0] &&
  now-c->feedback_ms[0]<=TARGET_DONE_POLL_MS*3U &&
  c->feedback_ms[0]-c->stop_first_ms[0]>=TARGET_DONE_STABLE_MS);}
void Target_Feedback(TargetControl *c,uint8_t axis,bool ok,int64_t pos,uint8_t flags,uint32_t now)
{
  uint8_t i;if(axis<1U || axis>3U)return;i=(uint8_t)(axis-1U);
  c->feedback_valid[i]=ok;
  if(!ok){++c->feedback_warning_count;if(c->state==TARGET_VERIFY && axis==1U)c->stop_count[0]=0U;return;}
  if(c->state==TARGET_VERIFY && axis==1U){
    if(c->stop_count[0] && now-c->feedback_ms[0]<TARGET_DONE_POLL_MS)return;
    if(!c->stop_count[0] || now-c->feedback_ms[0]>TARGET_DONE_POLL_MS*3U ||
       abs64(pos-c->stop_anchor[0])>TARGET_DONE_POSITION_TOL){
      c->stop_anchor[0]=pos;c->stop_first_ms[0]=now;c->stop_count[0]=1U;
    }else if(c->stop_count[0]<255U)++c->stop_count[0];
  }
  c->position[i]=pos;c->flags[i]=flags;c->feedback_ms[i]=now;
  c->offset_cdeg[i]=(int32_t)((pos-c->anchor[i])*36000LL/65536LL);++c->generation[i];
  if((flags&1U)==0U || (flags&12U)!=0U)++c->feedback_warning_count;
  /* Optional telemetry only: it cannot inhibit visual commands. */
}
void Target_Invalidate(TargetControl *c,uint32_t now)
{
  if(c->state!=TARGET_TRACK && c->state!=TARGET_SEARCH)return;
  c->state=TARGET_TRACK;c->valid_seen=false;c->absent_allowed=false;c->absent_count=0U;clear(c);
  if(!stop(c,now))Target_Fault(c,TARGET_ERR_IO,now);
}
static bool move(TargetControl *c,uint8_t i,int32_t delta,uint32_t now)
{
  int64_t pulses=(abs64(delta)*3200LL+18000LL)/36000LL;
  if(!c->io.move((uint8_t)(i+1U),delta)){Target_FaultAxis(c,TARGET_ERR_IO,(uint8_t)(i+1U),now);return false;}
  c->commanded_pulses[i]+=delta<0?-pulses:pulses;
  c->stopping=false;c->active_mask=(uint8_t)(c->active_mask|(uint8_t)(1U<<i));return true;
}
static int16_t speed(TargetControl *c,uint8_t axis,int16_t error)
{
  int32_t value;int8_t sign;
  if(abs64(error)<=TARGET_TOL_PX){c->reverse_pending[axis]=0;return 0;}
  value=limit((int32_t)error*(axis?TARGET_M2_RPM_PER_100PX:TARGET_M1_RPM_PER_100PX)/100L,
              TARGET_TRACK_MAX_RPM);
  if(!value)value=error<0?-1:1;
  value*=axis?TARGET_M2_SIGN:TARGET_M1_SIGN;sign=value<0?-1:1;
  /* Require a second fresh frame before reversing, to reject center jitter. */
  if((c->speed_rpm[axis]<0 && value>0) || (c->speed_rpm[axis]>0 && value<0)){
    c->reverse_pending[axis]=sign;return 0;
  }
  if(c->reverse_pending[axis] && c->reverse_pending[axis]!=sign){c->reverse_pending[axis]=0;return 0;}
  c->reverse_pending[axis]=0;return (int16_t)value;
}
void Target_Report(TargetControl *c,const TargetFrame *f,uint32_t received,uint32_t now)
{
  int32_t dx,dy;uint8_t mask;
  if(c->state!=TARGET_TRACK && c->state!=TARGET_SEARCH)return;
  if(now-received>TARGET_MAX_FRAME_AGE_MS || (int32_t)(received-c->request_ms)<(int32_t)TARGET_CAMERA_GUARD_MS){Target_Invalidate(c,now);return;}
  if(TARGET_SEARCH_ENABLED && f->color==c->color && f->found==0U && f->score==0U && !f->dx && !f->dy && !f->size){
    if(c->have_report && (int32_t)(received-c->last_report_ms)<(int32_t)TARGET_MIN_REPORT_MS)return;
    if(c->acquired){
      clear(c);c->have_report=true;c->last_report_ms=received;
      if(now-c->last_valid_ms>=TARGET_DROPOUT_GRACE_MS)Target_Invalidate(c,now);
      return; /* Never restart a scan after acquiring this color. */
    }
    if(c->state!=TARGET_SEARCH && !c->absent_allowed)Target_Invalidate(c,now);
    if(c->state==TARGET_FAULT)return;
    if(!c->absent_count || received-c->last_absent_ms>=TARGET_COORD_TIMEOUT_MS){c->absent_count=0U;c->first_absent_ms=received;}
    if(c->absent_count<255U)++c->absent_count;
    c->last_absent_ms=received;c->absent_allowed=true;c->have_report=true;c->last_report_ms=received;return;
  }
  if(f->color!=c->color || f->found!=1U || f->score<TARGET_SCORE_MIN || !f->size ||
     f->dx< -160 || f->dx>159 || f->dy< -120 || f->dy>119){Target_Invalidate(c,now);return;}
  if(c->have_report && (int32_t)(received-c->last_report_ms)<(int32_t)TARGET_MIN_REPORT_MS)return;
  if(c->state==TARGET_SEARCH){c->state=TARGET_TRACK;if(!stop(c,now)){Target_Fault(c,TARGET_ERR_IO,now);return;}}
  if(c->search_exhausted || c->search_ms){c->search_ms=0U;c->search_turns=0U;c->search_dir=1;}
  if(c->have_report && received-c->last_valid_ms>=TARGET_COORD_TIMEOUT_MS)clear(c);
  c->have_report=true;c->last_report_ms=c->last_valid_ms=received;c->valid_seen=true;c->acquired=true;
  c->absent_allowed=false;c->absent_count=0U;c->search_exhausted=false;
  c->dx=f->dx;c->dy=f->dy;c->wait_reason=TARGET_WAIT_NONE;c->wait_axis=0U;
  dx=abs64(f->dx)>TARGET_TOL_PX?limit((int32_t)f->dx*5L*TARGET_M1_SIGN,TARGET_M1_MAX_STEP_CDEG):0;
  dy=abs64(f->dy)>TARGET_TOL_PX?limit((int32_t)f->dy*5L*TARGET_M2_SIGN,TARGET_M2_MAX_STEP_CDEG):0;
  mask=(uint8_t)((dx?1U:0U)|(dy?2U:0U));
  if(!mask){
    if(!stop(c,now)){Target_Fault(c,TARGET_ERR_IO,now);return;}
    if(!c->stable_count)c->stable_ms=received;
    if(c->stable_count<255U)++c->stable_count;
    if(c->stable_count>=TARGET_STABLE_COUNT && received-c->stable_ms>=TARGET_STABLE_MS){
      c->stopping=false; /* reassert a final stop, independent of old deadband stop */
      if(!stop(c,now)){Target_Fault(c,TARGET_ERR_IO,now);return;}
      c->state=TARGET_VERIFY;c->state_ms=now;c->stop_count[0]=0U;
      c->wait_reason=TARGET_WAIT_STOP;c->wait_axis=1U;c->absent_allowed=false;
    }
    return;
  }
  clear(c);c->state=TARGET_TRACK;
  if(c->io.track){
    int16_t x,y;
    if(now-c->command_ms<TARGET_MOVE_PERIOD_MS){c->wait_reason=TARGET_WAIT_RATE;return;}
    x=speed(c,0U,f->dx);y=speed(c,1U,f->dy);
    if(!c->io.track(x,y)){Target_Fault(c,TARGET_ERR_IO,now);return;}
    c->speed_rpm[0]=x;c->speed_rpm[1]=y;c->stopping=x==0 && y==0;
    c->active_mask=(uint8_t)((x?1U:0U)|(y?2U:0U));c->command_ms=now;return;
  }
  if((c->active_mask&(uint8_t)~mask)!=0U && !stop(c,now)){Target_Fault(c,TARGET_ERR_IO,now);return;}
  if(now-c->command_ms<TARGET_MOVE_PERIOD_MS){c->wait_reason=TARGET_WAIT_RATE;return;}
  if(dx && !move(c,0U,dx,now))return;
  if(dy && !move(c,1U,dy,now))return;
  c->command_ms=now;
}
void Target_Update(TargetControl *c,uint32_t now)
{
  if(c->state==TARGET_PREP){if(now-c->state_ms>=TARGET_PREP_TIMEOUT_MS)Target_Fault(c,TARGET_ERR_PREP,now);return;}
  if(c->state==TARGET_VERIFY){
    if(Target_Stopped(c,now)){
      if(!c->io.camera(0U)){Target_Fault(c,TARGET_ERR_IO,now);return;}
      c->state=TARGET_DONE;c->wait_reason=TARGET_WAIT_NONE;c->valid_seen=false;
      c->search_ms=0U;c->absent_allowed=false;return;
    }
    if(now-c->state_ms>=TARGET_DONE_STOP_TIMEOUT_MS)Target_FaultAxis(c,TARGET_ERR_STOP,1U,now);
    return; /* no visual corrections, scanning or retries during final confirmation */
  }
  if(!aiming(c))return;
  if(c->state==TARGET_QUIET){
    if(now-c->state_ms<TARGET_QUIET_MS)return;
    if(!c->io.camera(c->color)){Target_Fault(c,TARGET_ERR_IO,now);return;}
    c->state=TARGET_TRACK;c->request_ms=c->retry_ms=c->last_valid_ms=now;
    c->valid_seen=false;c->have_report=false;c->absent_allowed=false;c->absent_count=0U;c->acquired=false;
    c->speed_rpm[0]=c->speed_rpm[1]=0;c->reverse_pending[0]=c->reverse_pending[1]=0;clear(c);
    c->search_dir=1;c->search_turns=0U;c->search_ms=0U;c->search_exhausted=false;
  }
  if(c->absent_allowed && now-c->last_absent_ms>=TARGET_COORD_TIMEOUT_MS)Target_Invalidate(c,now);
  if(c->state==TARGET_TRACK && c->absent_allowed && !c->search_exhausted && c->absent_count>=3U &&
     c->last_absent_ms-c->first_absent_ms>=100U){
    c->state=TARGET_SEARCH;
    if(!c->search_ms){c->search_ms=now;c->search_origin_pulses=c->commanded_pulses[0];}
  }
  if(c->state!=TARGET_SEARCH && !c->absent_allowed && now-c->last_valid_ms>=TARGET_COORD_TIMEOUT_MS)Target_Invalidate(c,now);
  if(c->state==TARGET_FAULT)return;
  if(!c->valid_seen && now-c->retry_ms>=TARGET_RETRY_MS){
    if(!c->io.camera(c->color)){Target_Fault(c,TARGET_ERR_IO,now);return;}c->retry_ms=now;
  }
  if(c->state==TARGET_SEARCH){
    int32_t delta=(int32_t)c->search_dir*TARGET_M1_MAX_STEP_CDEG;
    int64_t pulses=(abs64(delta)*3200LL+18000LL)/36000LL;
    int64_t next=c->commanded_pulses[0]-c->search_origin_pulses+(delta<0?-pulses:pulses);
    bool exhausted=now-c->search_ms>=TARGET_SEARCH_TIMEOUT_MS;
    if(now-c->command_ms<120U)return; /* preserve slow, finite pre-acquisition scan */
    if(abs64(next)*36000LL>3200LL*(TARGET_M1_LIMIT_CDEG-TARGET_M1_MARGIN_CDEG)){
      c->search_dir=(int8_t)-c->search_dir;if(++c->search_turns>=2U)exhausted=true;
      if(!exhausted)return;
    }
    if(exhausted){
      if(!stop(c,now)){Target_Fault(c,TARGET_ERR_IO,now);return;}
      c->search_exhausted=true;c->state=TARGET_TRACK;return;
    }
    if(move(c,0U,delta,now))c->command_ms=now;
    return;
  }
}
