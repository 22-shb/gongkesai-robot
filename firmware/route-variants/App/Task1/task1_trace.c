#include "task1_trace.h"
#include "task1_complete_config.h"
#include "drivebase.h"
#include "zdt_x42s.h"
#include "robot_config.h"
#include <string.h>
#include <math.h>
static Task1TraceStatus s;
static int64_t points[TASK1_TRACE_MAX_POINTS][4],work[4],previous[4];
static uint32_t poll_tick,stable_tick,record_seq,replay_seq;
static uint8_t wheel;
static bool sampled;
static uint32_t progress_tick;
static int64_t progress_error;
static const float sign[4]={ROBOT_LF_POSITION_SIGN,ROBOT_LR_POSITION_SIGN,ROBOT_RF_POSITION_SIGN,ROBOT_RR_POSITION_SIGN};
static const zdt_wheel_t ids[4]={ZDT_WHEEL_LF,ZDT_WHEEL_LR,ZDT_WHEEL_RF,ZDT_WHEEL_RR};
static int64_t mag(int64_t v){return v<0?-v:v;}
static bool bad(Task1TraceError e){s.state=TRACE_FAULT;s.error=e;return false;}
static void progress_reset(void){progress_tick=HAL_GetTick();progress_error=0x7fffffffLL;}
static bool progress(int64_t error,bool moving)
{
 if(!moving || error+128LL<progress_error){progress_error=error;progress_tick=HAL_GetTick();}
 else if(HAL_GetTick()-progress_tick>2500U)return bad(TRACE_NO_PROGRESS);
 return true;
}
/* Image-horizontal DX uses the existing chassis-forward mapping. Project
 * signed encoder displacement onto that one degree of freedom. Raw per-wheel
 * restoration would also undo image-height motion, which is forbidden here. */
static int64_t line_error(const int64_t target[4],const int64_t current[4])
{
 unsigned i;double sum=0.0;
 for(i=0U;i<4U;++i)sum+=((double)target[i]-(double)current[i])*(double)sign[i];
 return (int64_t)(sum/4.0);
}
static float line_rpm(int64_t error)
{
 float v;
 if(mag(error)<=TASK1_TRACE_TOL_UNITS)return 0.0f;
 /* Slow before reaching the recorded start, leaving room for the wheel ramp. */
 v=(float)error*100.0f/65536.0f;
 if(fabsf(v)<1.0f)v=v<0?-1.0f:1.0f;
 if(v>TASK1_RETURN_MAX_RPM)v=TASK1_RETURN_MAX_RPM;
 if(v< -TASK1_RETURN_MAX_RPM)v=-TASK1_RETURN_MAX_RPM;
 return v;
}
void Task1Trace_Init(void)
{memset(&s,0,sizeof(s));s.fault_wheel=0xFFU;memset(points,0,sizeof(points));wheel=0U;sampled=false;poll_tick=HAL_GetTick();record_seq=replay_seq=0U;}
const Task1TraceStatus *Task1Trace_GetStatus(void){return &s;}
static bool sample_wheel(void)
{
 uint8_t flags;unsigned i;bool quiet=true;
 if(ZDT_WheelReadPosition(ids[wheel],&work[wheel],20U)!=HAL_OK ||
    ZDT_WheelReadStatusFlags(ids[wheel],&flags,20U)!=HAL_OK){
   s.fault_wheel=wheel;return bad(TRACE_IO);
 }
 if(!(flags&ZDT_STATUS_ENABLED) || (flags&(ZDT_STATUS_STALL|ZDT_STATUS_STALL_PROTECT))){
   s.fault_wheel=wheel;return bad(TRACE_FLAGS);
 }
 poll_tick=HAL_GetTick();
 if(++wheel<4U)return true;
 wheel=0U;
 for(i=0U;i<4U;++i) {
  if(sampled && mag(work[i]-s.current[i])>16384LL){s.fault_wheel=(uint8_t)i;return bad(TRACE_JUMP);}
  if(!sampled || mag(work[i]-previous[i])>64LL)quiet=false;
 }
 if(!quiet){s.stable_samples=0U;stable_tick=HAL_GetTick();}
 else if(s.stable_samples<3U)++s.stable_samples;
 memcpy(previous,work,sizeof(work));memcpy(s.current,work,sizeof(work));
 sampled=true;s.tick=HAL_GetTick();++s.sequence;return true;
}
bool Task1Trace_Poll(uint32_t now)
{
 if(s.state==TRACE_FAULT)return false;
 if(sampled && now-s.tick>500U)return bad(TRACE_STALE);
 return now-poll_tick<5U || sample_wheel();
}
bool Task1Trace_RefreshParked(void)
{
 uint8_t i;
 if(s.state==TRACE_FAULT)return false;
 if(!sampled || s.state==TRACE_EMPTY)return bad(TRACE_NO_ANCHOR);
 /* Start a fresh sweep instead of mixing the old partial readings with
  * new ones. The UART layer still spaces frames and validates each reply. */
 wheel=0U;
 for(i=0U;i<4U;++i)if(!sample_wheel())return false;
 s.stable_samples=0U;
 stable_tick=HAL_GetTick();
 return true;
}
bool Task1Trace_Stable(void)
{return sampled && s.state!=TRACE_FAULT && HAL_GetTick()-s.tick<TASK1_TRACE_FRESH_MS && s.stable_samples>=3U && HAL_GetTick()-stable_tick>=120U;}
bool Task1Trace_Displacement(float *forward_mm,float *left_mm)
{
 float distance[4];
 unsigned i;
 if(s.state==TRACE_EMPTY || s.state==TRACE_FAULT || !sampled ||
    HAL_GetTick()-s.tick>=TASK1_TRACE_FRESH_MS) return false;
 for(i=0U;i<4U;++i)
   distance[i]=drive_position_units_to_mm((DriveWheel)i,s.current[i]-s.anchor[i]);
 *forward_mm=0.25f*(distance[0]+distance[1]+distance[2]+distance[3]);
 *left_mm=0.25f*(-distance[0]+distance[1]+distance[2]-distance[3]);
 return true;
}
bool Task1Trace_SetVerifiedAnchor(void)
{
 if(s.state!=TRACE_EMPTY || !Task1Trace_Stable())return false;
 memcpy(s.anchor,s.current,sizeof(s.anchor));memcpy(points[0],s.current,sizeof(s.current));
 s.points=1U;s.state=TRACE_RECORD;record_seq=s.sequence;return true;
}
static bool append(bool force)
{
 unsigned i;bool moved=false;
 for(i=0U;i<4U;++i){
  if(mag(s.current[i]-s.anchor[i])>TASK1_TRACE_MAX_TRAVEL_UNITS){
   s.fault_wheel=(uint8_t)i;return bad(TRACE_RANGE);
  }
 }
 moved=mag(line_error(s.current,points[s.points-1U]))>=(force?1LL:2048LL);
 if(!moved)return true;
 if(s.points>=TASK1_TRACE_MAX_POINTS)return bad(TRACE_FULL);
 memcpy(points[s.points++],s.current,sizeof(s.current));return true;
}
bool Task1Trace_Record(void)
{
 if(s.state!=TRACE_RECORD)return false;
 if(HAL_GetTick()-s.tick>=TASK1_TRACE_FRESH_MS)return bad(TRACE_STALE);
 if(record_seq==s.sequence)return true;
 record_seq=s.sequence;return append(false);
}
bool Task1Trace_Freeze(void)
{
 if(s.state!=TRACE_RECORD || !Task1Trace_Stable())return false;
 if(!append(true))return false;
 s.state=TRACE_FROZEN;return true;
}
bool Task1Trace_BeginReplay(void)
{
 if(s.state!=TRACE_FROZEN || !sampled)return bad(TRACE_NO_ANCHOR);
 if(HAL_GetTick()-s.tick>=TASK1_TRACE_FRESH_MS)return bad(TRACE_STALE);
 /* Single-coordinate return toward START; avoid revisiting dense 8mm
  * samples at 1RPM. A fresh visible middle interrupts this in the controller. */
 s.index=0U;s.state=TRACE_REPLAY;replay_seq=0U;progress_reset();return true;
}
bool Task1Trace_ReplayRpm(float rpm[4])
{
 unsigned i;bool reached;int64_t error;float v;
 if(s.state!=TRACE_REPLAY && s.state!=TRACE_AT_ANCHOR)return false;
 if(HAL_GetTick()-s.tick>=TASK1_TRACE_FRESH_MS)return bad(TRACE_STALE);
 error=line_error(points[s.index],s.current);
 reached=mag(error)<=TASK1_TRACE_TOL_UNITS;
 if(s.state==TRACE_AT_ANCHOR && !reached)s.state=TRACE_REPLAY;
 if(reached && replay_seq!=s.sequence){
  replay_seq=s.sequence;
  if(s.index>0U){--s.index;progress_reset();}
  else s.state=TRACE_AT_ANCHOR;
 }
 error=line_error(points[s.index],s.current);
 v=s.state==TRACE_AT_ANCHOR?0.0f:line_rpm(error);
 for(i=0U;i<4U;++i)rpm[i]=v;
 return progress(mag(error),v!=0.0f);
}
void Task1Trace_Stop(void){if(s.state!=TRACE_FAULT)s.state=TRACE_FROZEN;}
