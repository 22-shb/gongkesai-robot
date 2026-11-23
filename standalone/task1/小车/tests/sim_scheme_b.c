#define DIRECT_SEQUENCE_HELPERS_ONLY
#include "test_direct_sequence.c"
#include "task1_trace.h"
#include "zdt_x42s.h"
static int64_t raw[4];
static double residue[4];
static uint32_t arm_tick;
static unsigned last_moves;
static int io_fail=-1,flag_fail=-1;
static bool stuck;
HAL_StatusTypeDef ZDT_WheelReadPosition(zdt_wheel_t id,int64_t *p,uint32_t timeout)
{(void)timeout;if(((int)id-1)==io_fail)return HAL_ERROR;*p=raw[(unsigned)id-1U];return HAL_OK;}
HAL_StatusTypeDef ZDT_WheelReadStatusFlags(zdt_wheel_t id,uint8_t *f,uint32_t timeout)
{(void)timeout;*f=((int)id-1)==flag_fail?ZDT_STATUS_STALL:ZDT_STATUS_ENABLED|ZDT_STATUS_IN_POSITION;return HAL_OK;}
void sim_reset(void)
{
 unsigned i;io_fail=flag_fail=-1;submits=0U;stuck=false;
 for(i=0U;i<4U;++i){raw[i]=100000LL+(int64_t)i*20000LL;residue[i]=0.0;sent[i]=0.0f;}
 direct_setup(false);arm_tick=now;last_moves=pick_moves;
}
void sim_step(unsigned ms)
{
 unsigned i;static const double sign[4]={1,1,-1,-1};
 if(!stuck && !motion.stop_confirmed && !motion.stop_pending)for(i=0U;i<4U;++i){
  double delta=(double)sent[i]*65536.0*(double)ms/60000.0*sign[i]+residue[i];
  int64_t whole=(int64_t)delta;raw[i]+=whole;residue[i]=delta-(double)whole;
 }
 now+=ms;
 if(pick_moves!=last_moves){last_moves=pick_moves;arm_tick=now;}
 if(arm_status.state==ARM_ACTION_MOVING && now-arm_tick>=100U){
  arm_status.state=ARM_ACTION_DONE;memcpy(arm_status.current,arm_status.target,sizeof(arm_status.current));
 }
 Task1Sequence_Update(now);
}
void sim_rx(const uint8_t *p,unsigned n){receive(p,n);}
unsigned sim_now(void){return now;}
unsigned sim_phase(void){return (unsigned)Task1Single_GetStatus()->phase;}
unsigned sim_cmd(void){return (unsigned)single_command[1];}
unsigned sim_tx_count(void){return single_transmits;}
unsigned sim_token(void){return (unsigned)single_command[2];}
unsigned sim_jaw(void){return jaw_angle;}
unsigned sim_moves(void){return pick_moves;}
unsigned sim_trace(void){return (unsigned)Task1Trace_GetStatus()->state;}
unsigned sim_points(void){return Task1Trace_GetStatus()->points;}
unsigned sim_error(void){return Task1Trace_GetStatus()->error;}
unsigned sim_fault(void){return Task1Sequence_State()==TASK1_SEQUENCE_FAULT;}
unsigned sim_done(void){return Task1Sequence_State()==TASK1_SEQUENCE_DONE;}
unsigned sim_carrying(void){return Task1Single_GetStatus()->carrying;}
unsigned sim_anchor(void){return Task1Trace_GetStatus()->state!=TRACE_EMPTY;}
unsigned sim_submits(void){return submits;}
float sim_rpm(unsigned i){return motion.stop_confirmed?0.0f:sent[i];}
int64_t sim_raw(unsigned i){return raw[i];}
int64_t sim_origin(unsigned i){return 100000LL+(int64_t)i*20000LL;}
int64_t sim_anchor_raw(unsigned i){return Task1Trace_GetStatus()->anchor[i];}
int64_t sim_m1(void){return arm_status.target[0]-arm_status.base[0];}
void sim_stop(void){Task1Sequence_Stop();}
void sim_io_fail(int id){io_fail=id;}
void sim_flag_fail(int id){flag_fail=id;}
void sim_jump(unsigned i){raw[i]+=65536LL;}
void sim_uart_error(void){++task1_uart_errors;}
void sim_stuck(void){stuck=true;}
void sim_tick_pause(unsigned ms){now+=ms;Task1Sequence_Update(now);}
unsigned sim_picked_slot(void){return Task1Single_GetStatus()->picked_slot;}
unsigned sim_fixed_drop(void){return TASK1_FIXED_DROP;}
unsigned sim_fault_from(void){return Task1Single_GetStatus()->fault_from;}
unsigned sim_single_error(void){return Task1Single_GetStatus()->error;}
