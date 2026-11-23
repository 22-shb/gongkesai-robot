#include "test_single_sequence.c"
#include "task1_direct_config.h"

static void direct_setup(bool qr_received)
{
  static const uint8_t fixed_qr[14]={0xA3,0xB3,1,3,1,2,0,0,0,0,0,0,7,0xC3};
  now=0U; rx_status=service_status=enable_status=health_status=tx_status=HAL_OK;
  memset(&motion,0,sizeof(motion)); memset(&arm_status,0,sizeof(arm_status));
  motion.stop_confirmed=true; hold_ok=true; defer_stop=false;
  arm_status.zero_valid=1U; arm_status.state=ARM_ACTION_DONE;
  arm_status.base[0]=12345; arm_status.base[1]=-54321; arm_status.base[2]=99999;
  memcpy(arm_status.target,arm_status.base,sizeof(arm_status.base));
  map_updates=route_updates=route_starts=route_stops=turn_stops=qr_notifications=0U;
  pick_moves=jaw_writes=0U; jaw_angle=0U; single_transmits=0U;
  memset(single_command,0,sizeof(single_command));
  CHECK(Task1Board_Init()); Task1Sequence_Init();
  if(qr_received) { receive(fixed_qr,14U); Task1Board_PollRx(); }
  CHECK(Task1Sequence_Start(now));
  CHECK(Task1Sequence_State()==TASK1_SEQUENCE_WAIT_ARM);
  CHECK(pick_moves==1U && jaw_writes==0U && single_transmits==0U);
  CHECK(arm_status.target[0]==arm_status.base[0]+26000LL*65536LL/36000LL);
}

#ifndef DIRECT_SEQUENCE_HELPERS_ONLY
int main(void)
{
  uint8_t target_slot;
  unsigned i;
  for(target_slot=1U;target_slot<=3U;++target_slot) {
    uint8_t colors[3]={1U,2U,3U};
    uint8_t old=colors[target_slot-1U]; colors[target_slot-1U]=3U; colors[2]=old;
    direct_setup(true);
    Task1Sequence_Update(now);
    CHECK(Task1Sequence_State()==TASK1_SEQUENCE_WAIT_ARM && single_transmits==0U);
    arm_status.state=ARM_ACTION_DONE; arm_status.at_action1=1U;
    memcpy(arm_status.current,arm_status.target,sizeof(arm_status.current));
    Task1Sequence_Update(now);
    CHECK(Task1Sequence_State()==TASK1_SEQUENCE_SINGLE && single_command[1]==0x72U);
    for(i=0U;i<400U && Task1Sequence_State()!=TASK1_SEQUENCE_DONE;++i) {
      const Task1SingleStatus *s=Task1Single_GetStatus();
      now+=60U;
      if(arm_status.state==ARM_ACTION_MOVING) {
        arm_status.state=ARM_ACTION_DONE;
        memcpy(arm_status.current,arm_status.target,sizeof(arm_status.current));
      }
      if(s->phase==SINGLE_LOOK && single_command[1]==0x70U+s->requested_slot)
        camera_packet(8U,s->requested_slot,colors[s->requested_slot-1U],s->token);
      if(s->phase==SINGLE_COMMIT && single_command[1]==0x80U+s->requested_slot)
        camera_packet(9U,s->requested_slot,colors[s->requested_slot-1U],s->token);
      Task1Sequence_Update(now);
      CHECK(Task1Sequence_State()!=TASK1_SEQUENCE_FAULT);
    }
    CHECK(Task1Sequence_State()==TASK1_SEQUENCE_DONE);
    CHECK(Task1Single_GetStatus()->picked_slot==target_slot);
    CHECK(Task1Single_GetStatus()->current_slot==2U && jaw_angle==60U && jaw_writes==3U);
    CHECK(map_updates==0U && route_updates==0U && route_starts==0U);
    CHECK(!Task1Sequence_RouteOwnsChassis());
  }
  direct_setup(false);
  CHECK(Task1Board_Status()->qr_valid && Task1Board_Status()->qr[0]==3U &&
        Task1Board_Status()->qr[1]==1U && Task1Board_Status()->qr[2]==2U && task1_rx_bytes==0U);
  arm_status.state=ARM_ACTION_DONE; arm_status.at_action1=1U;
  Task1Sequence_Update(now);
  CHECK(Task1Sequence_State()==TASK1_SEQUENCE_SINGLE && single_command[1]==0x72U);
  now=TASK1_DIRECT_PREPARE_TIMEOUT_MS; Task1Sequence_Update(now);
  CHECK(Task1Sequence_State()==TASK1_SEQUENCE_FAULT && Task1Board_Status()->error==ALIGN_ERROR_TIMEOUT);
  direct_setup(true); Task1Sequence_Stop(); now+=100U; Task1Sequence_Update(now);
  CHECK(Task1Sequence_State()==TASK1_SEQUENCE_STOPPED && jaw_writes==0U);
  puts("PASS direct312: no route/no QR dependency, fixed target before UART RX, confirmed view barrier, all 3 slots, return-to-2, jaw order, timeout and stop");
  return 0;
}
#endif
