#define main board_reference_main
#include "test_board.c"
#undef main
#include "task1_sequence.h"
#include "uart5_task8_test.h"
#include "turn_control.h"
#include "task1_pick_place.h"
#include "task1_pick_place_config.h"
#include "servo_pwm.h"

static Uart5Task8Status route_status;
static ArmAction1Status arm_status;
static unsigned map_updates, route_updates, turn_stops, route_stops, route_starts;
static unsigned qr_notifications;
static bool hold_ok, start_ok;
static unsigned pick_moves, jaw_writes, pick_stops;
static uint16_t jaw_angle;
static uint16_t jaw_commands[16],move_jaw[64];
static uint32_t jaw_ticks[16],move_ticks[64];

HAL_StatusTypeDef Uart5Task8Test_Init(void)
{ (void)memset(&route_status,0,sizeof(route_status)); return HAL_OK; }
HAL_StatusTypeDef Uart5Task8Test_Start(uint32_t tick)
{ assert(tick==now); ++route_starts; route_status.state=UART5_TASK8_ROUTE; return start_ok?HAL_OK:HAL_ERROR; }
void Uart5Task8Test_OnQrReceived(void)
{ ++qr_notifications; route_status.qr_received=true; }
void Uart5Task8Test_Update(uint32_t tick) { assert(tick==now); ++route_updates; }
void Uart5Task8Test_Stop(void) { ++route_stops; route_status.state=UART5_TASK8_STOPPED; }
const Uart5Task8Status *Uart5Task8Test_GetStatus(void) { return &route_status; }
void MapPath_Update(uint32_t tick) { assert(tick==now); ++map_updates; }
const ArmAction1Status *ArmAction1_GetStatus(void) { return &arm_status; }
bool ArmAction1_VerifyHold(void) { return hold_ok; }
void ArmAction1_Update(uint32_t tick) { assert(tick==now); }
void ArmAction1_Stop(void) { ++pick_stops; arm_status.state=ARM_ACTION_STOPPED; }
bool ArmAction1_MoveToOffsetsCdeg(const int32_t pose[3])
{
  assert(hold_ok && arm_status.state==ARM_ACTION_DONE);
  { unsigned i; for(i=0U;i<3U;++i)
      arm_status.target[i]=arm_status.base[i]+(int64_t)pose[i]*65536LL/36000LL; }
  assert(pick_moves<64U);move_jaw[pick_moves]=jaw_angle;move_ticks[pick_moves]=now;
  ++pick_moves; arm_status.state=ARM_ACTION_MOVING; return true;
}
bool ArmAction1_MoveToOffsetsDelayedShoulderCdeg(const int32_t pose[3],uint32_t delay_ms)
{
  assert(delay_ms==TASK1_PICK_SHOULDER_DELAY_MS);
  return ArmAction1_MoveToOffsetsCdeg(pose);
}
bool ArmAction1_MoveToOffsetsCoordinatedCdeg(const int32_t pose[3],const uint16_t limits[3])
{
  Task1PathStage stage=Task1PickPlace_GetStatus()->path_stage;
  bool bin=stage==TASK1_PATH_BIN_RAISE || stage==TASK1_PATH_BIN_TURN ||
           stage==TASK1_PATH_BIN_LOWER;
  assert(limits[0]==(bin?50U:20U));
  assert(limits[1]==22U && limits[2]==20U);
  return ArmAction1_MoveToOffsetsCdeg(pose);
}
bool ArmAction1_MoveDropPairCdeg(const int32_t pose[3])
{
  int64_t yaw=arm_status.target[0];
  assert(pose[1]==-51033 && pose[2]==59181 && jaw_angle==0U);
  if(!ArmAction1_MoveToOffsetsCdeg(pose)) return false;
  assert(arm_status.target[0]==yaw);
  return true;
}
bool ServoPWM_CommandMatchesAngle(uint32_t channel,uint16_t degrees)
{return channel==TIM_CHANNEL_2 && jaw_angle==degrees;}
HAL_StatusTypeDef ServoPWM_SetAngle(uint32_t channel,uint16_t degrees)
{
  assert(channel==TIM_CHANNEL_2 && jaw_writes<16U);
  jaw_commands[jaw_writes]=degrees;jaw_ticks[jaw_writes]=now;
  jaw_angle=degrees; ++jaw_writes; return HAL_OK;
}
void Turn_Stop(void) { ++turn_stops; }

static void sequence_setup(uint32_t tick)
{
  now=tick; rx_status=service_status=enable_status=health_status=tx_status=HAL_OK;
  (void)memset(&motion,0,sizeof(motion));
  (void)memset(&arm_status,0,sizeof(arm_status));
  motion.stop_confirmed=true;
  arm_status.zero_valid=1U; arm_status.state=ARM_ACTION_MOVING;
  hold_ok=start_ok=true; defer_stop=false;
  submits=stops=services=aborts=map_updates=route_updates=turn_stops=route_stops=route_starts=0U;
  qr_notifications=0U;
  pick_moves=jaw_writes=pick_stops=0U; jaw_angle=0U;
  CHECK(Task1Board_Init()); Task1Sequence_Init();
  receive(qr,sizeof(qr)); Task1Board_PollRx();
  CHECK(Task1Sequence_Start(now));
}


#include "task1_single_ball.h"
static void camera_packet(uint8_t mode,uint8_t slot,uint8_t color,uint8_t token)
{
  uint8_t frame[14]={0xA3,0xB3,mode,slot,color,token,0,0,0,0,20,0,0,0xC3};
  unsigned i;
  for(i=2U;i<12U;++i) frame[12]=(uint8_t)(frame[12]+frame[i]);
  receive(frame,14U);
}
int prior_route_reference_main(void)
{
  uint8_t target_slot,position;
  unsigned i,route_count;
  for(target_slot=1U;target_slot<=3U;++target_slot) {
    uint8_t colors[3]={1U,2U,3U};
    uint8_t old=colors[target_slot-1U]; colors[target_slot-1U]=3U; colors[2]=old;
    sequence_setup(0U);
    route_status.state=UART5_TASK8_DONE;
    arm_status.state=ARM_ACTION_DONE; arm_status.at_action1=1U;
    Task1Sequence_Update(now);
    CHECK(Task1Sequence_State()==TASK1_SEQUENCE_SINGLE);
    CHECK(single_command[1]==0x72U && single_command[2]==Task1Single_GetStatus()->token);
    CHECK(!Task1Sequence_RouteOwnsChassis()); route_count=map_updates;
    /* Old final-position events cannot trigger the new sequential controller. */
    receive((const uint8_t *)"1111111111",10U);
    now+=60U; Task1Sequence_Update(now); CHECK(jaw_writes==0U);
    for(i=0U;i<400U && Task1Sequence_State()!=TASK1_SEQUENCE_DONE;++i) {
      const Task1SingleStatus *status=Task1Single_GetStatus();
      now+=60U;
      if(arm_status.state==ARM_ACTION_MOVING) {
        arm_status.state=ARM_ACTION_DONE;
        memcpy(arm_status.current,arm_status.target,sizeof(arm_status.current));
      }
      if(status->phase==SINGLE_LOOK && single_command[1]==0x70U+status->requested_slot &&
         single_command[2]==status->token)
        camera_packet(8U,status->requested_slot,colors[status->requested_slot-1U],status->token);
      if(status->phase==SINGLE_COMMIT && single_command[1]==0x80U+status->requested_slot &&
         single_command[2]==status->token)
        camera_packet(9U,status->requested_slot,colors[status->requested_slot-1U],status->token);
      Task1Sequence_Update(now);
      CHECK(Task1Sequence_State()!=TASK1_SEQUENCE_FAULT);
    }
    CHECK(Task1Sequence_State()==TASK1_SEQUENCE_DONE);
    CHECK(Task1Single_GetStatus()->current_slot==2U && jaw_angle==60U);
    CHECK(jaw_writes==3U && motion.stop_confirmed && map_updates==route_count);
    CHECK(Task1Sequence_TakeAlignmentResult(&position) && position==target_slot);
    CHECK(!Task1Sequence_TakeAlignmentResult(&position));
  }
  printf("Default route + real UART/parser + single ball + pick + return + bin: PASS (%u checks)\n",checks);
  return 0;
}

