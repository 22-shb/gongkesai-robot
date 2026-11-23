#ifndef TARGET_CONTROL_H
#define TARGET_CONTROL_H
#include "target_protocol.h"
#include <stdbool.h>
typedef enum {TARGET_IDLE,TARGET_PREP,TARGET_QUIET,TARGET_TRACK,TARGET_SEARCH,
  TARGET_VERIFY,TARGET_DONE,TARGET_STOPPED,TARGET_FAULT} TargetState;
typedef enum {TARGET_OK,TARGET_ERR_PREP,TARGET_ERR_IO,TARGET_ERR_FEEDBACK,
  TARGET_ERR_LIMIT,TARGET_ERR_M3_HOLD,TARGET_ERR_STOP,TARGET_ERR_TIMEOUT,
  TARGET_ERR_SEARCH,TARGET_ERR_MOVE_TIMEOUT,TARGET_ERR_QR_COLOR} TargetError;
typedef enum {TARGET_WAIT_NONE,TARGET_WAIT_STOP,TARGET_WAIT_RATE,TARGET_WAIT_MOVE} TargetWait;
typedef struct {
  bool (*prepare)(void); /* human START only; servos0, capture manual zero, old view move */
  bool (*camera)(uint8_t color); /* 0=stop+flush; 1/2/3=select+ok */
  bool (*stop)(void); /* write only; M3 stays enabled/holding */
  bool (*move)(uint8_t axis,int32_t shaft_cdeg); /* ONLY axes1/2; finite REL_NOW */
  bool (*track)(int16_t m1_rpm,int16_t m2_rpm); /* cached pair then one sync trigger */
} TargetIO;
typedef struct {
  TargetIO io;TargetState state;TargetError error;uint8_t color,stable_count;
  bool stopping,valid_seen,have_report,absent_allowed;
  bool feedback_valid[3];uint8_t flags[3],stop_count[2],absent_count,search_turns;
  bool motion_pending[2];int64_t motion_goal[2];uint32_t motion_ms[2];
  int64_t motion_start[2],motion_settle_position[2];
  uint8_t motion_settle_count[2];uint32_t motion_feedback_ms[2];
  TargetState fault_from;TargetWait wait_reason;uint8_t fault_axis,wait_axis,limit_kind;
  int32_t fault_position_cdeg,fault_request_cdeg,fault_limit_cdeg;
  uint32_t fault_tick,fault_age[3],fault_stop_span[2];
  uint8_t active_mask;bool search_exhausted,acquired;
  int16_t speed_rpm[2];int8_t reverse_pending[2];
  int64_t commanded_pulses[2],search_origin_pulses;
  uint32_t feedback_warning_count;
  int8_t search_dir;int16_t dx,dy;
  int64_t position[3],anchor[3],stop_anchor[2];
  int32_t offset_cdeg[3];
  uint32_t feedback_ms[3],generation[3],used_generation[2],stop_first_ms[2];
  uint32_t state_ms,request_ms,retry_ms,last_valid_ms,last_report_ms;
  uint32_t stable_ms,stop_ms,command_ms,first_absent_ms,last_absent_ms,search_ms;
} TargetControl;
void Target_Init(TargetControl *c,TargetIO io,uint8_t color);
bool Target_Start(TargetControl *c,uint32_t now);
void Target_Prepared(TargetControl *c,const int64_t position[3],uint32_t now);
void Target_Fault(TargetControl *c,TargetError error,uint32_t now);
void Target_FaultAxis(TargetControl *c,TargetError error,uint8_t axis,uint32_t now);
const char *Target_ErrorName(TargetError error);
void Target_Stop(TargetControl *c,uint32_t now);
void Target_Feedback(TargetControl *c,uint8_t axis,bool ok,int64_t position,uint8_t flags,uint32_t now);
void Target_Report(TargetControl *c,const TargetFrame *f,uint32_t received,uint32_t now);
void Target_Invalidate(TargetControl *c,uint32_t now);
void Target_Update(TargetControl *c,uint32_t now);
bool Target_Stopped(const TargetControl *c,uint32_t now);
#endif
