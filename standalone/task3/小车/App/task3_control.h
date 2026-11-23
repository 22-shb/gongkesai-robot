#ifndef TASK3_CONTROL_H
#define TASK3_CONTROL_H
#include "task3_protocol.h"

typedef enum {TASK3_IDLE,TASK3_PREP,TASK3_WAIT,TASK3_SEARCH,TASK3_APPROACH,TASK3_TRACK,
              TASK3_SETTLE,TASK3_DONE,TASK3_STOPPED,TASK3_FAULT} Task3State;
typedef enum {TASK3_OK,TASK3_ERR_IO,TASK3_ERR_PREP,TASK3_ERR_CAMERA,
              TASK3_ERR_NO_TARGET,TASK3_ERR_TIMEOUT,TASK3_ERR_LIMIT,TASK3_ERR_HOLD,
              TASK3_ERR_SET_DISTANCE,TASK3_ERR_SLOT,TASK3_ERR_ACTION2,TASK3_ERR_RECOVERY} Task3Error;
#define TASK3_CAMERA_OK 255U
typedef struct {
  bool (*prepare)(void);
  bool (*camera)(uint8_t cmd,uint8_t arg);
  bool (*stop)(void);
  bool (*drive)(int16_t forward_rpm);
  bool (*stationary)(void);
} Task3IO;
typedef struct {
  Task3State state;
  Task3Error error;
  Task3IO io;
  int16_t dx,dy,forward_rpm;
  uint16_t slot;
  uint8_t stable_frames;
  bool target_seen,braking,scan_ready,result_seen,valid,command_seen,qr_seen;
  uint32_t started,prepared,last_result,last_command,wait_since,stable_since,frames;
} Task3Control;
void Task3_Init(Task3Control *c,Task3IO io);
bool Task3_Start(Task3Control *c,uint32_t now);
void Task3_Prepared(Task3Control *c,uint32_t now);
void Task3_Report(Task3Control *c,const Task3Frame *f,uint32_t received,uint32_t now);
void Task3_Invalidate(Task3Control *c,uint32_t now);
void Task3_Update(Task3Control *c,uint32_t now);
void Task3_Stop(Task3Control *c,uint32_t now);
void Task3_Fault(Task3Control *c,Task3Error error,uint32_t now);
bool Task3_Active(const Task3Control *c);
bool Task3_Accepts(const Task3Control *c,const Task3Frame *f);
#endif
