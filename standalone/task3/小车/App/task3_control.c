#include "task3_control.h"
#include "task3_config.h"
#include <string.h>

bool Task3_Active(const Task3Control *c)
{
  return c->state >= TASK3_PREP && c->state <= TASK3_SETTLE;
}

bool Task3_Accepts(const Task3Control *c,const Task3Frame *f)
{
  return c->state >= TASK3_WAIT && c->state <= TASK3_SETTLE &&
         f->mode == TASK3_SCAN_MODE && f->shape == TASK3_SHAPE;
}

static bool halt(Task3Control *c)
{
  c->forward_rpm = 0;
  c->command_seen = false;
  return c->io.stop();
}

void Task3_Init(Task3Control *c,Task3IO io)
{
  memset(c,0,sizeof(*c));
  c->io = io;
}

void Task3_Fault(Task3Control *c,Task3Error error,uint32_t now)
{
  (void)now;
  if(c->state == TASK3_FAULT)return;
  c->state = TASK3_FAULT;
  c->error = error;
  c->valid = false;
  (void)halt(c);
  (void)c->io.camera(0U,0U);
}

void Task3_Stop(Task3Control *c,uint32_t now)
{
  if(c->state == TASK3_FAULT)return;
  c->state = TASK3_STOPPED;
  c->valid = false;
  if(!halt(c) || !c->io.camera(0U,0U))Task3_Fault(c,TASK3_ERR_IO,now);
}

bool Task3_Start(Task3Control *c,uint32_t now)
{
  if(c->state != TASK3_IDLE)return false;
  c->state = TASK3_PREP;
  c->started = now;
  if(!halt(c) || !c->io.prepare()){
    Task3_Fault(c,TASK3_ERR_PREP,now);
    return false;
  }
  return true;
}

void Task3_Prepared(Task3Control *c,uint32_t now)
{
  if(c->state != TASK3_PREP)return;
  if(!halt(c) || !c->io.camera(TASK3_SCAN_MODE,TASK3_SHAPE) || !c->io.camera(TASK3_CAMERA_OK,0U)){
    Task3_Fault(c,TASK3_ERR_IO,now);
    return;
  }
  c->state = TASK3_WAIT;
  c->prepared = c->wait_since = now;
}

static void wait_stopped(Task3Control *c,uint32_t now)
{
  if(c->valid || c->state == TASK3_SEARCH)c->wait_since = now;
  c->valid = false;
  c->braking = c->target_seen;
  c->stable_frames = 0U;
  c->dx = c->dy = 0;
  c->state = TASK3_WAIT;
  if(!halt(c))Task3_Fault(c,TASK3_ERR_IO,now);
}

void Task3_Invalidate(Task3Control *c,uint32_t now)
{
  if(c->state < TASK3_WAIT || c->state > TASK3_SETTLE)return;
  c->scan_ready = false;
  wait_stopped(c,now);
}

void Task3_Report(Task3Control *c,const Task3Frame *f,uint32_t received,uint32_t now)
{
  if(f->mode == 1U){c->qr_seen = true;return;}
  if(!Task3_Accepts(c,f))return;
  if(now-received > TASK3_FRAME_AGE_MS){Task3_Invalidate(c,now);return;}
  if((!c->result_seen && now-c->prepared >= TASK3_START_WAIT_MS) ||
     (c->result_seen && received-c->last_result >= TASK3_RX_TIMEOUT_MS)){
    Task3_Fault(c,TASK3_ERR_CAMERA,now);
    return;
  }
  ++c->frames;
  c->last_result = received;
  c->result_seen = true;
  if(!f->valid){
    /* B0/S1 permits constant-speed search, even on an empty frame. */
    c->scan_ready = f->slot == 1U && !c->target_seen;
    if(!c->scan_ready)wait_stopped(c,now);
    return;
  }
  c->scan_ready = false;
  if(f->slot){
    if(c->slot && c->slot != f->slot){Task3_Fault(c,TASK3_ERR_SLOT,now);return;}
    c->slot = f->slot;
  }
  if(!c->target_seen){
    c->target_seen = true;
    c->wait_since = now;
    if(c->state == TASK3_SEARCH){
      c->state = TASK3_APPROACH;
      c->command_seen = false; /* Issue the reduced setpoint immediately. */
    }else{
      wait_stopped(c,now);
      if(c->state == TASK3_FAULT)return;
    }
  }
  c->dx = f->dx;
  c->dy = f->dy;
  if(c->state == TASK3_APPROACH){
    if((int32_t)f->dx*TASK3_CHASSIS_X_SIGN > TASK3_APPROACH_BRAKE_PX){
      c->valid = true;
      return;
    }
    wait_stopped(c,now);
    return;
  }
  if(!f->slot){wait_stopped(c,now);return;}
  if(c->braking){
    if(!c->io.stationary())return;
    c->braking = false;
  }
  c->valid = true;
  if(c->dx < -TASK3_TOL_PX || c->dx > TASK3_TOL_PX){
    c->stable_frames = 0U;
    c->state = TASK3_TRACK;
    return;
  }
  if(c->state != TASK3_SETTLE){
    c->state = TASK3_SETTLE;
    c->stable_since = received;
    if(!halt(c)){Task3_Fault(c,TASK3_ERR_IO,now);return;}
  }
  if(c->stable_frames < 255U)++c->stable_frames;
  if(c->stable_frames >= TASK3_STABLE_FRAMES && received-c->stable_since >= TASK3_STABLE_MS &&
     c->io.stationary()){
    if(!c->io.camera(0U,0U)){Task3_Fault(c,TASK3_ERR_IO,now);return;}
    c->state = TASK3_DONE;
  }
}

static int16_t align_speed(int16_t dx)
{
  int32_t signed_error = (int32_t)dx * TASK3_CHASSIS_X_SIGN;
  int32_t speed = signed_error * TASK3_X_RPM_PER_100PX / 100L;
  if(!speed)return signed_error < 0 ? -1 : 1;
  if(speed > TASK3_ALIGN_MAX_RPM)return TASK3_ALIGN_MAX_RPM;
  if(speed < -TASK3_ALIGN_MAX_RPM)return -TASK3_ALIGN_MAX_RPM;
  return (int16_t)speed;
}

void Task3_Update(Task3Control *c,uint32_t now)
{
  int16_t forward;
  if(!Task3_Active(c))return;
  if(now-c->started >= TASK3_TASK_TIMEOUT_MS){Task3_Fault(c,TASK3_ERR_TIMEOUT,now);return;}
  if(c->state == TASK3_PREP){
    if(now-c->started >= TASK3_PREP_TIMEOUT_MS)Task3_Fault(c,TASK3_ERR_PREP,now);
    return;
  }
  if((!c->result_seen && now-c->prepared >= TASK3_START_WAIT_MS) ||
     (c->result_seen && now-c->last_result >= TASK3_RX_TIMEOUT_MS)){
    Task3_Fault(c,TASK3_ERR_CAMERA,now);
    return;
  }
  if(!c->target_seen && now-c->prepared >= TASK3_NO_TARGET_MS){
    Task3_Fault(c,TASK3_ERR_NO_TARGET,now);
    return;
  }
  if(c->target_seen && !c->valid && now-c->wait_since >= TASK3_LOST_WAIT_MS){
    Task3_Fault(c,c->slot ? TASK3_ERR_NO_TARGET : TASK3_ERR_SLOT,now);
    return;
  }
  if(c->state == TASK3_APPROACH && c->valid)forward = TASK3_APPROACH_RPM;
  else if(c->state == TASK3_TRACK && c->valid)forward = align_speed(c->dx);
  else if(c->scan_ready && !c->target_seen){
    if(!c->command_seen && !c->io.stationary())return;
    c->state = TASK3_SEARCH;
    forward = TASK3_SEARCH_RPM;
  }else return;
  if(!TASK3_SCAN_MAX_MM){
    Task3_Fault(c,TASK3_ERR_SET_DISTANCE,now);
  }else{
    if(c->command_seen && now-c->last_command < TASK3_COMMAND_MS)return;
    if(!c->io.drive(forward)){Task3_Fault(c,TASK3_ERR_IO,now);return;}
    c->forward_rpm = forward;
    c->last_command = now;
    c->command_seen = true;
  }
}
