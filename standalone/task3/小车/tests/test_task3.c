#include "task3_control.h"
#include "task3_config.h"
#include <assert.h>
#include <stdio.h>

static bool still = true;
static int16_t rpm;
static unsigned stops, moves, commands;
static bool prep(void){return true;}
static bool camera(uint8_t cmd,uint8_t arg)
{
  if(commands==0U){assert(cmd==TASK3_SCAN_MODE && arg==TASK3_SHAPE);}
  else if(commands==1U){assert(cmd==TASK3_CAMERA_OK && arg==0U);}
  else {assert(cmd==0U && arg==0U);}
  ++commands;
  return true;
}
static bool stop(void){++stops;rpm=0;return true;}
static bool drive(int16_t forward){++moves;rpm=forward;return true;}
static bool stationary(void){return still;}
static void setup(Task3Control *c)
{
  Task3IO io={prep,camera,stop,drive,stationary};
  commands=stops=moves=0;
  rpm=0;
  still=true;
  Task3_Init(c,io);
  assert(Task3_Start(c,0));
  Task3_Prepared(c,100);
  assert(commands==2U);
}
static void report(Task3Control *c,uint32_t now,uint8_t valid,uint16_t slot,int16_t dx,int16_t dy)
{
  Task3Frame f={TASK3_SCAN_MODE,TASK3_SHAPE,valid,valid?90U:0U,dx,dy,slot};
  Task3_Report(c,&f,now,now);
}
int main(void)
{
  Task3Control c;
  setup(&c);
  report(&c,150,0,0,0,0);
  Task3_Update(&c,150);
  assert(!moves);
  report(&c,200,0,1,0,0);
  Task3_Update(&c,200);
#if !TASK3_SCAN_MAX_MM
  assert(!moves && c.error==TASK3_ERR_SET_DISTANCE);
#else
  assert(c.state==TASK3_SEARCH && rpm==TASK3_SEARCH_RPM);
  report(&c,230,0,0,0,0);
  assert(c.state==TASK3_WAIT && rpm==0);
  report(&c,260,0,1,0,0);
  Task3_Update(&c,260);
  assert(rpm>0);
  still=false;
  report(&c,300,1,0,12,70);
  assert(c.target_seen && rpm==0 && !c.slot);
  report(&c,350,1,3,-30,70);
  Task3_Update(&c,350);
  assert(rpm==0 && c.slot==3 && c.braking);
  still=true;
  report(&c,400,1,3,-30,70);
  Task3_Update(&c,400);
  assert(rpm<0 && c.state==TASK3_TRACK);
  report(&c,440,0,1,0,0);
  Task3_Update(&c,440);
  assert(rpm==0 && c.slot==3 && c.state==TASK3_WAIT);
  for(uint32_t now=500;now<=800;now+=100){
    report(&c,now,1,3,0,70);
    Task3_Update(&c,now);
  }
  assert(c.state==TASK3_DONE && c.slot==3 && rpm==0);
  setup(&c);
  report(&c,150,0,1,0,0); /* A healthy empty frame permits motion. */
  Task3_Update(&c,150);
  report(&c,250,0,1,0,0); /* A different shape uses the same heartbeat. */
  Task3_Update(&c,250);
  assert(c.state==TASK3_SEARCH && rpm==TASK3_SEARCH_RPM);
  report(&c,270,1,3,95,20);
  Task3_Update(&c,270);
  assert(c.state==TASK3_APPROACH && rpm==TASK3_APPROACH_RPM && c.slot==3);
  report(&c,350,1,3,35,20);
  Task3_Update(&c,350);
  assert(c.state==TASK3_APPROACH && rpm==TASK3_APPROACH_RPM);
  still=false;
  report(&c,400,1,3,12,20);
  Task3_Update(&c,400);
  assert(c.state==TASK3_WAIT && rpm==0 && c.braking);
  report(&c,450,1,3,8,20);
  Task3_Update(&c,450);
  assert(rpm==0);
  still=true;
  report(&c,500,1,3,8,20);
  Task3_Update(&c,500);
  assert(c.state==TASK3_TRACK && rpm>0 && rpm<=TASK3_ALIGN_MAX_RPM);
  setup(&c);
  report(&c,150,1,1,-30,20);
  Task3_Update(&c,150);
  assert(c.state==TASK3_TRACK && rpm<0);
  setup(&c);
  report(&c,200,1,2,0,0);
  report(&c,240,1,3,0,0);
  assert(c.error==TASK3_ERR_SLOT && c.slot==2);
  setup(&c);
  report(&c,200,0,1,0,0);
  Task3_Update(&c,200);
  Task3_Update(&c,700);
  assert(c.error==TASK3_ERR_CAMERA && rpm==0);
#endif
  puts("PASS: scan enable, braking, slot latch, X-only alignment and camera timeout");
  return 0;
}
