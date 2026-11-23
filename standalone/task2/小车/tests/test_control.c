#include "target_control.h"
#include "target_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static unsigned preps,stops,moves[3],requests,cam_stops;
static uint8_t requested[64];static int32_t delta[3];static bool io_ok=true;
static bool prep(void){++preps;return io_ok;}
static bool cam(uint8_t color){if(color){if(requests<64)requested[requests]=color;++requests;}else ++cam_stops;return io_ok;}
static bool stop(void){++stops;return io_ok;}
static bool move(uint8_t axis,int32_t d){assert(axis==1||axis==2);++moves[axis-1];delta[axis-1]=d;return io_ok;}
static unsigned pairs;static int16_t pair_rpm[2];
static bool track(int16_t x,int16_t y){++pairs;pair_rpm[0]=x;pair_rpm[1]=y;return io_ok;}
static TargetFrame frame(uint8_t color,int16_t dx,int16_t dy)
{TargetFrame f={0};f.color=color;f.found=1;f.score=90;f.size=80;f.dx=dx;f.dy=dy;return f;}
static void report(TargetControl *c,TargetFrame f,uint32_t t)
{Target_Update(c,t);Target_Report(c,&f,t,t);Target_Update(c,t);}
static uint32_t tracking(TargetControl *c)
{
  const int64_t p[3]={123456,234567,345678};TargetIO io={prep,cam,stop,move,NULL};TargetFrame f=frame(3,80,80);
  preps=stops=requests=cam_stops=0;memset(moves,0,sizeof(moves));io_ok=true;
  Target_Init(c,io);assert(c->state==TARGET_IDLE && !preps && !stops);
  assert(Target_Start(c,1));Target_Report(c,&f,10,10);assert(!moves[0] && !requests);
  Target_Prepared(c,p,20);Target_Update(c,220);assert(c->state==TARGET_TRACK && requested[0]==3);
  return 500;
}
static void test_continuous_visual(void)
{
  TargetControl c;uint32_t t=tracking(&c);TargetFrame f=frame(3,-29,63);unsigned i,old_cam=cam_stops;
  /* Replay persistent POS14.72/GOAL14.32 mismatch, missing/disabled feedback,
   * no motor arrival and old pending bits. None may gate new visual reports. */
  c.motion_pending[0]=c.motion_pending[1]=true;
  c.motion_goal[0]=c.anchor[0]+1432LL*65536LL/36000LL;
  for(i=0;i<30;i++){
    uint32_t now=t+120*i;
    Target_Feedback(&c,1,true,c.anchor[0]+1472LL*65536LL/36000LL,1,now);
    Target_Feedback(&c,2,false,0,0,now);Target_Feedback(&c,3,true,c.anchor[2],0,now);
    report(&c,f,now);
  }
  assert(c.state==TARGET_TRACK && c.error==TARGET_OK && moves[0]==30 && moves[1]==30);
  assert(delta[0]>0 && delta[1]<0 && !moves[2] && cam_stops==old_cam);
  Target_Feedback(&c,1,true,c.anchor[0]+4LL*65536LL,1,t+3600);
  report(&c,f,t+3600);assert(c.error==TARGET_OK && moves[0]==31); /* no tracking angle limit */
  puts("PASS persistent field residual/no feedback/no arrival/old pending: continuous M1/M2 writes, no E4/E6/E9, camera live");
}
static void test_axes_and_loss(void)
{
  TargetControl c;uint32_t t=tracking(&c);unsigned old_stops,before,old_cam;
  TargetFrame f=frame(3,80,80);report(&c,f,t);assert(delta[0]<0 && delta[1]<0);
  f.dx=0;report(&c,f,t+120);assert(moves[0]==1 && moves[1]==2);
  old_stops=stops;report(&c,f,t+240);assert(moves[0]==1 && moves[1]==3 && stops==old_stops);
  before=moves[1];old_cam=cam_stops;
  Target_Update(&c,t+539);assert(stops==old_stops);
  Target_Update(&c,t+540);assert(stops==old_stops+1 && c.stopping && cam_stops==old_cam);
  report(&c,f,t+550);assert(moves[1]==before+1); /* immediate fresh reacquisition, no stop gate */
  f.dx=-80;f.dy=0;report(&c,f,t+670);assert(delta[0]>0 && moves[1]==before+1);
  Target_Stop(&c,t+700);assert(c.state==TARGET_STOPPED && cam_stops==old_cam+1);
  puts("PASS DX/M1 DY/M2 signs, X deadband permits repeated Y,300ms loss stop, fresh resume without motor confirmations, manual stop");
}
static void test_sequence(void)
{
  TargetControl c;uint32_t t=tracking(&c);unsigned i,old_cam=cam_stops,before;
  TargetFrame f=frame(3,0,0);
  for(i=0;i<4;i++){report(&c,f,t);t+=50;assert(c.state==TARGET_TRACK);}
  report(&c,f,t);assert(c.state==TARGET_VERIFY && cam_stops==old_cam && c.color==3);
  before=moves[0];f=frame(3,80,80);report(&c,f,t+20);assert(c.state==TARGET_VERIFY && moves[0]==before);
  Target_Feedback(&c,1,true,1000,1,t+50);Target_Update(&c,t+50);assert(c.state==TARGET_VERIFY);
  Target_Feedback(&c,1,true,1200,1,t+100);Target_Update(&c,t+100);assert(c.state==TARGET_VERIFY); /* still moving */
  Target_Feedback(&c,1,true,1205,1,t+200);Target_Update(&c,t+200);assert(c.state==TARGET_VERIFY);
  Target_Feedback(&c,1,true,1203,1,t+300);Target_Update(&c,t+300);
  assert(c.state==TARGET_DONE && requests==1 && requested[0]==3 && cam_stops==old_cam+1 && Target_Stopped(&c,t+300));
  for(i=0;i<100;i++){f=frame((uint8_t)(i%3+1),80,80);report(&c,f,t+400+i*100);}
  assert(c.state==TARGET_DONE && c.color==3 && requests==1 && cam_stops==old_cam+1 && moves[0]==before && !moves[1]);
  puts("PASS single blue: stable visual -> stop M1/M2 -> fresh stationary M1 samples -> camera STOP -> latched DONE, no red/green or search");
}
static void test_rejection(void)
{
  TargetControl c;uint32_t t=tracking(&c);TargetFrame f=frame(3,0,0);unsigned i,old_cam=cam_stops;
  report(&c,f,t);for(i=0;i<100;i++){Target_Report(&c,&f,t,t);Target_Update(&c,t);}assert(c.stable_count==1);
  f.color=1;report(&c,f,t+50);assert(!c.stable_count && !moves[0]);
  f.color=3;f.score=1;report(&c,f,t+100);assert(!c.stable_count);
  f.score=90;Target_Report(&c,&f,t+150,t+250);assert(!c.stable_count && cam_stops==old_cam);
  f.dx=80;io_ok=false;report(&c,f,t+300);assert(c.error==TARGET_ERR_IO && c.state==TARGET_FAULT && cam_stops==old_cam);io_ok=true;
  puts("PASS stale/wrong-color/score/duplicate reports never align; real TX error remains explicit and does not reset camera");
}
static void test_search(void)
{
  TargetControl c;uint32_t t=tracking(&c);TargetFrame f={0};unsigned i,old_cam=cam_stops,before;
  f.color=3;report(&c,f,t);report(&c,f,t+50);report(&c,f,t+100);assert(c.state==TARGET_SEARCH);
  for(i=1;i<400 && !c.search_exhausted;i++)report(&c,f,t+100+120*i);
  assert(c.search_exhausted && c.state==TARGET_TRACK && c.error==TARGET_OK && moves[0]<400 && !moves[1] && cam_stops==old_cam);
  t+=100+120*i;before=moves[0];f=frame(3,-29,63);report(&c,f,t);
  assert(c.state==TARGET_TRACK && moves[0]>before && moves[1]>0 && !c.search_exhausted);
  puts("PASS bounded search without encoder/ACK; exhaust holds with camera live, target appearance resumes direct tracking");
}
static void test_parser(void)
{
  TargetParser p;TargetFrame f;uint8_t b[14]={0xA3,0xB3,3,3,1,90,0xF6,0xFF,20,0,80,0,0,0xC3};unsigned i,n;int r;
  for(i=2;i<12;i++){b[12]=(uint8_t)(b[12]+b[i]);}TargetParser_Reset(&p);
  for(n=0;n<30;n++){for(i=0;i<14;i++){r=TargetParser_Byte(&p,b[i],n*50+i,&f);assert(r==(i==13?1:0));}assert(f.dx==-10 && f.dy==20);}
  b[12]^=1;for(i=0;i<14;i++){r=TargetParser_Byte(&p,b[i],3000+i,&f);}assert(r==-1);
  puts("PASS real signed MODE3 parser, split/concat/checksum");
}
static void test_loss_after_acquisition(void)
{
  TargetControl c;uint32_t t=tracking(&c);TargetFrame f=frame(3,16,23);unsigned before;
  report(&c,f,t);before=moves[0];memset(&f,0,sizeof(f));f.color=3;
  report(&c,f,t+50);report(&c,f,t+100);report(&c,f,t+150);
  report(&c,f,t+350);report(&c,f,t+500);
  assert(c.state==TARGET_TRACK && moves[0]==before && c.stopping);
  puts("PASS acquired target lost: no autonomous scan or sustained left movement");
}
static void test_synchronous_speed(void)
{
  TargetControl c;uint32_t t=tracking(&c);TargetFrame f=frame(3,159,119);unsigned before;
  c.io.track=track;pairs=0;report(&c,f,t);
  assert(pairs==1 && pair_rpm[0]==-25 && pair_rpm[1]==-25 && !moves[0] && !moves[1]);
  f.dx=16;f.dy=23;report(&c,f,t+40);assert(pair_rpm[0]==-6 && pair_rpm[1]==-5);
  before=stops;f.dx=0;report(&c,f,t+80);assert(pair_rpm[0]==0 && pair_rpm[1]==-5 && stops==before);
  f.dx=20;f.dy=-23;report(&c,f,t+120);assert(pair_rpm[0]==-8 && pair_rpm[1]==0);
  report(&c,f,t+160);assert(pair_rpm[1]==5); /* reversal requires fresh confirmation */
  memset(&f,0,sizeof(f));f.color=3;before=stops;
  report(&c,f,t+210);assert(stops==before && !c.stopping); /* one lost frame is not stop/start */
  report(&c,f,t+270);assert(stops==before+1 && c.stopping);
  before=pairs;report(&c,f,t+500);assert(pairs==before && c.state==TARGET_TRACK);
  f=frame(3,16,23);report(&c,f,t+540);assert(pairs==before+1 && pair_rpm[0]<0 && pair_rpm[1]<0);
  Target_Update(&c,t+840);assert(c.stopping && c.speed_rpm[0]==0 && c.speed_rpm[1]==0);
  report(&c,f,t+900);io_ok=false;report(&c,f,t+940);assert(c.state==TARGET_FAULT);io_ok=true;
  puts("PASS paired25RPM: continuous XY,40ms refresh, near-center slowdown, Y continues at X zero, reversal confirmation, brief dropout bridge and300ms silence stop");
}
int main(void){test_synchronous_speed();test_loss_after_acquisition();test_continuous_visual();test_axes_and_loss();test_sequence();test_rejection();test_search();test_parser();puts("ALL VISUAL-DIRECT TESTS PASS");return 0;}
