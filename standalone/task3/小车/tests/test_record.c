#include "arm_record.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint32_t now_ms;static unsigned releases,reads,sends;static uint8_t read_error;static bool release_fails;
static uint8_t sent[RP_FRAME_MAX];static size_t sent_len;static FILE *wire;
uint32_t RecordIO_Now(void) { return now_ms; }
bool RecordIO_Send(const uint8_t *bytes,size_t n)
{
  memcpy(sent,bytes,n);sent_len=n;++sends;
  if(wire) assert(fwrite(bytes,1,n,wire)==n);
  return true;
}
bool RecordIO_Release(void) { ++releases;return !release_fails; }
uint8_t RecordIO_Read(uint8_t axis,int64_t *position,uint32_t *tick,uint8_t *flags)
{
  static const int64_t base[]={1000,-2000,3000};
  ++reads;now_ms+=3U;*tick=now_ms;*flags=0;
  *position=base[axis-1U]+(now_ms>3000U?(int64_t)axis*65536LL:0LL);
  return axis==2U?read_error:0U;
}
static RPFrame decode(void)
{
  RPParser p={0};RPFrame f={0};size_t i;bool got=false;
  for(i=0;i<sent_len;i++) if(RP_Push(&p,sent[i],&f)) got=true;
  assert(got);return f;
}
static void ready(uint32_t session)
{ RPFrame f={0};f.type='R';f.session=session;ArmRecord_OnFrame(&f); }
static void ack(void)
{
  RPFrame f=decode(),a={0};a.type='A';a.session=f.session;a.sequence=f.sequence;
  a.length=5U;a.payload[0]=f.type;
  RP_Put32(a.payload+1U,f.type=='D'?f.sequence+1U:ArmRecord_Status()->rows);
  ArmRecord_OnFrame(&a);
}
static void setup(uint32_t offer)
{
  now_ms=0U;read_error=0U;ArmRecord_Init(true);
  ArmRecord_Press();assert(ArmRecord_Status()->state==REC_ZERO);
  ArmRecord_Press();assert(ArmRecord_Status()->zero_valid);
  ready(offer);ArmRecord_Press();assert(ArmRecord_Status()->state==REC_STARTING);
}
static void protocol_tests(void)
{
  RPFrame f={0},out;RPParser p={0};uint8_t bytes[RP_FRAME_MAX];size_t n,i;
  assert(RP_Crc((const uint8_t *)"123456789",9)==0x29B1);
  f.type='D';f.length=46;f.session=0x12345678;f.sequence=7;
  RP_Put64(f.payload+16,-1234567890123LL);n=RP_Encode(&f,bytes,sizeof(bytes));assert(n==62);
  assert(RP_Encode(&f,bytes,4)==0);
  for(i=0;i<1000;i++) assert(!RP_Push(&p,0xAA,&out));
  for(i=0;i<n;i++) { bool got=RP_Push(&p,bytes[i],&out);assert(got==(i==n-1)); }
  assert(out.session==f.session && out.sequence==7 && !memcmp(out.payload,f.payload,46));
  bytes[20]^=1;
  for(i=0;i<n;i++) assert(!RP_Push(&p,bytes[i],&out));
  bytes[20]^=1;
  for(i=0;i<n;i++) { bool got=RP_Push(&p,bytes[i],&out);if(i==n-1) assert(got); }
}
int main(int argc,char **argv)
{
  unsigned before,i;RPFrame original,bad;
  protocol_tests();now_ms=0;ArmRecord_Init(false);ArmRecord_Press();assert(releases==0);
  ArmRecord_Init(true);ArmRecord_Press();ArmRecord_Press();ArmRecord_Press();
  assert(ArmRecord_Status()->state==REC_READY && ArmRecord_Status()->error==4);
  assert(argc==2);wire=fopen(argv[1],"wb");assert(wire);
  setup(123);original=decode();assert(original.type=='S');
  now_ms+=201;ArmRecord_Update();assert(decode().session==original.session);assert(sends>=2);
  bad=(RPFrame){0};bad.type='A';bad.length=5;bad.session=999;bad.payload[0]='S';
  ArmRecord_OnFrame(&bad);assert(ArmRecord_Status()->state==REC_STARTING);
  ack();assert(ArmRecord_Status()->state==REC_COUNTDOWN);
  before=reads;now_ms=3000;ArmRecord_Update();assert(reads==before);
  now_ms=3300;ArmRecord_Update();assert(ArmRecord_Status()->state==REC_RECORDING);
  assert(decode().type=='D' && decode().sequence==0);
  now_ms+=201;ArmRecord_Update();assert(decode().sequence==0);ack();
  for(i=1;i<10;i++) {
    now_ms+=50;read_error=(i==4?3U:0U);ArmRecord_Update();
    assert(decode().type=='D' && decode().sequence==i);ack();
  }
  ArmRecord_Press();assert(ArmRecord_Status()->state==REC_STOPPING);
  original=decode();assert(original.type=='E' && original.sequence==10);
  now_ms+=201;ArmRecord_Update();ack();assert(ArmRecord_Status()->state==REC_SAVED);
  assert(ArmRecord_Status()->rows==10);fclose(wire);wire=NULL;
  /* End ACK lost: still saving; mismatched count must never show SAVED. */
  setup(124);ack();now_ms=4000;ArmRecord_Update();ack();ArmRecord_Press();
  bad=decode();bad.type='A';bad.length=5;bad.payload[0]='E';RP_Put32(bad.payload+1,99);
  ArmRecord_OnFrame(&bad);assert(ArmRecord_Status()->state==REC_FAULT);
  /* No destination acknowledgment: bounded failure, no hand release retry. */
  setup(125);before=releases;now_ms=6000;ArmRecord_Update();
  assert(ArmRecord_Status()->state==REC_FAULT && releases==before);
  /* Stop while a data record is in flight: commit that row before closing. */
  setup(126);ack();now_ms=4000;ArmRecord_Update();ArmRecord_Press();
  assert(ArmRecord_Status()->state==REC_RECORDING);ack();assert(decode().type=='E');ack();
  assert(ArmRecord_Status()->state==REC_SAVED);
  /* Three consecutive bad reads are logged and finish as an error. */
  setup(127);ack();now_ms=4000;read_error=3;
  for(i=0;i<3;i++) { ArmRecord_Update();ack();now_ms+=50; }
  assert(ArmRecord_Status()->state==REC_STOPPING);ack();assert(ArmRecord_Status()->state==REC_FAULT);
  /* Ten-minute bound finalizes, rather than filling storage forever. */
  setup(128);ack();now_ms=4000;ArmRecord_Update();ack();
  now_ms+=RECORD_MAX_MS;ArmRecord_Update();assert(decode().type=='E');ack();
  assert(ArmRecord_Status()->state==REC_SAVED && ArmRecord_Status()->end_reason==1);
  /* Button held/debounced is tested by the existing driver; countdown cancel is explicit. */
  setup(129);ack();ArmRecord_Press();assert(decode().type=='E');ack();
  assert(ArmRecord_Status()->state==REC_SAVED && ArmRecord_Status()->rows==0);
  {int64_t base[3]={123,-456,789};
   now_ms=0;before=releases;assert(ArmRecord_FromAlignedBase(base));
   assert(ArmRecord_Status()->state==REC_READY && releases==before);
   ready(200);ArmRecord_Press();assert(releases==before);
   now_ms=6000;ArmRecord_Update();assert(ArmRecord_Status()->state==REC_FAULT && releases==before);
   assert(ArmRecord_FromAlignedBase(base));ready(201);ArmRecord_Press();ack();
   assert(releases==before+1U && ArmRecord_Status()->state==REC_COUNTDOWN && !memcmp(ArmRecord_Status()->base,base,sizeof(base)));
   assert(ArmRecord_FromAlignedBase(base));ready(202);ArmRecord_Press();ArmRecord_Press();before=releases;ack();
   assert(releases==before && decode().type=='E');ack();assert(ArmRecord_Status()->state==REC_SAVED);
   assert(ArmRecord_FromAlignedBase(base));ready(203);ArmRecord_Press();release_fails=true;ack();
   assert(decode().type=='E' && ArmRecord_Status()->state==REC_STOPPING);ack();
   assert(ArmRecord_Status()->state==REC_FAULT && ArmRecord_Status()->error==2U);
  }
  puts("protocol + record state/timeout/retry/zero/stop tests PASS");return 0;
}
