#include "arm_record.h"
#include <string.h>
static ArmRecordStatus st;
static RPFrame pending;
static uint8_t packet[RP_FRAME_MAX], bad_samples;
static size_t packet_length;
static uint32_t pending_since,last_send,last_sample,ready_tick,offer,next_seq,last_idle;
static uint8_t idle_axis;
static bool awaiting,stop_requested,have_offer,defer_release;

static void fail(uint8_t error)
{ st.error=error;st.state=REC_FAULT;awaiting=false; }
static void send_pending(void)
{ (void)RecordIO_Send(packet,packet_length);last_send=RecordIO_Now(); }
static void queue(uint8_t type,uint16_t length,uint32_t sequence)
{
  pending.type=type;pending.length=length;pending.session=st.session;pending.sequence=sequence;
  packet_length=RP_Encode(&pending,packet,sizeof(packet));
  awaiting=true;pending_since=RecordIO_Now();send_pending();
}
static void end_record(uint8_t reason)
{
  st.elapsed_ms=RecordIO_Now()-st.started_ms;st.end_reason=reason;
  RP_Put32(pending.payload,st.elapsed_ms);RP_Put32(pending.payload+4U,next_seq);
  pending.payload[8]=reason;st.state=REC_STOPPING;queue('E',9U,next_seq);
}
void ArmRecord_Init(bool boot_ok)
{
  memset(&st,0,sizeof(st));memset(&pending,0,sizeof(pending));
  st.state=boot_ok?REC_SUPPORT:REC_FAULT;st.error=boot_ok?0U:1U;
  awaiting=stop_requested=have_offer=defer_release=false;bad_samples=0U;next_seq=0U;offer=0U;
  idle_axis=0U;last_idle=RecordIO_Now();
  st.read_status[0]=st.read_status[1]=st.read_status[2]=2U;
}
bool ArmRecord_FromAlignedBase(const int64_t base[3])
{
  if(!base)return false;
  ArmRecord_Init(true);memcpy(st.base,base,sizeof(st.base));st.zero_valid=true;
  st.state=REC_READY;defer_release=true;return true;
}
void ArmRecord_Abort(uint8_t error){fail(error);}
const ArmRecordStatus *ArmRecord_Status(void) { return &st; }
void ArmRecord_Press(void)
{
  uint8_t i;
  if(st.state==REC_SUPPORT) {
    if(!RecordIO_Release()) { fail(2U);return; }
    st.state=REC_ZERO;
  } else if(st.state==REC_ZERO) {
    for(i=0U;i<3U;i++) {
      st.read_status[i]=RecordIO_Read((uint8_t)(i+1U),&st.position[i],&st.sampled_ms[i],&st.flags[i]);
      if(st.read_status[i]!=0U || (st.flags[i]&1U)!=0U) { st.error=3U;return; }
    }
    memcpy(st.base,st.position,sizeof(st.base));st.zero_valid=true;st.error=0U;st.state=REC_READY;
  } else if(st.state==REC_READY || st.state==REC_SAVED) {
    if(!have_offer || RecordIO_Now()-ready_tick>2000U || offer==st.session) { st.error=4U;return; }
    st.session=offer;st.rows=0U;next_seq=0U;bad_samples=0U;stop_requested=false;st.end_reason=0U;
    st.error=0U;st.state=REC_STARTING;
    for(i=0U;i<3U;i++) RP_Put64(pending.payload+i*8U,st.base[i]);
    pending.payload[24]=(uint8_t)RECORD_PERIOD_MS;pending.payload[25]=(uint8_t)(RECORD_PERIOD_MS>>8U);
    queue('S',26U,0U);
  } else if(st.state==REC_RECORDING || st.state==REC_COUNTDOWN || st.state==REC_STARTING) {
    stop_requested=true;
    if(st.state==REC_COUNTDOWN) { st.started_ms=RecordIO_Now();end_record(3U); }
    else if(!awaiting) end_record(0U);
  }
}
void ArmRecord_OnFrame(const RPFrame *f)
{
  if(!f) return;
  if(f->type=='R' && f->length==0U && f->session!=0U) {
    ready_tick=RecordIO_Now();offer=f->session;have_offer=true;return;
  }
  if(!awaiting || f->session!=st.session) return;
  if(f->type=='F' && f->length==1U) { fail((uint8_t)(20U+f->payload[0]));return; }
  if(f->type!='A' || f->length!=5U || f->sequence!=pending.sequence ||
     f->payload[0]!=pending.type) return;
  if(RP_Get32(f->payload+1U)!=(pending.type=='D'?pending.sequence+1U:st.rows)) { fail(6U);return; }
  awaiting=false;
  if(pending.type=='S') {
    if(stop_requested){st.started_ms=RecordIO_Now();end_record(3U);return;}
    if(defer_release){
      defer_release=false;
      if(!RecordIO_Release()){st.error=2U;st.started_ms=RecordIO_Now();end_record(2U);return;}
    }
    st.state=REC_COUNTDOWN;st.countdown_ms=RecordIO_Now();
  }
  else if(pending.type=='D') {
    ++st.rows;
    if(stop_requested || bad_samples>=3U) end_record(bad_samples>=3U?2U:0U);
  } else if(pending.type=='E') {
    st.state=st.end_reason==2U?REC_FAULT:REC_SAVED;
    if(st.end_reason==2U && !st.error) st.error=7U;
    have_offer=false;st.logger_ready=false;
  }
}
void ArmRecord_Update(void)
{
  uint32_t now=RecordIO_Now();uint8_t i;bool valid=true;
  st.logger_ready=have_offer && now-ready_tick<=2000U && offer!=st.session;
  if((st.state==REC_ZERO || st.state==REC_READY || st.state==REC_SAVED) && now-last_idle>=30U) {
    st.read_status[idle_axis]=RecordIO_Read((uint8_t)(idle_axis+1U),&st.position[idle_axis],
      &st.sampled_ms[idle_axis],&st.flags[idle_axis]);
    idle_axis=(uint8_t)((idle_axis+1U)%3U);last_idle=RecordIO_Now();
  }
  if(awaiting) {
    if(now-pending_since>(pending.type=='D'?1500U:5000U)) { fail(5U);return; }
    if(now-last_send>=200U) send_pending();
    return;
  }
  if(st.state==REC_COUNTDOWN) {
    if(now-st.countdown_ms<3000U) return;
    st.started_ms=now;last_sample=now-RECORD_PERIOD_MS;st.state=REC_RECORDING;
  }
  if(st.state!=REC_RECORDING) return;
  st.elapsed_ms=now-st.started_ms;
  if(st.elapsed_ms>=RECORD_MAX_MS) { end_record(1U);return; }
  if(now-last_sample<RECORD_PERIOD_MS) return;
  last_sample=now;RP_Put32(pending.payload,now-st.started_ms);
  for(i=0U;i<3U;i++) {
    int64_t position=0;uint32_t tick=now;uint8_t flags=0U;
    st.read_status[i]=RecordIO_Read((uint8_t)(i+1U),&position,&tick,&flags);
    st.position[i]=position;st.sampled_ms[i]=tick;st.flags[i]=flags;
    RP_Put32(pending.payload+4U+i*4U,tick-st.started_ms);
    RP_Put64(pending.payload+16U+i*8U,position);
    pending.payload[40U+i]=st.read_status[i];pending.payload[43U+i]=flags;
    if(st.read_status[i]!=0U || (flags&1U)!=0U) valid=false;
  }
  bad_samples=valid?0U:(uint8_t)(bad_samples+1U);
  queue('D',46U,next_seq++);
}
