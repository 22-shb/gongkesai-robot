#include "record_protocol.h"
#include <string.h>
void RP_Put32(uint8_t *p, uint32_t n)
{ uint8_t i; for(i=0U;i<4U;i++) p[i]=(uint8_t)(n>>(8U*i)); }
uint32_t RP_Get32(const uint8_t *p)
{ return (uint32_t)p[0]|((uint32_t)p[1]<<8U)|((uint32_t)p[2]<<16U)|((uint32_t)p[3]<<24U); }
void RP_Put64(uint8_t *p, int64_t n)
{ uint8_t i; uint64_t u=(uint64_t)n; for(i=0U;i<8U;i++) p[i]=(uint8_t)(u>>(8U*i)); }
uint16_t RP_Crc(const uint8_t *bytes, size_t length)
{
  uint16_t crc=0xFFFFU; size_t i; uint8_t b;
  for(i=0U;i<length;i++) {
    crc^=(uint16_t)((uint16_t)bytes[i]<<8U);
    for(b=0U;b<8U;b++) crc=(uint16_t)((crc&0x8000U)?((uint32_t)crc<<1U)^0x1021U:(uint32_t)crc<<1U);
  }
  return crc;
}
size_t RP_Encode(const RPFrame *f,uint8_t *out,size_t capacity)
{
  size_t n; uint16_t crc;
  if(!f || !out || f->length>RP_PAYLOAD_MAX || capacity<(size_t)f->length+16U) return 0U;
  n=14U+f->length;
  out[0]='A';out[1]='R';out[2]=1U;out[3]=f->type;
  out[4]=(uint8_t)f->length;out[5]=(uint8_t)(f->length>>8U);
  RP_Put32(out+6U,f->session);RP_Put32(out+10U,f->sequence);
  memcpy(out+14U,f->payload,f->length);crc=RP_Crc(out+2U,n-2U);
  out[n]=(uint8_t)crc;out[n+1U]=(uint8_t)(crc>>8U);return n+2U;
}
bool RP_Push(RPParser *p,uint8_t byte,RPFrame *f)
{
  uint16_t length,total,crc;
  if(!p || !f) return false;
  if(p->used>=RP_FRAME_MAX) p->used=0U;
  p->bytes[p->used++]=byte;
  while(p->used) {
    if(p->bytes[0]!='A' || (p->used>=2U && p->bytes[1]!='R') ||
       (p->used>=3U && p->bytes[2]!=1U)) goto discard;
    if(p->used<6U) return false;
    length=(uint16_t)(p->bytes[4]|((uint16_t)p->bytes[5]<<8U));
    if(length>RP_PAYLOAD_MAX) goto discard;
    total=(uint16_t)(length+16U);
    if(p->used<total) return false;
    crc=(uint16_t)(p->bytes[total-2U]|((uint16_t)p->bytes[total-1U]<<8U));
    if(RP_Crc(p->bytes+2U,total-4U)!=crc) goto discard;
    f->type=p->bytes[3];f->length=length;f->session=RP_Get32(p->bytes+6U);
    f->sequence=RP_Get32(p->bytes+10U);memcpy(f->payload,p->bytes+14U,length);
    p->used=(uint16_t)(p->used-total);
    memmove(p->bytes,p->bytes+total,p->used);return true;
discard:
    --p->used;memmove(p->bytes,p->bytes+1U,p->used);
  }
  return false;
}
