#include "target_protocol.h"
#include <string.h>
void TargetParser_Reset(TargetParser *p){memset(p,0,sizeof(*p));}
int TargetParser_Byte(TargetParser *p,uint8_t b,uint32_t tick,TargetFrame *f)
{
  uint8_t i,sum=0U;
  if(p->used && tick-p->tick>100U)p->used=0U;
  p->tick=tick;
  if(!p->used){if(b==0xA3U)p->data[p->used++]=b;return 0;}
  if(p->used==1U && b!=0xB3U){p->used=b==0xA3U?1U:0U;return -1;}
  p->data[p->used++]=b;
  if(p->used<14U)return 0;
  for(i=2U;i<12U;i++)sum=(uint8_t)(sum+p->data[i]);
  if(p->data[13]!=0xC3U || sum!=p->data[12] || p->data[2]!=3U ||
     p->data[3]<1U || p->data[3]>3U || p->data[4]>1U || p->data[5]>100U){
    for(i=1U;i<14U;i++)if(p->data[i]==0xA3U)break;
    p->used=(uint8_t)(14U-i);if(p->used)memmove(p->data,&p->data[i],p->used);
    return -1;
  }
  f->color=p->data[3];f->found=p->data[4];f->score=p->data[5];
  f->dx=(int16_t)((uint16_t)p->data[6]|((uint16_t)p->data[7]<<8U));
  f->dy=(int16_t)((uint16_t)p->data[8]|((uint16_t)p->data[9]<<8U));
  f->size=(uint16_t)((uint16_t)p->data[10]|((uint16_t)p->data[11]<<8U));p->used=0U;
  return 1;
}
