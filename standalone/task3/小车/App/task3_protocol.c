#include "task3_protocol.h"
#include <string.h>
void Task3Parser_Reset(Task3Parser *p){memset(p,0,sizeof(*p));}
static void discard(Task3Parser *p)
{
  if(p->used){--p->used;memmove(p->bytes,p->bytes+1,p->used);}
  while(p->used && (p->bytes[0]!=0xA3U || (p->used>1U && p->bytes[1]!=0xB3U))){
    --p->used;memmove(p->bytes,p->bytes+1,p->used);
  }
}
int Task3Parser_Byte(Task3Parser *p,uint8_t byte,uint32_t tick,Task3Frame *out)
{
  uint8_t sum=0U,i;Task3Frame f;
  if(p->started && tick-p->last_byte>100U)p->used=0U;
  p->last_byte=tick;p->started=true;
  p->bytes[p->used++]=byte;
  while(p->used && (p->bytes[0]!=0xA3U || (p->used>1U && p->bytes[1]!=0xB3U)))discard(p);
  if(p->used<14U)return 0;
  for(i=2U;i<12U;i++)sum=(uint8_t)(sum+p->bytes[i]);
  if(sum!=p->bytes[12] || p->bytes[13]!=0xC3U){discard(p);return -1;}
  f.mode=p->bytes[2];f.shape=p->bytes[3];f.valid=p->bytes[4];f.score=p->bytes[5];
  f.dx=(int16_t)((uint16_t)p->bytes[6]|((uint16_t)p->bytes[7]<<8));
  f.dy=(int16_t)((uint16_t)p->bytes[8]|((uint16_t)p->bytes[9]<<8));
  f.slot=(uint16_t)((uint16_t)p->bytes[10]|((uint16_t)p->bytes[11]<<8));p->used=0U;
  if(f.mode==1U){
    if(f.shape!=1U || f.valid!=3U || f.score!=2U || f.dx || f.dy || f.slot)return -1;
  }else if(f.mode==TASK3_SCAN_MODE){
    if(f.shape<1U || f.shape>3U || f.valid>1U || f.score>100U || f.slot>3U ||
       f.dx< -319 || f.dx>319 || f.dy< -239 || f.dy>239)return -1;
    if(!f.valid && (f.score || f.dx || f.dy || f.slot>1U))return -1;
  }else return 0;
  *out=f;return 1;
}
