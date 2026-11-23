#include "vision_protocol.h"
#include <string.h>

void VisionProtocol_Init(VisionProtocol *p) { (void)memset(p, 0, sizeof(*p)); }

static bool digit(uint8_t x) { return x >= 1U && x <= 3U; }

void VisionProtocol_EnableQrText(VisionProtocol *p, bool enabled)
{
  p->qr_text_enabled=enabled; p->qr_text_length=0U; p->repeats=0U;
}

static bool finish_qr_text(VisionProtocol *p, VisionEvent *event)
{
  uint8_t i;
  bool valid=p->qr_text_length==3U;
  for(i=0U;i<3U && valid;++i) valid=digit(p->qr_text[i]);
  p->qr_text_length=0U;
  if(!valid) return false;
  event->type=VISION_QR; event->tick=p->last_byte_tick;
  for(i=0U;i<3U;++i) event->qr[i]=p->qr_text[i];
  return true;
}

bool VisionProtocol_Poll(VisionProtocol *p, uint32_t now, VisionEvent *event)
{
  (void)memset(event,0,sizeof(*event));
  /* A bare 3-byte token has no terminator; a 20ms wire-idle gap delimits it.
   * Do not accept the first 3 bytes of a longer digit string. */
  if(!p->qr_text_enabled || p->used!=0U || !p->have_byte ||
     now-p->last_byte_tick<20U) return false;
  return finish_qr_text(p,event);
}

static void resync(VisionProtocol *p)
{
  uint8_t i;
  for (i = 1U; i < 13U; ++i) {
    if (p->frame[i] == 0xA3U && p->frame[i+1U] == 0xB3U) {
      p->used = (uint8_t)(14U-i);
      (void)memmove(p->frame, p->frame+i, p->used);
      return;
    }
  }
  p->used = p->frame[13] == 0xA3U ? 1U : 0U;
  if (p->used != 0U) p->frame[0] = 0xA3U;
}

bool VisionProtocol_Feed(VisionProtocol *p, uint8_t byte, uint32_t tick, VisionEvent *event)
{
  uint8_t i, sum = 0U;
  (void)memset(event, 0, sizeof(*event));
  event->tick = tick;
  if (p->have_byte) {
    if (p->qr_text_enabled && p->used==0U && tick-p->last_byte_tick>=20U)
      (void)finish_qr_text(p,event);
    if (tick-p->last_byte_tick > 20U) p->used = 0U;
    if (tick-p->last_byte_tick > 200U) p->repeats = 0U;
  }
  p->last_byte_tick = tick;
  p->have_byte = true;
  if (p->used == 0U) {
    if(p->qr_text_enabled) {
      if(byte>='0' && byte<='9' &&
         !((byte=='0' || byte=='7') && p->qr_text_length==0U)) {
        if(p->qr_text_length<3U) p->qr_text[p->qr_text_length]=(uint8_t)(byte-'0');
        if(p->qr_text_length<4U) ++p->qr_text_length;
        p->repeats=0U;
        return event->type!=VISION_NONE;
      }
      if(byte==0xA3U || byte=='\r' || byte=='\n' || byte==' ' || byte=='\t') {
        if(event->type==VISION_NONE) (void)finish_qr_text(p,event);
        else p->qr_text_length=0U;
      } else p->qr_text_length=0U;
    }
    if (byte == 0xA3U) {
      p->frame[0] = byte; p->used = 1U; p->repeats = 0U;
    } else if (byte == '7' || (byte >= '0' && byte <= '3')) {
      if (byte != p->code) { p->code = byte; p->repeats = 0U; }
      if (p->repeats < 255U) ++p->repeats;
      if (p->repeats >= 3U && byte == '7') event->type = VISION_LOST;
      if (p->repeats == 3U && byte != '7') {
        event->type = VISION_POSITION; event->position = (uint8_t)(byte-'0');
      }
    } else p->repeats = 0U;
    return event->type != VISION_NONE;
  }
  if (p->used == 1U && byte != 0xB3U) {
    p->used = byte == 0xA3U ? 1U : 0U;
    return false;
  }
  p->frame[p->used++] = byte;
  if (p->used < 14U) return false;
  for (i = 2U; i < 12U; ++i) sum = (uint8_t)(sum+p->frame[i]);
  if (p->frame[13] != 0xC3U || sum != p->frame[12]) {
    ++p->bad_frames; resync(p); return false;
  }
  p->used = 0U;
  ++p->frames;
  if (p->frame[2] == 1U && digit(p->frame[3]) && digit(p->frame[4]) && digit(p->frame[5])) {
    for (i = 6U; i < 12U; ++i) if (p->frame[i] != 0U) return false;
    event->type = VISION_QR;
    for (i = 0U; i < 3U; ++i) event->qr[i] = p->frame[i+3U];
  } else if (p->frame[2]==19U) {
    /* R4 initial three-ball mark: middle COLOR, target PHYSICAL POSITION.
     * A missing current middle is all-zero data, never a remembered pixel. */
    event->want=p->frame[3];event->position=p->frame[4];event->sequence=p->frame[5];
    event->dx=(int16_t)((uint16_t)p->frame[6]|((uint16_t)p->frame[7]<<8U));
    event->dy=(int16_t)((uint16_t)p->frame[8]|((uint16_t)p->frame[9]<<8U));
    event->size=(uint16_t)((uint16_t)p->frame[10]|((uint16_t)p->frame[11]<<8U));
    if(event->want==0U) {
      if(event->position!=0U || event->dx!=0 || event->dy!=0 || event->size!=0U) return false;
    } else if(!digit(event->want) || !digit(event->position) ||
              event->dx< -319 || event->dx>319 || event->dy< -239 || event->dy>239 ||
              event->size==0U || event->size>320U) return false;
    event->type=VISION_MIDDLE_MARK;
  } else if (p->frame[2]==13U || p->frame[2]==17U) {
    event->position=p->frame[3];event->want=p->frame[4];event->sequence=p->frame[5];
    event->dx=(int16_t)((uint16_t)p->frame[6]|((uint16_t)p->frame[7]<<8U));
    event->dy=(int16_t)((uint16_t)p->frame[8]|((uint16_t)p->frame[9]<<8U));
    event->size=(uint16_t)((uint16_t)p->frame[10]|((uint16_t)p->frame[11]<<8U));
    if(event->position!=2U || event->want>2U) return false;
    if(event->want==0U || (p->frame[2]==13U && event->want==2U)) {
      if(event->dx!=0 || event->dy!=0 || event->size!=0U) return false;
    } else if(event->dx< -319 || event->dx>319 || event->dy< -239 || event->dy>239 ||
              event->size==0U || event->size>320U) return false;
    event->type=p->frame[2]==17U?VISION_ANCHOR_Y:VISION_RETURN_Y;
  } else if (p->frame[2]==12U) {
    if(!digit(p->frame[3]) || !digit(p->frame[4]) ||
       (p->frame[6]!=VISION_SWEEP_SLOW && p->frame[6]!=VISION_SWEEP_FAST)) return false;
    for(i=7U;i<12U;++i) if(p->frame[i]!=0U) return false;
    event->position=p->frame[3];event->want=p->frame[4];event->sequence=p->frame[5];
    event->dx=p->frame[6];event->dy=0;event->size=0U;
    event->type=VISION_SINGLE_SEARCH_FORWARD;
  } else if (p->frame[2]==18U) {
    event->want=p->frame[3];event->position=p->frame[4];event->sequence=p->frame[5];
    event->dx=(int16_t)((uint16_t)p->frame[6]|((uint16_t)p->frame[7]<<8U));
    event->dy=(int16_t)((uint16_t)p->frame[8]|((uint16_t)p->frame[9]<<8U));
    event->size=(uint16_t)((uint16_t)p->frame[10]|((uint16_t)p->frame[11]<<8U));
    if(event->want>1U || event->position>100U) return false;
    if(event->want==0U) {
      if(event->position!=0U || event->dx!=0 || event->dy!=0 || event->size!=0U) return false;
    } else if(event->dx< -319 || event->dx>319 || event->dy< -239 || event->dy>239 ||
              event->size==0U || event->size>32000U) return false;
    event->type=VISION_BIN_ALIGN;
  } else if (p->frame[2]==11U) {
    event->want=p->frame[3];event->position=p->frame[4];event->sequence=p->frame[5];
    event->dx=(int16_t)((uint16_t)p->frame[6]|((uint16_t)p->frame[7]<<8U));
    event->dy=(int16_t)((uint16_t)p->frame[8]|((uint16_t)p->frame[9]<<8U));
    event->size=(uint16_t)((uint16_t)p->frame[10]|((uint16_t)p->frame[11]<<8U));
    if(event->want>1U || event->position>100U) return false;
    if(event->want==0U) {
      if(event->position!=0U || event->dx!=0 || event->dy!=0 || event->size!=0U) return false;
    } else if(event->dx<0 || event->dx>319 || event->dy<0 || event->dy>239 ||
              event->size==0U || event->size>320U) return false;
    event->type=VISION_BIN_PIXEL;
  } else if (p->frame[2]>=7U && p->frame[2]<=9U) {
    event->position=p->frame[3]; event->want=p->frame[4];
    event->sequence=p->frame[5];
    event->dx=(int16_t)((uint16_t)p->frame[6] | ((uint16_t)p->frame[7]<<8));
    event->dy=(int16_t)((uint16_t)p->frame[8] | ((uint16_t)p->frame[9]<<8));
    event->size=(uint16_t)((uint16_t)p->frame[10] | ((uint16_t)p->frame[11]<<8));
    if(!digit(event->position) || event->want>3U ||
       event->dx < -319 || event->dx>319 || event->dy < -239 || event->dy>239)
      return false;
    if(event->want==0U) {
      if(p->frame[2]!=7U || event->size!=0U || event->dx!=0 || event->dy!=0) return false;
    } else if(event->size==0U || event->size>320U) return false;
    event->type=p->frame[2]==7U ? VISION_SINGLE_XY :
      (p->frame[2]==8U ? VISION_SINGLE_READY : VISION_SINGLE_COMMITTED);
  } else if (p->frame[2] == 2U) {
    event->dx = (int16_t)((uint16_t)p->frame[6] | ((uint16_t)p->frame[7] << 8));
    event->dy = (int16_t)((uint16_t)p->frame[8] | ((uint16_t)p->frame[9] << 8));
    event->size = (uint16_t)((uint16_t)p->frame[10] | ((uint16_t)p->frame[11] << 8));
    event->want = p->frame[3]; event->position = p->frame[5];
    if (p->frame[4] == 0U) event->type = VISION_LOST;
    else if (p->frame[4] == 1U && event->want <= 3U && event->position <= 3U &&
             event->dx >= -160 && event->dx <= 160 && event->dy >= -120 && event->dy <= 120 &&
             event->size > 0U && event->size <= 320U &&
             ((event->want == 0U && event->position == 0U) ||
              (digit(event->want) && digit(event->position)))) event->type = VISION_XY;
  }
  return event->type != VISION_NONE;
}
