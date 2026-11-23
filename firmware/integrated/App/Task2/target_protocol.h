#ifndef TARGET_PROTOCOL_H
#define TARGET_PROTOCOL_H
#include <stdint.h>
typedef struct {uint8_t color,found,score;int16_t dx,dy;uint16_t size;} TargetFrame;
typedef struct {uint8_t data[14],used;uint32_t tick;} TargetParser;
void TargetParser_Reset(TargetParser *p);
int TargetParser_Byte(TargetParser *p,uint8_t b,uint32_t tick,TargetFrame *f);
#endif
