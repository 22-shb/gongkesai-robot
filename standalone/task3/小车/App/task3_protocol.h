#ifndef TASK3_PROTOCOL_H
#define TASK3_PROTOCOL_H
#include <stdint.h>
#include <stdbool.h>
#define TASK3_SCAN_MODE 9U
typedef struct {
  uint8_t mode,shape,valid,score;
  int16_t dx,dy;
  uint16_t slot;
} Task3Frame;
typedef struct {uint8_t bytes[14],used;uint32_t last_byte;bool started;} Task3Parser;
void Task3Parser_Reset(Task3Parser *p);
/* 1: accepted MODE1/MODE9; 0: incomplete/unknown MODE; -1: malformed. */
int Task3Parser_Byte(Task3Parser *p,uint8_t byte,uint32_t tick,Task3Frame *out);
#endif
