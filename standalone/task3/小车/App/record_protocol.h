#ifndef RECORD_PROTOCOL_H
#define RECORD_PROTOCOL_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define RP_PAYLOAD_MAX 64U
#define RP_FRAME_MAX (RP_PAYLOAD_MAX + 16U)
typedef struct {
  uint8_t type;
  uint16_t length;
  uint32_t session, sequence;
  uint8_t payload[RP_PAYLOAD_MAX];
} RPFrame;
typedef struct { uint8_t bytes[RP_FRAME_MAX]; uint16_t used; } RPParser;
uint16_t RP_Crc(const uint8_t *bytes, size_t length);
size_t RP_Encode(const RPFrame *frame, uint8_t *out, size_t capacity);
bool RP_Push(RPParser *parser, uint8_t byte, RPFrame *frame);
void RP_Put32(uint8_t *p, uint32_t n);
uint32_t RP_Get32(const uint8_t *p);
void RP_Put64(uint8_t *p, int64_t n);
#endif
