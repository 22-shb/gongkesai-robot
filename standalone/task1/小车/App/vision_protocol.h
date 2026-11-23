#ifndef VISION_PROTOCOL_H
#define VISION_PROTOCOL_H
#include <stdbool.h>
#include <stdint.h>

enum { VISION_SWEEP_SLOW = 2, VISION_SWEEP_FAST = 3 }; /* MODE12 profile in dx. */

typedef enum { VISION_NONE, VISION_QR, VISION_XY, VISION_LOST, VISION_POSITION,
  VISION_SINGLE_XY, VISION_SINGLE_READY, VISION_SINGLE_COMMITTED,
  VISION_BIN_PIXEL, VISION_SINGLE_SEARCH_FORWARD, VISION_RETURN_Y, VISION_ANCHOR_Y,
  VISION_BIN_ALIGN, VISION_MIDDLE_MARK } VisionEventType;
typedef struct {
  VisionEventType type;
  uint32_t tick;
  int16_t dx, dy;
  uint16_t size;
  uint8_t qr[3], want, position, sequence;
} VisionEvent;
typedef struct {
  uint8_t frame[14], used, code, repeats;
  bool have_byte;
  bool qr_text_enabled;
  uint8_t qr_text[3], qr_text_length;
  uint32_t last_byte_tick, frames, bad_frames;
} VisionProtocol;

void VisionProtocol_Init(VisionProtocol *p);
/* Enable only before the task QR is latched: 111/222/333 are valid QR codes
 * here, while in BALL they mean repeated final-position events. */
void VisionProtocol_EnableQrText(VisionProtocol *p, bool enabled);
bool VisionProtocol_Poll(VisionProtocol *p, uint32_t now, VisionEvent *event);
bool VisionProtocol_Feed(VisionProtocol *p, uint8_t byte, uint32_t tick, VisionEvent *event);
#endif
