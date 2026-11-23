#ifndef BNO085_RVC_H
#define BNO085_RVC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BNO085_RVC_PACKET_LENGTH (19U)
#define BNO085_RVC_HEADER_BYTE   (0xAAU)

typedef struct
{
  uint8_t index;
  int16_t yaw_cdeg;
  int16_t pitch_cdeg;
  int16_t roll_cdeg;
  int16_t accel_x_mg;
  int16_t accel_y_mg;
  int16_t accel_z_mg;
  uint8_t motion_intent;
  uint8_t motion_request;
} bno085_rvc_data_t;

typedef struct
{
  uint8_t packet[BNO085_RVC_PACKET_LENGTH];
  uint8_t packet_length;
  bool has_last_index;
  uint8_t last_index;
  uint32_t bytes_seen;
  uint32_t valid_packets;
  uint32_t checksum_errors;
  uint32_t index_discontinuities;
} bno085_rvc_parser_t;

void BNO085_RVC_ParserInit(bno085_rvc_parser_t *parser);
bool BNO085_RVC_ParserFeed(bno085_rvc_parser_t *parser, uint8_t byte,
                           bno085_rvc_data_t *data);

#ifdef __cplusplus
}
#endif

#endif /* BNO085_RVC_H */
