#include "bno085_rvc.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>

int main(void)
{
  bno085_rvc_parser_t parser;
  bno085_rvc_data_t data;
  uint8_t packet[BNO085_RVC_PACKET_LENGTH] = {
      0xAAU, 0xAAU, 0x01U, 0x34U, 0x12U, 0xD4U, 0xFEU,
      0xE8U, 0x03U, 0x64U, 0x00U, 0x38U, 0xFFU, 0x00U,
      0x04U, 0x02U, 0x03U, 0x00U, 0x00U};
  uint8_t checksum = 0U;
  uint8_t index;
  bool decoded = false;

  for (index = 2U; index < 18U; index++)
  {
    checksum = (uint8_t)(checksum + packet[index]);
  }
  packet[18] = checksum;

  BNO085_RVC_ParserInit(&parser);
  for (index = 0U; index < BNO085_RVC_PACKET_LENGTH; index++)
  {
    decoded = BNO085_RVC_ParserFeed(&parser, packet[index], &data);
  }

  assert(decoded);
  assert(data.index == 1U);
  assert(data.yaw_cdeg == 0x1234);
  assert(data.pitch_cdeg == -300);
  assert(data.roll_cdeg == 1000);
  assert(data.accel_x_mg == 100);
  assert(data.accel_y_mg == -200);
  assert(data.accel_z_mg == 1024);
  assert(parser.valid_packets == 1U);
  assert(parser.checksum_errors == 0U);

  packet[18]++;
  for (index = 0U; index < BNO085_RVC_PACKET_LENGTH; index++)
  {
    decoded = BNO085_RVC_ParserFeed(&parser, packet[index], &data);
  }

  assert(!decoded);
  assert(parser.valid_packets == 1U);
  assert(parser.checksum_errors == 1U);
  return 0;
}
