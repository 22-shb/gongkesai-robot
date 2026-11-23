#include "bno085_rvc.h"

#include <stddef.h>
#include <string.h>

static int16_t BNO085_RVC_ReadI16LE(const uint8_t *data)
{
  uint16_t value = (uint16_t)data[0] | ((uint16_t)data[1] << 8U);

  return (int16_t)value;
}

static bool BNO085_RVC_ChecksumIsValid(const uint8_t *packet)
{
  uint8_t checksum = 0U;
  uint8_t index;

  for (index = 2U; index < (BNO085_RVC_PACKET_LENGTH - 1U); index++)
  {
    checksum = (uint8_t)(checksum + packet[index]);
  }

  return checksum == packet[BNO085_RVC_PACKET_LENGTH - 1U];
}

static void BNO085_RVC_Decode(const uint8_t *packet,
                              bno085_rvc_data_t *data)
{
  data->index = packet[2];
  data->yaw_cdeg = BNO085_RVC_ReadI16LE(&packet[3]);
  data->pitch_cdeg = BNO085_RVC_ReadI16LE(&packet[5]);
  data->roll_cdeg = BNO085_RVC_ReadI16LE(&packet[7]);
  data->accel_x_mg = BNO085_RVC_ReadI16LE(&packet[9]);
  data->accel_y_mg = BNO085_RVC_ReadI16LE(&packet[11]);
  data->accel_z_mg = BNO085_RVC_ReadI16LE(&packet[13]);
  data->motion_intent = packet[15];
  data->motion_request = packet[16];
}

void BNO085_RVC_ParserInit(bno085_rvc_parser_t *parser)
{
  if (parser != NULL)
  {
    memset(parser, 0, sizeof(*parser));
  }
}

bool BNO085_RVC_ParserFeed(bno085_rvc_parser_t *parser, uint8_t byte,
                           bno085_rvc_data_t *data)
{
  uint8_t expected_index;

  if ((parser == NULL) || (data == NULL))
  {
    return false;
  }

  parser->bytes_seen++;

  if (parser->packet_length == 0U)
  {
    if (byte == BNO085_RVC_HEADER_BYTE)
    {
      parser->packet[0] = byte;
      parser->packet_length = 1U;
    }
    return false;
  }

  if (parser->packet_length == 1U)
  {
    if (byte == BNO085_RVC_HEADER_BYTE)
    {
      parser->packet[1] = byte;
      parser->packet_length = 2U;
    }
    else
    {
      parser->packet_length = 0U;
    }
    return false;
  }

  parser->packet[parser->packet_length++] = byte;
  if (parser->packet_length < BNO085_RVC_PACKET_LENGTH)
  {
    return false;
  }

  parser->packet_length = 0U;
  if (!BNO085_RVC_ChecksumIsValid(parser->packet))
  {
    parser->checksum_errors++;
    return false;
  }

  BNO085_RVC_Decode(parser->packet, data);
  parser->valid_packets++;

  if (parser->has_last_index)
  {
    expected_index = (uint8_t)(parser->last_index + 1U);
    if (data->index != expected_index)
    {
      parser->index_discontinuities++;
    }
  }

  parser->last_index = data->index;
  parser->has_last_index = true;
  return true;
}
