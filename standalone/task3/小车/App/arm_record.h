#ifndef ARM_RECORD_H
#define ARM_RECORD_H
#include "record_protocol.h"
#define RECORD_PERIOD_MS 50U
#define RECORD_MAX_MS 600000U
typedef enum { REC_SUPPORT,REC_ZERO,REC_READY,REC_STARTING,REC_COUNTDOWN,
 REC_RECORDING,REC_STOPPING,REC_SAVED,REC_FAULT } RecordState;
typedef struct {
  RecordState state;
  uint32_t session, rows, started_ms, countdown_ms, elapsed_ms;
  int64_t base[3], position[3];
  uint32_t sampled_ms[3];
  uint8_t read_status[3],flags[3], error, end_reason;
  bool zero_valid,logger_ready;
} ArmRecordStatus;
void ArmRecord_Init(bool boot_ok);
void ArmRecord_Press(void);
bool ArmRecord_FromAlignedBase(const int64_t base[3]);
void ArmRecord_Abort(uint8_t error);
void ArmRecord_Update(void);
void ArmRecord_OnFrame(const RPFrame *frame);
const ArmRecordStatus *ArmRecord_Status(void);
/* Hardware adapters; read is position + current driver flags, never movement. */
uint32_t RecordIO_Now(void);
bool RecordIO_Send(const uint8_t *bytes,size_t length);
bool RecordIO_Release(void);
uint8_t RecordIO_Read(uint8_t axis,int64_t *position,uint32_t *position_tick,uint8_t *flags);
#endif
