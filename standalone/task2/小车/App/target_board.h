#ifndef TARGET_BOARD_H
#define TARGET_BOARD_H
#include "target_control.h"
extern TargetControl target;
extern volatile uint32_t target_rx_bytes,target_rx_errors,target_rx_overflows;
extern uint32_t target_ok_tx_count,target_ok_tx_errors,target_rx_frame_count,target_last_reply_ms;
extern TargetFrame target_last_reply;
typedef struct {uint8_t valid,axis,command,reply;uint32_t hal_status,tick;} TargetMotorFault;
extern TargetMotorFault target_motor_fault;
bool TargetBoard_Init(void);
void TargetBoard_LinkTestService(void);
void TargetBoard_Service(void);
void TargetBoard_Key(void);
void TargetBoard_LaserTick(void);
void TargetBoard_LaserOff(void);
#endif
