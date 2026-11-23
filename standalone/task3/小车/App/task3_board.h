#ifndef TASK3_BOARD_H
#define TASK3_BOARD_H
#include "task3_control.h"
typedef enum {TASK3_PICK_WAIT,TASK3_PICK_OPENING,TASK3_PICK_MOVING,
              TASK3_PICK_CLOSING,TASK3_PICK_RECOVERING,TASK3_PICK_RECOVERED} Task3PickState;
extern Task3PickState task3_pick;
extern Task3Control task3;
extern volatile uint32_t task3_rx_bytes,task3_rx_errors,task3_rx_overflows;
extern uint32_t task3_tx_count;
extern uint8_t task3_fault_axis;
bool Task3Board_Init(void);
void Task3Board_Key(void);
void Task3Board_Service(void);
#endif
