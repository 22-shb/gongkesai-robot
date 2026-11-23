#ifndef TASK3_BOARD_H
#define TASK3_BOARD_H
#include "task3_control.h"

typedef enum { TASK3_PICK_WAIT,TASK3_PICK_OPENING,TASK3_PICK_MOVING,
               TASK3_PICK_CLOSING,TASK3_PICK_RECOVERING,TASK3_PICK_RECOVERED } Task3PickState;

extern Task3Control task3;
extern Task3PickState task3_pick;
extern uint8_t task3_fault_axis;

bool Task3Board_Start(uint8_t shape, uint32_t now);
bool Task3Board_Active(void);
bool Task3Board_Done(void);
bool Task3Board_GetTravel(float *forward_mm);
void Task3Board_RxByte(uint8_t byte,uint32_t tick);
void Task3Board_RxGap(bool fatal);
void Task3Board_Service(void);
void Task3Board_Stop(void);
#endif
