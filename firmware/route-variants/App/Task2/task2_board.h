#ifndef TASK2_BOARD_H
#define TASK2_BOARD_H
#include "target_control.h"

bool Task2Board_Start(uint8_t color, uint32_t now);
/* Use the existing observation pose if it is already reached and held. */
bool Task2Board_PrepareObservation(void);
bool Task2Board_Active(void);
bool Task2Board_Done(void);
bool Task2Board_Failed(void);
void Task2Board_Stop(void);
void Task2Board_RxByte(uint8_t byte, uint32_t tick);
void Task2Board_RxGap(bool fatal);
void Task2Board_Update(uint32_t now);
const TargetControl *Task2Board_Target(void);
#endif
