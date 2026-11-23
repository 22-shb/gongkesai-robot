#ifndef TASK1_BOARD_H
#define TASK1_BOARD_H
#include "stm32f4xx_hal.h"
#include "vision_align.h"

bool Task1Board_Init(void);
/* Open the acknowledgement gate once the opening action has settled. */
void Task1Board_SetQrAckEnabled(bool enabled);
/* First validated QR is latched and must have a successful local ok TX. */
bool Task1Board_QrReady(void);
bool Task1Board_Start(void);
/* Separate owner: enable motors without starting the legacy XY controller. */
bool Task1Board_StartSingle(void);
bool Task1Board_TakeSingleEvent(VisionEvent *event);
HAL_StatusTypeDef Task1Board_SendSingleCommand(uint8_t command, uint8_t token);
void Task1Board_Stop(void);
void Task1Board_Fault(AlignError error);
void Task1Board_Service(void);
/* Always available, including while the route owns the chassis. No motor I/O. */
void Task1Board_PollRx(void);
void Task1Board_RxComplete(UART_HandleTypeDef *uart);
void Task1Board_RxError(UART_HandleTypeDef *uart);
const VisionAlign *Task1Board_Status(void);
bool Task1Board_TakeResult(uint8_t *position);
extern volatile uint32_t task1_rx_bytes, task1_uart_errors, task1_queue_overflows;
extern volatile uint32_t task1_qr_acks;
/* HAL error bits: PE=1, NE=2, FE=4, ORE=8; local causes below. */
#define TASK1_UART_DIAG_REARM 0x100U
#define TASK1_UART_DIAG_TX 0x200U
#define TASK1_UART_DIAG_UNKNOWN 0x400U
extern volatile uint32_t task1_uart_error_bits, task1_uart_rearm_errors;
/* Link receipt is separate from control readiness/fault latching. */
extern volatile uint8_t task1_link_qr[3];
extern volatile HAL_StatusTypeDef task1_qr_ack_status;
extern volatile uint8_t task1_result_ready, task1_result_position;
#endif
