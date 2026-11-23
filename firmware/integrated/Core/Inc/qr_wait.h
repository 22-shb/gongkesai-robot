#ifndef QR_WAIT_H
#define QR_WAIT_H
#include "stm32f4xx_hal.h"
#include <stdbool.h>

#define QR_WAIT_SIMULATION_MS (5000U)
#ifndef QR_WAIT_SIMULATE_SUCCESS
#define QR_WAIT_SIMULATE_SUCCESS (1)
#endif
#if (QR_WAIT_SIMULATE_SUCCESS != 0) && (QR_WAIT_SIMULATE_SUCCESS != 1)
#error "QR_WAIT_SIMULATE_SUCCESS must be 0 or 1"
#endif
typedef void (*QrWaitService)(void *context);
typedef struct {
  bool active, cancelled;
  uint8_t received_signal;
  bool simulated;
  uint32_t remaining_seconds;
} QrWaitStatus;

/* Main-loop only. The blocking call services IMU, PA0 and stopping through
 * its callback. Future UART parsing must discard pre-wait buffered frames,
 * then pass decoded success 1..3, not raw ASCII. With simulation disabled,
 * elapsed time NEVER releases the wait. Do not call from an ISR. */
void QrWait_Init(void);
bool QrWait_Blocking(QrWaitService service, void *context);
bool QrWait_OnSignal(uint8_t value);
void QrWait_Cancel(void);
const QrWaitStatus *QrWait_GetStatus(void);
#endif
