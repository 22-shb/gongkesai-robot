#include "qr_wait.h"
#include <string.h>
static QrWaitStatus wait_status;
void QrWait_Init(void) { memset(&wait_status, 0, sizeof(wait_status)); }
const QrWaitStatus *QrWait_GetStatus(void) { return &wait_status; }
bool QrWait_OnSignal(uint8_t value)
{
  if (!wait_status.active || wait_status.cancelled ||
      wait_status.received_signal != 0U || value < 1U || value > 3U)
  { return false; }
  wait_status.received_signal = value;
  return true;
}
void QrWait_Cancel(void) { wait_status.cancelled = true; }
bool QrWait_Blocking(QrWaitService service, void *context)
{
  uint32_t start;
  if (wait_status.active || wait_status.cancelled ||
      wait_status.received_signal != 0U || service == NULL) { return false; }
  start = HAL_GetTick();
  wait_status.remaining_seconds = QR_WAIT_SIMULATE_SUCCESS ? 5U : 0U;
  wait_status.active = true;
  for (;;)
  {
    service(context);
    if (wait_status.cancelled) { break; }
#if QR_WAIT_SIMULATE_SUCCESS
    {
      uint32_t elapsed = HAL_GetTick() - start;
      wait_status.remaining_seconds = elapsed < QR_WAIT_SIMULATION_MS ?
          (QR_WAIT_SIMULATION_MS - elapsed + 999U) / 1000U : 0U;
      if (elapsed >= QR_WAIT_SIMULATION_MS && wait_status.received_signal == 0U)
      {
        (void)QrWait_OnSignal(1U);
        wait_status.simulated = true;
      }
    }
#else
    (void)start;
#endif
    if (wait_status.received_signal != 0U) { break; }
    HAL_Delay(1U);
  }
  wait_status.active = false;
  wait_status.remaining_seconds = 0U;
  return !wait_status.cancelled && wait_status.received_signal != 0U;
}
