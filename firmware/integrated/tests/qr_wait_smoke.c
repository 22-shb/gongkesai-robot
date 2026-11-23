#include "qr_wait.h"
#include <assert.h>
#include <stdio.h>
static uint32_t tick, start_tick, deliver_at, cancel_at;
static unsigned calls;
uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms) { assert(ms==1); tick+=ms; }
static void Service(void *context)
{
  assert(context==&tick); calls++;
  assert(QrWait_GetStatus()->active);
  assert(!QrWait_Blocking(Service,context)); /* Reject nested wait. */
  assert(!QrWait_OnSignal(0) && !QrWait_OnSignal(4) && !QrWait_OnSignal(0x31));
  if(tick-start_tick==4999) assert(QrWait_GetStatus()->received_signal==0);
  if(deliver_at && tick-start_tick>=deliver_at)
  { assert(QrWait_OnSignal(2)); assert(!QrWait_OnSignal(3)); }
  if(cancel_at && tick-start_tick>=cancel_at) QrWait_Cancel();
  assert(calls<20000);
}
static void Reset(void)
{ tick=start_tick=deliver_at=cancel_at=0; calls=0; QrWait_Init(); }
int main(void)
{
  Reset(); assert(!QrWait_OnSignal(1)); assert(!QrWait_Blocking(NULL,&tick));
#if QR_WAIT_SIMULATE_SUCCESS
  assert(QrWait_Blocking(Service,&tick)); assert(tick==5000 && calls==5001);
  assert(QrWait_GetStatus()->simulated && QrWait_GetStatus()->received_signal==1);
  assert(!QrWait_OnSignal(3) && !QrWait_Blocking(Service,&tick));
  Reset(); tick=start_tick=UINT32_MAX-2000;
  assert(QrWait_Blocking(Service,&tick)); assert(tick-start_tick==5000);
#else
  deliver_at=12000; assert(QrWait_Blocking(Service,&tick));
  assert(tick==12000 && !QrWait_GetStatus()->simulated);
  assert(QrWait_GetStatus()->received_signal==2);
#endif
  Reset(); deliver_at=100; assert(QrWait_Blocking(Service,&tick));
  assert(tick==100 && QrWait_GetStatus()->received_signal==2 && !QrWait_GetStatus()->simulated);
  Reset(); cancel_at=100; assert(!QrWait_Blocking(Service,&tick));
  assert(tick==100 && QrWait_GetStatus()->cancelled && !QrWait_GetStatus()->active);
  assert(!QrWait_Blocking(Service,&tick));
  Reset(); cancel_at=deliver_at=100; assert(!QrWait_Blocking(Service,&tick));
  puts("QR gate valid input, cancellation, blocked/reentrant/old data, timeout and wrap PASS");
  return 0;
}
