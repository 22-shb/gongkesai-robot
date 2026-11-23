#include "arm_motor_release.h"
#include <assert.h>
#include <stdio.h>
static unsigned stops,disables,reads;static unsigned read_fail,stop_fail,disable_fail;
static uint8_t flags[3];
void HAL_Delay(uint32_t ms){assert(ms==20U);}
HAL_StatusTypeDef ZDT_ReadStatusFlags(zdt_bus_t bus,uint8_t axis,uint8_t *out,uint32_t timeout)
{(void)timeout;assert(bus==ZDT_BUS_ARM && axis>=1U && axis<=3U);++reads;if(read_fail==axis)return HAL_ERROR;*out=flags[axis-1U];return HAL_OK;}
HAL_StatusTypeDef ZDT_Stop(zdt_bus_t bus,uint8_t axis,zdt_sync_t sync)
{assert(bus==ZDT_BUS_ARM && sync==ZDT_SYNC_NOW && !disables);++stops;return stop_fail==axis?HAL_ERROR:HAL_OK;}
HAL_StatusTypeDef ZDT_Enable(zdt_bus_t bus,uint8_t axis,bool enabled,zdt_sync_t sync)
{assert(bus==ZDT_BUS_ARM && sync==ZDT_SYNC_NOW && !enabled && stops==3U);++disables;if(disable_fail==axis)return HAL_ERROR;flags[axis-1U]=0U;return HAL_OK;}
static void reset(void){unsigned i;stops=disables=reads=read_fail=stop_fail=disable_fail=0U;for(i=0;i<3;i++)flags[i]=ZDT_STATUS_ENABLED;}
int main(void)
{
 ArmMotorReleaseStatus result;reset();assert(ArmMotorRelease_All(&result)==HAL_OK && result.released_mask==7U && stops==3U && disables==3U);
 reset();read_fail=2U;assert(ArmMotorRelease_All(&result)!=HAL_OK && !stops && !disables);
 reset();stop_fail=2U;assert(ArmMotorRelease_All(&result)!=HAL_OK && stops==3U && !disables);
 reset();disable_fail=2U;assert(ArmMotorRelease_All(&result)!=HAL_OK && result.released_mask==5U && disables==3U);
 puts("PASS real release driver: read all, stop all before any disable; verify free, never enable/move/retry after failure");return 0;
}
