/* Host stand-in for the SDK's hal_mtimer.h: simulated microseconds. */
#ifndef __HAL_MTIMER_H__
#define __HAL_MTIMER_H__

#include <stdint.h>

uint64_t mtimer_get_time_us(void);

#endif
