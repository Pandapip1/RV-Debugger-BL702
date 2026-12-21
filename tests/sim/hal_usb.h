/* Host stand-in for the SDK's hal_usb.h. */
#ifndef __HAL_USB_H__
#define __HAL_USB_H__

#include "misc.h"

struct device;

void cpu_global_irq_disable(void);
void cpu_global_irq_enable(void);

#endif
