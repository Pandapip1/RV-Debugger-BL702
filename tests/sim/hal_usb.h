/* Host stand-in for the SDK's hal_usb.h. */
#ifndef __HAL_USB_H__
#define __HAL_USB_H__

#include "misc.h"

#define USB_EP_DIR_MASK 0x80U
#define USB_EP_DIR_IN   0x80U
#define USB_EP_DIR_OUT  0x00U
#define USB_EP_GET_IDX(ep) ((ep) & ~USB_EP_DIR_MASK)
#define USB_EP_GET_DIR(ep) ((ep) & USB_EP_DIR_MASK)
#define USB_FS_MAX_PACKET_SIZE 64

enum usb_error_type {
    USB_DC_OK = 0,
    USB_DC_EP_DIR_ERR = 1,
    USB_DC_EP_EN_ERR = 2,
    USB_DC_EP_TIMEOUT_ERR = 3,
    USB_DC_ADDR_ERR = 4,
    USB_DC_RB_SIZE_SMALL_ERR = 5,
    USB_DC_ZLP_ERR = 6,
    USB_DC_EP_BUSY_ERR = 7,
};

struct device;

void cpu_global_irq_disable(void);
void cpu_global_irq_enable(void);

#endif
