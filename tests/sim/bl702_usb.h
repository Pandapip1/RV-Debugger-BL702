/* Host stand-in for the SDK's bl702_usb.h: the endpoint registers the firmware uses, on the simulated controller. */
#ifndef __BL702_USB_H__
#define __BL702_USB_H__

#include <stdint.h>

#define USB_BASE                  0x4000d800u
#define USB_EP0_TX_FIFO_WDATA_OFFSET 0x108u
#define USB_EP0_RX_FIFO_RDATA_OFFSET 0x10cu
#define USB_EP_FIFO_STRIDE           0x10u

typedef uint8_t USB_EP_ID;
#define EP_ID0 0
typedef enum { RESET = 0, SET = 1 } BL_Sts_Type;

BL_Sts_Type USB_Is_EPx_RDY_Free(USB_EP_ID ep_idx);
BL_Err_Type USB_Set_EPx_Rdy(USB_EP_ID ep_idx);
uint16_t USB_Get_EPx_TX_FIFO_CNT(USB_EP_ID ep_idx);
uint16_t USB_Get_EPx_RX_FIFO_CNT(USB_EP_ID ep_idx);
BL_Err_Type USB_Set_EPx_Xfer_Size(USB_EP_ID ep_idx, uint8_t size);

#endif
