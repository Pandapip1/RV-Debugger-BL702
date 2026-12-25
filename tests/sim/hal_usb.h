/* Host stand-in for the SDK's hal_usb.h. */
#ifndef __HAL_USB_H__
#define __HAL_USB_H__

#include "misc.h"
#include "ring_buffer.h"

#define USB_EP_DIR_MASK 0x80U
#define USB_EP_DIR_IN   0x80U
#define USB_EP_DIR_OUT  0x00U
#define USB_EP_GET_IDX(ep) ((ep) & ~USB_EP_DIR_MASK)
#define USB_EP_GET_DIR(ep) ((ep) & USB_EP_DIR_MASK)
#define USB_EP_DIR_IS_IN(ep) (USB_EP_GET_DIR(ep) == USB_EP_DIR_IN)
#define USB_EP_DIR_IS_OUT(ep) (USB_EP_GET_DIR(ep) == USB_EP_DIR_OUT)
#define USB_CONTROL_OUT_EP0 0
#define USB_CONTROL_IN_EP0  0x80
#define USBD_EP_TYPE_CTRL 0
#define USBD_EP_TYPE_ISOC 1
#define USBD_EP_TYPE_BULK 2
#define USBD_EP_TYPE_INTR 3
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

struct device {
    const char *name;
};

struct usb_dc_ep_cfg {
    uint8_t ep_addr;
    uint16_t ep_mps;
    uint8_t ep_type;
};

typedef struct {
    uint8_t ep_ena;
    uint32_t is_stalled;
    struct usb_dc_ep_cfg ep_cfg;
} usb_dc_ep_state_t;

typedef struct usb_dc_device {
    struct device parent;
    uint8_t id;
    usb_dc_ep_state_t in_ep[8];
    usb_dc_ep_state_t out_ep[8];
    void *tx_dma;
    void *rx_dma;
} usb_dc_device_t;

int usb_dc_ep_write(struct device *dev, const uint8_t ep, const uint8_t *data, uint32_t data_len, uint32_t *ret_bytes);
int usb_dc_ep_read(struct device *dev, const uint8_t ep, uint8_t *data, uint32_t data_len, uint32_t *read_bytes);
int usb_dc_ep_read_setup(struct device *dev, uint8_t *data, uint32_t data_len, uint32_t *read_bytes);
int usb_dc_receive_to_ringbuffer(struct device *dev, Ring_Buffer_Type *rb, uint8_t ep);
int usb_dc_send_from_ringbuffer(struct device *dev, Ring_Buffer_Type *rb, uint8_t ep);

void cpu_global_irq_disable(void);
void cpu_global_irq_enable(void);

#endif
