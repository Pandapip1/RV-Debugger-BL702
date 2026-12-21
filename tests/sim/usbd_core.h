/* Host stand-in for the SDK's usbd_core.h. */
#ifndef __USBD_CORE_H__
#define __USBD_CORE_H__

#include <stdbool.h>
#include <stdint.h>

typedef struct usbd_class usbd_class_t;
typedef struct usbd_interface usbd_interface_t;

int usbd_ep_read(const uint8_t ep, uint8_t *data, uint32_t max_data_len, uint32_t *read_bytes);

#endif
