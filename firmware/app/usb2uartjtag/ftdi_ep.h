#ifndef FTDI_EP_H
#define FTDI_EP_H

#include <stdint.h>
#include "ring_buffer.h"

uint16_t usb_dc_ftdi_send_from_ringbuffer(Ring_Buffer_Type *rb, uint8_t ep);
int usb_dc_ftdi_receive_to_ringbuffer(Ring_Buffer_Type *rb, uint8_t ep);
void led_toggle(uint8_t idx);

#endif
