#include "hal_usb.h"
#include "usbd_core.h"
#include "usbd_ftdi.h"
#include "ring_buffer.h"
#include "mpsse.h"

#define JTAG_TX_BUFFER_SIZE (1 * 1024)
#define JTAG_USB_MAX_PACKET_SIZE (64)

uint8_t jtag_tx_buffer[JTAG_TX_BUFFER_SIZE] __attribute__((section(".tcm_data")));
Ring_Buffer_Type jtag_tx_rb;

static uint8_t jtag_rx_buffer[JTAG_USB_MAX_PACKET_SIZE] __attribute__((section(".tcm_data")));
static volatile uint32_t jtag_rx_len = 0;
static volatile uint32_t jtag_rx_pos __attribute__((section(".tcm_data")));
static volatile uint32_t jtag_received_flag __attribute__((section(".tcm_data"))) = false;

static struct mpsse mpsse __attribute__((section(".tcm_data")));

extern struct device *usb_fs;

static void rb_lock(void)
{
    //disable_irq(); //no need disable irq as it is already disable in big loop
}

static void rb_unlock(void)
{
    //enable_irq();
}

void mpsse_respond(const uint8_t *data, uint32_t len)
{
    Ring_Buffer_Write(&jtag_tx_rb, data, len);
}

uint32_t mpsse_response_space(void)
{
    return Ring_Buffer_Get_Empty_Length(&jtag_tx_rb);
}

void jtag_ringbuffer_init(void)
{
    memset(jtag_tx_buffer, 0, JTAG_TX_BUFFER_SIZE);
    /* init ring_buffer */
    Ring_Buffer_Init(&jtag_tx_rb, jtag_tx_buffer, JTAG_TX_BUFFER_SIZE, rb_lock, rb_unlock);
    mpsse_init(&mpsse);
}

void jtag_mpsse_reset(void)
{
    Ring_Buffer_Reset(&jtag_tx_rb);
    jtag_rx_len = 0;
    jtag_rx_pos = 0;
    jtag_received_flag = false;
    mpsse_init(&mpsse);
}

void usbd_cdc_jtag_out(uint8_t ep)
{
    uint32_t chunk;

    if (!jtag_received_flag) {
        usbd_ep_read(ep, jtag_rx_buffer, JTAG_USB_MAX_PACKET_SIZE, &chunk);

        if (chunk == 0) {
            return;
        }

        jtag_rx_len = chunk;
        jtag_rx_pos = 0;
        jtag_received_flag = true;
    }
}

extern uint16_t usb_dc_ftdi_send_from_ringbuffer(struct device *dev, Ring_Buffer_Type *rb, uint8_t ep);
void usbd_cdc_jtag_in(uint8_t ep)
{
    usb_dc_ftdi_send_from_ringbuffer(usb_fs, &jtag_tx_rb, ep);
}

ATTR_CLOCK_SECTION void jtag_process(void)
{
    if (!jtag_received_flag) {
        return;
    }

    /* Execute the USB packet without interruption, up to the first response
     * that does not fit; the IN endpoint drains the ring meanwhile and the
     * OUT endpoint stays NAKed until the packet is consumed. */
    cpu_global_irq_disable();
    jtag_rx_pos += mpsse_execute(&mpsse, jtag_rx_buffer + jtag_rx_pos,
                                 jtag_rx_len - jtag_rx_pos);

    if (jtag_rx_pos >= jtag_rx_len) {
        jtag_received_flag = false;
        usbd_ep_read(0x02, NULL, 0, NULL);
    }
    cpu_global_irq_enable();
}
