#include "hal_usb.h"
#include "hal_mtimer.h"
#include "bflb_platform.h"
#include "bl702_usb.h"
#include "usbd_core.h"
#include "usbd_ftdi.h"
#include "ring_buffer.h"
#include "ftdi_ep.h"

/************************  USB UART logic for latency timer  ************************/
static volatile uint32_t temp_tick2 = 0;	//tick for uart port
static volatile uint32_t temp_tick1 = 0;	//tick for jtag port
static uint64_t last_send[2] = {0, 0};

// UART RX -> USB IN
uint16_t usb_dc_ftdi_send_from_ringbuffer(Ring_Buffer_Type *rb, uint8_t ep)
{
    uint8_t ep_idx;
    uint8_t channel;
    uint32_t timeout = 0x00FFFFFF;

    ep_idx = USB_EP_GET_IDX(ep);
    channel = (ep_idx - 1) / 2;
    /* Check if IN ep */
    if (USB_EP_GET_DIR(ep) != USB_EP_DIR_IN)
    {
        return -USB_DC_EP_DIR_ERR;
    }

    while (!USB_Is_EPx_RDY_Free(ep_idx))
    {
        timeout--;
        if (!timeout)
        {
            MSG("ep%d wait free timeout\r\n", ep);
            return -USB_DC_EP_TIMEOUT_ERR;
        }
    }

    uintptr_t addr = USB_BASE + 0x118 + (ep_idx - 1) * 0x10;

    if ((USB_Get_EPx_TX_FIFO_CNT(ep_idx) == USB_FS_MAX_PACKET_SIZE) && Ring_Buffer_Get_Length(rb))
    {
        uint8_t ftdi_header[2] = {0x31,0x60};
        memcopy_to_fifo((void *)addr,ftdi_header,2);
        Ring_Buffer_Read_Callback(rb, USB_FS_MAX_PACKET_SIZE-2, memcopy_to_fifo, (void *)addr);
        USB_Set_EPx_Rdy(ep_idx);
		led_toggle(0);	//RX indication
		last_send[channel] = mtimer_get_time_us();
        return 0;
    }
    else
    {
		/*uint64_t Latency_Timer = (ep_idx - 1)==0?usbd_ftdi_get_latency_timer1():usbd_ftdi_get_latency_timer2();	//超时才发
		if(mtimer_get_time_us()-last_send>Latency_Timer*1000) {
			uint8_t ftdi_header[2] = {0x31,0x60};       
			memcopy_to_fifo((void *)addr,ftdi_header,2);
			USB_Set_EPx_Rdy(ep_idx);
			last_send[channel] = mtimer_get_time_us();
			//MSG("Port%d refresh\r\n", ep_idx);
			return -USB_DC_RB_SIZE_SMALL_ERR;
		}*/
		
        if(ep == CDC_IN_EP) //UART
        {
            if((uint32_t)(usbd_ftdi_get_sof_tick()-temp_tick2) >= usbd_ftdi_get_latency_timer2())
            {
                uint8_t ftdi_header[2] = {0x31,0x60};     
                temp_tick2 = usbd_ftdi_get_sof_tick();                 
                memcopy_to_fifo((void *)addr,ftdi_header,2);
                USB_Set_EPx_Rdy(ep_idx);
            }
        }
		else if (ep == JTAG_IN_EP)	//0x81, JTAG
        {
			if(mtimer_get_time_us()-last_send[channel]>1000)
            {
				uint8_t ftdi_header[2] = {0x31,0x60};     
				temp_tick1 = usbd_ftdi_get_sof_tick();  				
				memcopy_to_fifo((void *)addr,ftdi_header,2);
				USB_Set_EPx_Rdy(ep_idx);
			}
        }
        return -USB_DC_RB_SIZE_SMALL_ERR; 
    }

}

// USB OUT -> UART TX
int usb_dc_ftdi_receive_to_ringbuffer(Ring_Buffer_Type *rb, uint8_t ep)
{
    uint8_t ep_idx;
    uint8_t recv_len;
    uint32_t timeout = 0x00FFFFFF;
    static bool overflow_flag[8] = {false};

    /* Check if OUT ep */
    if (USB_EP_GET_DIR(ep) != USB_EP_DIR_OUT)
    {
        //USB_DC_LOG_ERR("Wrong endpoint direction\r\n");
        return -USB_DC_EP_DIR_ERR;
    }

    ep_idx = USB_EP_GET_IDX(ep);

    while (!USB_Is_EPx_RDY_Free(ep_idx))
    {
        timeout--;
        if (!timeout)
        {
            //USB_DC_LOG_ERR("ep%d wait free timeout\r\n", ep);
            return -USB_DC_EP_TIMEOUT_ERR;
        }
    }
    recv_len = USB_Get_EPx_RX_FIFO_CNT(ep_idx);
    
    /*if rx fifo count equal 0,it means last is send nack and ringbuffer is smaller than 64,
    * so,if ringbuffer is larger than 64,set ack to recv next data.
    */
    if(overflow_flag[ep_idx] && (Ring_Buffer_Get_Empty_Length(rb)>64) && (!recv_len))
    {
        overflow_flag[ep_idx] = false;
        USB_Set_EPx_Rdy(ep_idx);
        return 0;
    }
    else
    {
        uintptr_t addr = USB_BASE + 0x11C + (ep_idx - 1) * 0x10;
        Ring_Buffer_Write_Callback(rb, recv_len, fifocopy_to_mem, (void *)addr);

        if(Ring_Buffer_Get_Empty_Length(rb) < 64)
        {
            overflow_flag[ep_idx] = true;
            return -USB_DC_RB_SIZE_SMALL_ERR;
        }
        USB_Set_EPx_Rdy(ep_idx);
        return 0;
    }
}
