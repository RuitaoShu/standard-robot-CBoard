/**
 * @file protocol_receive_task.c
 * @author yzz 
 * @brief 
 * @version 0.1
 * @date 2021-04-17
 * 
 * @copyright Copyright (c) 2021
 * 
 */

#include "protocol_receive_task.h"

/* fifo协议接收队列 */
fifo_s_t protocol_receive_fifo;
uint8_t protocol_receive_fifo_buf[PROTOCOL_FIFO_BUF_LENGTH];
uint8_t usb_rcv_buf[256] = {0};

uint32_t payload_len[1] = {0};
// extern protocol_unpack_t protocol_unpack_obj;



/**
 * @brief 不断接受usb信息并存储到接收fifo中
 * 
 */
void protocol_receive_task(void const * argument)
{
    fifo_s_init(&protocol_receive_fifo, protocol_receive_fifo_buf, PROTOCOL_FIFO_BUF_LENGTH);
    protocol_unpack* protocol_obj = &protocol_unpack_obj;
	payload_len[0] = 60;

    while (1)
    {
        if(CDC_Receive_FS(usb_rcv_buf, payload_len) == USBD_OK)
            if(usb_rcv_buf[0])
            {
                fifo_s_puts(&protocol_receive_fifo, (char*)usb_rcv_buf, payload_len[0]);

                /* 在MDK中改成memset */
				memset(usb_rcv_buf, 0, 128);
//                for(int i = 0; i < 128 ; i++)
//                {    
//                    usb_rcv_buf[i] = 0;
//                }
            }
    }
}


