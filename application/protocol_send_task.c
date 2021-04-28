/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       protocol_send_task.c/h
  * @brief      communication task,
  *             协议通讯任务
  * @note
  * @history
  *  Version    Date            Author					        Modification
  *  V1.0.0     Apr-11-2021     Yang-Zhengzhong         1. unfinished
  *  V1.0.0     Apr-22-2021     yzz                     beta finished
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  */



#include"protocol_send_task.h"
static uint8_t usb_buf[256];
extern uint8_t handshake_flag;




/*  新建fifo协议发送队列  */
// fifo_s_t protocol_send_fifo;
// uint8_t protocol_send_fifo_buf[PROTOCOL_FIFO_BUF_LENGTH];



/**
  * @brief          bcc异或校验
  * @param[in]      数据地址指针
  * @param[in]      校验数据个数
  * @retval         校验结果
  */
extern unsigned int check_bcc(unsigned char* data, unsigned int sum);
//{
//    unsigned char bcc_num = 0;
//    unsigned int i = 0;
//    while (i < sum)
//    {
//        bcc_num ^= *data;
//        data++;
//        i++;
//    }
//    return bcc_num;
//}


static void usb_printf(const char *fmt,...)
{
    static va_list ap;
    uint16_t len = 0;

    va_start(ap, fmt);

    len = vsprintf((char *)usb_buf, fmt, ap);

    va_end(ap);


    CDC_Transmit_FS(usb_buf, len);
}


/**
  * @brief          协议通讯任务
  * @param[in]      void
  * @retval         none
  */
void protocol_send_task(void const * argument)
{
    protocol_unpack* p_obj = &protocol_unpack_obj;

//	p_obj->protocol_struct->payload_length = 8;

    // //申请通信协议用fifo队列
    // fifo_s_init(&protocol_send_fifo, protocol_send_fifo_buf, PROTOCOL_FIFO_BUF_LENGTH);   
    // packet_config_init();
    p_obj->raw_buf[0] = 0x61;
    p_obj->raw_buf[1] = 0x78;
    p_obj->raw_buf[2] = 0xff;
    p_obj->raw_buf[3] = 0x05;
    p_obj->raw_buf[4] = 0x01;
    p_obj->raw_buf[5] = 0x0c;
    
    p_obj->raw_buf[6] = 0xff;
    p_obj->raw_buf[7] = 0x1e;
    p_obj->raw_buf[8] = 0x11;
    p_obj->raw_buf[9] = 0x22;
    p_obj->raw_buf[10] = 0x33;
    p_obj->raw_buf[11] = 0x44;
    p_obj->raw_buf[12] = 0x55;
    p_obj->raw_buf[13] = 0x66;
    
    p_obj->raw_buf[14] = 0xff;
    p_obj->raw_buf[15] = 0x19;
    p_obj->raw_buf[16] = 0x11;
    p_obj->raw_buf[17] = 0x22;
    
    p_obj->raw_buf[18] = 0xab;
    p_obj->raw_buf[19] = 0x6d;
	
	
	p_obj->velocity_message[0] = 0x1122;
	p_obj->velocity_message[1] = 0x3344;
	p_obj->velocity_message[2] = 0x5566;
	p_obj->yaw_message = 0x1122;

    while(handshake_flag){}
    usb_printf("3333");
    osDelay(2000);

    while(1)
    {
      p_obj->raw_buf[8] = p_obj->velocity_message[0] >> 8;
      p_obj->raw_buf[9] = (p_obj->velocity_message[0] << 8) >> 8;
      p_obj->raw_buf[10] = p_obj->velocity_message[1] >> 8;
      p_obj->raw_buf[11] = (p_obj->velocity_message[1] << 8) >> 8;
      p_obj->raw_buf[12] = p_obj->velocity_message[2] >> 8;
      p_obj->raw_buf[13] = (p_obj->velocity_message[2] << 8) >> 8;

      p_obj->raw_buf[16] = p_obj->yaw_message >> 8;
      p_obj->raw_buf[17] = (p_obj->yaw_message << 8) >> 8;


	  CDC_Transmit_FS(p_obj->raw_buf, 30);

      osDelay(500);
    }

    
}

