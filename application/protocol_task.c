/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       protocol_task.c/h
  * @brief      communication task,
  *             协议通讯任务
  * @note
  * @history
  *  Version    Date            Author					Modification
  *  V1.0.0     Apr-11-2021     Yang-Zhengzhong         1. unfinished
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  */


/************************  记得把protocol_task中发送方式由IIC改成USB，改完可删去这条注释  **************************/

#include"protocol_task.h"
#include "cmsis_os.h"
#include "usb_task.h"
#include "fifo.h"
#include "protocol.h"


unsigned char process_num = NONE_MODE;/*显示例程状态*/
unsigned char sscp_mac = NONE_SSCP;/*this variable is the state of sscp*/

/*below is our channel of sscp*/
unsigned char measure_channel = 0xa1;
unsigned char message_channel = 0xa2;
unsigned char fifo_status_channel = 0xa3;
unsigned char response_channel = 0xa4;
unsigned char clear_channel = 0xa5;
/*below is buffer of each channel*/
unsigned char message_buffer[1024] = { 0 };
unsigned char recieve_fifo_status_buffer[10] = { 0 };
unsigned char recieve_response_buffer[1024] = { 0 };
unsigned char recieve_measure_buffer[1024] = { 0 };

unsigned int response_byte = 0;/*this variable is used to load value of unread_bytes_response in fifo_status*/
unsigned int measure_byte = 0; /*this variable is used to load value of unread_bytes_measure in fifo_status*/

unsigned int packet_length = 0;/*this variable is used to load the payload length of measure packet*/

unsigned char send_over = 0;

/*各信息的储存数组*/
unsigned char switch_config[512] = { 0 };
unsigned char set_packet_config[512] = { 0 };
unsigned char set_odr[512] = { 0 };
unsigned char get_packet_config[512] = { 0 };
unsigned char switch_measure[512] = { 0 };


/*  新建fifo协议发送队列  */
fifo_s_t protocol_send_fifo;
uint8_t protocol_send_fifo_buf[PROTOCOL_FIFO_BUF_LENGTH];



union                                                   //联合体 设置回报速率    a union to set the odr
{
    unsigned short odr;
    unsigned char odr_char[2];
}update_rate;

union                                                   //数据包配置联合体      a union to unpack the packet
{
    unsigned short Packet_name_short;
    unsigned char Packet_name_char[2];
}packet_config_array[PACKET_NUM];


unsigned short packet_session[PACKET_NUM] =                     //数据包类型注册表 可以通过修改注册表来扩展数据包通信 register of packet type
{
SESSION_NAME_RAW_ACC,
SESSION_NAME_RAW_GYRO,
SESSION_NAME_RAW_MAG,
SESSION_NAME_CAL_ACC,
SESSION_NAME_KAL_ACC,
SESSION_NAME_LINEAR_ACC,
SESSION_NAME_HEAVE_MOTION,
SESSION_NAME_DELTA_V_ACC,
SESSION_NAME_CAL_GYRO,
SESSION_NAME_KAL_GYRO,
SESSION_NAME_DELTA_Q_GYRO,
SESSION_NAME_CAL_MAG,
SESSION_NAME_KAL_MAG,
SESSION_NAME_MAG_DEV,
SESSION_NAME_MAG_DIS_PCT,
SESSION_NAME_CAL_BARO,
SESSION_NAME_KAL_BARO,
SESSION_NAME_QUAT,
SESSION_NAME_EULER,
SESSION_NAME_ROTATION_M,
SESSION_NAME_POSITION_ALTITUDE,
SESSION_NAME_POSITION_ECEF,
SESSION_NAME_POSITION_LATLON,
SESSION_NAME_POSITION_VELOCITY,
SESSION_NAME_POSITION_DISTANCE,
SESSION_NAME_PACKET_COUNTER,
SESSION_NAME_UTC_TIME,
SESSION_NAME_OS_TIME,
SESSION_NAME_SAMPLE_TIME_FINE,
SESSION_NAME_SAMPLE_TIME_COARSE,
SESSION_NAME_ITOW,
SESSION_NAME_DELTA_T,
SESSION_NAME_STATUS_WORD,
SESSION_NAME_RSSI,
SESSION_NAME_CPU_USAGE,
};

unsigned char packet_mux[PACKET_NUM] = { 0 };











/**
  * @brief          初始化，进行注册表登录
  * @param[in]      void
  * @retval         none
  */
void packet_config_init(void)
{
    unsigned int i = 0;
    for (i = 0; i < 42; i++)
    {
        packet_config_array[i].Packet_name_short = packet_session[i];
    }
}

/**
  * @brief          计算数据包长度并初始化数据包
  * @param[in]      数据包地址指针
  * @retval         数据包长度
  */
unsigned int  packet_config(unsigned char* packet)
{
    unsigned int i = 0, payload_len = 0;

    for (i = 0; i < PACKET_NUM; i++)
    {
        if (packet_mux[i])
        {
            packet[payload_len++] = 0xff;
            packet[payload_len++] = 0xff;
            packet_config_array[i].Packet_name_short |= 0x8000;
            packet[payload_len++] = packet_config_array[i].Packet_name_char[0];
            packet[payload_len++] = packet_config_array[i].Packet_name_char[1];
        }
        else
        {
            packet_config_array[i].Packet_name_short &= 0x7fff;
        }
    }

    return payload_len;
}


/**
  * @brief          bcc异或校验
  * @param[in]      数据地址指针
  * @param[in]      校验数据个数
  * @retval         校验结果
  */
unsigned int check_bcc(unsigned char* data, unsigned int sum)
{
    unsigned char bcc_num = 0;
    unsigned int i = 0;
    while (i < sum)
    {
        bcc_num ^= *data;
        data++;
        i++;
    }
    return bcc_num;
}



/**
  * @brief          协议通讯任务
  * @param[in]      void
  * @retval         none
  */
void protocol_task(void)
{
    static unsigned int index = 0, payload_len = 0;

    fifo_s_init(&protocol_send_fifo, protocol_send_fifo_buf, PROTOCOL_FIFO_BUF_LENGTH);   //申请通信协议用fifo队列
    packet_config_init();

    process_num = SWITCH_TO_CONFIG;
    send_over = 1;

    while (1)
    {

        if (send_over)
        {
            index = 0;
            if (process_num == SWITCH_TO_CONFIG)
            {
                send_over = 0;
                //when you want send a message with sscp
                //you should build a buffer,maybe named "message_buffer"
                //the first element must be the message channel (0xa1)
                //you can add the protocol that we provide follow the channel
                //below is a sample of send "SwitchToConfigMode" 

                memcpy(message_buffer, &message_channel, 1);/*this is our message channel of SSCP*/

                switch_config[index++] = 0x41;/*    0x41 0x78 is our protocol header   */
                switch_config[index++] = 0x78;/*                                       */
                switch_config[index++] = 0xff;/*    0xff is our protocol maddr         */
                switch_config[index++] = 0x01;/*    0x01 is our protocol class ID      */
                switch_config[index++] = 0x02;/*    0x02 is our protocol message ID    */
                switch_config[index++] = 0x00;/*    0x00 is our protocol payload length*/
                switch_config[index] = check_bcc(switch_config, index);/*this is our protocol CRC, you can use the function*/
                index++;                                              /*check_bcc to get the value                        */
                switch_config[index] = 0x6d;  /*    0x6d is our protocol tail          */
                memcpy(message_buffer + 1, switch_config, index + 1);

                //HAL_I2C_Master_Transmit_IT(&hi2c1, IIC_ADDR, message_buffer, index + 2);/*you can send this message by IIC*/
                usb_printf("%s", message_buffer);/*  好像也不能这样发，总之先放在这，之后再改，每32字节发送一次比较好。。。  */

                sscp_mac = SEND_MESSAGE;
            }
            else if (process_num == SET_DATA_PACKET)
            {
                send_over = 0;
                memcpy(message_buffer, &message_channel, 1);

                /*you can select the packet whitch you want use packet_mux[x],1 means enable the packet x*/
                /*for example, you want choose temperature,raw acc,raw gyro,raw mag,you can do like below*/
                packet_mux[TEMPERATURE] = 1;
                packet_mux[RAW_ACC] = 1;
                packet_mux[RAW_GYRO] = 1;
                packet_mux[RAW_MAG] = 1;


                set_packet_config[index++] = 0x41;
                set_packet_config[index++] = 0x78;
                set_packet_config[index++] = 0xff;
                set_packet_config[index++] = 0x06;
                set_packet_config[index++] = 0x0a;

                /*this function is used to build the payload of message "SetDataPacketConfig"*/
                /*this function will return the payload len of message "SetDataPacketConfig" */
                payload_len = packet_config(set_packet_config + 6);

                set_packet_config[index++] = payload_len;
                index += payload_len;
                set_packet_config[index] = check_bcc(set_packet_config, index);
                index++;
                set_packet_config[index] = 0x6d;

                memcpy(message_buffer + 1, set_packet_config, index + 1);
                HAL_I2C_Master_Transmit_IT(&hi2c1, IIC_ADDR, message_buffer, index + 2);
                sscp_mac = SEND_MESSAGE;

            }
            else if (process_num == SET_ODR)
            {
                send_over = 0;
                memcpy(message_buffer, &message_channel, 1);
                set_odr[index++] = 0x41;
                set_odr[index++] = 0x78;
                set_odr[index++] = 0xff;
                set_odr[index++] = 0x04;
                set_odr[index++] = 0x10;
                set_odr[index++] = 0x02;
                update_rate.odr = 100;
                set_odr[index++] = update_rate.odr_char[0];
                set_odr[index++] = update_rate.odr_char[1];
                set_odr[index] = check_bcc(set_odr, index);
                index++;
                set_odr[index] = 0x6d;


                memcpy(message_buffer + 1, set_odr, index + 1);
                HAL_I2C_Master_Transmit_IT(&hi2c1, IIC_ADDR, message_buffer, index + 2);
                sscp_mac = SEND_MESSAGE;

            }
            else if (process_num == GET_DATA_PACKET)
            {
                send_over = 0;
                memcpy(message_buffer, &message_channel, 1);
                get_packet_config[index++] = 0x41;
                get_packet_config[index++] = 0x78;
                get_packet_config[index++] = 0xff;
                get_packet_config[index++] = 0x06;
                get_packet_config[index++] = 0x0b;
                get_packet_config[index++] = 0x00;
                get_packet_config[index] = check_bcc(get_packet_config, index);
                index++;
                get_packet_config[index] = 0x6d;


                memcpy(message_buffer + 1, get_packet_config, index + 1);
                HAL_I2C_Master_Transmit_IT(&hi2c1, IIC_ADDR, message_buffer, index + 2);
                sscp_mac = SEND_MESSAGE;

            }
            else if (process_num == SWITCH_TO_MEASURE)
            {
                send_over = 0;
                memcpy(message_buffer, &message_channel, 1);
                switch_measure[index++] = 0x41;
                switch_measure[index++] = 0x78;
                switch_measure[index++] = 0xff;
                switch_measure[index++] = 0x01;
                switch_measure[index++] = 0x03;
                switch_measure[index++] = 0x00;
                switch_measure[index] = check_bcc(switch_measure, index);
                index++;
                switch_measure[index] = 0x6d;
                memcpy(message_buffer + 1, switch_measure, index + 1);
                HAL_I2C_Master_Transmit_IT(&hi2c1, IIC_ADDR, message_buffer, index + 2);
                sscp_mac = SEND_MESSAGE;

            }
            else if (process_num == MEASURE_MODE)
            {
                send_over = 0;

                HAL_I2C_Master_Sequential_Transmit_IT(&hi2c1, IIC_ADDR, &measure_channel, 1, I2C_NEXT_FRAME);
                sscp_mac = GET_MEASURE;

            }

        }

    }
}


/**
  * @brief          解包USB返回的数据          之后另起一个线程专门解包，在这写完移植过去
  * @param[in]      void
  * @retval         none
  */
unpack_data_t protocol_unpack_obj;
/*  新建fifo协议发送队列  */
fifo_s_t protocol_receive_fifo;
uint8_t protocol_receive_fifo_buf[PROTOCOL_FIFO_BUF_LENGTH];
void usb_unpack(void)
{
    uint8_t byte = 0;
    unpack_data_t* protocol_obj = &protocol_unpack_obj;

    fifo_s_init(&protocol_receive_fifo, protocol_receive_fifo_buf, PROTOCOL_FIFO_BUF_LENGTH);      //初始化协议接收fifo队列(移植后直接放到线程函数中)

    while (fifo_s_used(unpack_fifo))
    {
        byte = fifo_s_get(&protocol_receive_fifo);
        switch (protocol_obj->unpack_step)                      //判断解包步骤
        {
            case STEP_HEADER_SOF:                                 //包头校验
            {
                if (byte == 0x41)
                {
                    protocol_obj->protocol_packet[p_obj->index++] = byte;
                    byte = fifo_s_get(&protocol_receive_fifo);
                    if (byte == 0x78)
                    {
                        protocol_obj->unpack_step = STEP_LENGTH_LOW;
                        protocol_obj->protocol_packet[p_obj->index++] = byte;
                    }
                    else protocol_obj->index = 0;
                }
                else protocol_obj->index = 0;
            }break;

            case STEP_LENGTH_LOW:                               //宏定义直接拿来用了，这一步实际上在校验地址和ID
            {
                byte = fifo_s_get(&protocol_receive_fifo);
                if (byte == 0xff)    //协议maddr校验通过
                {
                    byte = fifo_s_get(&protocol_receive_fifo);
                    if (byte == 0x01)        //校验类别ID
                    {

                    }
                }
            }
        }
    }


    if (CDC_Receive_FS(usb_rcv_buf, len) == USBD_OK)
        if (usb_rcv_buf[0])


}