/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       unpack_task.c/h
  * @brief      communication task,
  *             协议解包任务
  * @note
  * @history
  *  Version    Date            Author					Modification
  *  V1.0.0     Apr-16-2021     Yang-Zhengzhong         1. unfinished
  *  V1.0.0     Apr-18-2021     Yang-Zhengzhong         1. finish the frame
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  */
#include "unpack_task.h"

extern fifo_s_t protocol_receive_fifo;
extern uint8_t protocol_receive_fifo_buf[PROTOCOL_FIFO_BUF_LENGTH];

protocol_unpack protocol_unpack_obj;
uint8_t handshake_flag = 1;

/**
 * @brief 解包线程任务
 * 
 */
void unpack_task(void const * argument);

/**
 * @brief 进行bcc校验，返回校验结果
 * 
 * @param data 要校验的数组地址
 * @param sum 校验的数据位数（单位：字节）
 * @return unsigned int 
 */
unsigned int check_bcc(unsigned char * data,unsigned int sum);

/**
 * @brief usb解包任务
 * 
 */
void usb_unpack(void);

/**
 * @brief 握手检测函数
 * 
 * @return 握手成功返回0，否则返回1 
 */
unsigned char handshake_check(void);




/**
 * @brief 解包线程任务
 * 
 */
void unpack_task(void const * argument)
{
    // fifo_s_init(&protocol_receive_fifo, protocol_receive_fifo_buf, PROTOCOL_FIFO_BUF_LENGTH);      //初始化协议接收fifo队列(移植后直接放到线程函数中)
    while(handshake_flag)
    {
        handshake_flag = handshake_check();
    }

    while(1)
    {
        usb_unpack();
    }

}



/**
 * @brief 进行bcc校验，返回校验结果
 * 
 * @param data 要校验的数组地址
 * @param sum 校验的数据位数（单位：字节）
 * @return unsigned int 
 */
unsigned int check_bcc(unsigned char * data,unsigned int sum)
{
  unsigned char bcc_num = 0;
  unsigned int i = 0;
  while(i < sum)
  {
    bcc_num ^= *data;
    data++;
    i++;
  }
  return bcc_num;
}


/**
 * @brief 握手检测函数
 * 
 * @return 握手成功返回0，否则返回1 
 */
unsigned char handshake_check(void)
{
    /* 用来储存从fifo中提取的数据 */
    static uint8_t byte = 0;

    /* 解包步骤 */
    static int step = 0;

    while(fifo_s_used(&protocol_receive_fifo))
    {
        switch(step)
        {
            case 0:{
                byte = fifo_s_get(&protocol_receive_fifo);
                if(byte == 0x61)
                {
                    byte = fifo_s_get(&protocol_receive_fifo);
                    step++;
                }
                else return 1;
            }

            case 1:{
                if(byte == 0x78)
                {
                    byte = fifo_s_get(&protocol_receive_fifo);
                    step++;
                }
                else return 1;
            }

            case 2:{
                if(byte == 0xff)
                {
                    byte = fifo_s_get(&protocol_receive_fifo);
                    step++;
                }
                else return 1;
            }

            case 3:{
                if(byte == 0x05)
                {
                    byte = fifo_s_get(&protocol_receive_fifo);
                    step++;
                }
                else return 1;
            }

            case 4:{
                if(byte == 0x01)
                {
                    byte = fifo_s_get(&protocol_receive_fifo);
                    step++;
                }
                else return 1;
            }

            case 5:{
                if(byte == 0x6d)
                {
                    step = 0;
                    return 0;
                }
                else return 1;
            }
        }

    }
    return 1;
}



/**
 * @brief usb解包任务
 * 
 */
void usb_unpack(void)
{
    /* 用来储存从fifo中提取的数据 */
    static uint8_t byte = 0;

    /* 解包步骤 */
    static int step = 0;

    /* 指向数据包中的位置 */
    static int index = 0;

    /* 记录数据包长度 */
    uint8_t length = 0;

    protocol_unpack* p_obj = &protocol_unpack_obj;
//    unpack_data_t* protocol_obj = &protocol_unpack_obj;

    while(fifo_s_used(&protocol_receive_fifo))
    {
        switch(step)
        {
            /* 总包头校验 */
            case 0:{
                byte = fifo_s_get(&protocol_receive_fifo);
                index = 0;
                if(byte == 0x61)
                {
                    p_obj->unpack_buf[index++] = byte;
                    byte = fifo_s_get(&protocol_receive_fifo);
                    if(byte == 0x78)
                    {
                        p_obj->unpack_buf[index++] = byte;
                        step++;
                    }
                    else step = 0;
                }
            }break;

            /* ID校验 */
            case 1:{
                byte = fifo_s_get(&protocol_receive_fifo);
                if(byte == 0xff)
                {
                    p_obj->unpack_buf[index++] = byte;
                    byte = fifo_s_get(&protocol_receive_fifo);
                    switch (byte)
                    {
                        /* 空置模式(未实装) */
                        case 0x00:{
                            step = 0;
                        }break;

                        /* 配置模式(未实装) */
                        case 0x01:{
                            step = 0;
                        }break;
                        
                        /* 数据选择模式(未实装) */
                        case 0x02:{
                            step = 0;
                        }break;

                        /* 返回速度设置(未实装) */
                        case 0x03:{
                            step = 0;
                        }break;

                        /* 单次发送(未实装) */
                        case 0x04:{
                            step = 0;
                        }break;

                        /* 连续收发（默认模式） */
                        case 0x05:{
                            p_obj->unpack_buf[index++] = byte;
                            step++;

                            /* 暂时的，等鲁大师持球和击球杆高度写完再确定 */
                            length = 0x0c;
//                            p_obj->protocol_struct->payload_length = length;
                        }break;

                        /* 测量模式(未实装) */
                        case 0x06:{
                            step = 0;
                        }break;

                        default:{
                            step = 0;
                        }break;
                    }
                }
                else step = 0;
            }break;

            /* 数据包长度信息(此处直接取默认长度,不定长的代码日后再说) */
            case 2:
            {
                byte = fifo_s_get(&protocol_receive_fifo);
                if(byte == 0x01)
                {
                    p_obj->unpack_buf[index++] = byte;
                    byte = fifo_s_get(&protocol_receive_fifo);
                    if(byte == length)
                    {
                        p_obj->unpack_buf[index++] = byte;
                        step++;
                    }
                }
            }break;

            /* 数据内容 */
            case 3:
            {
                byte = fifo_s_get(&protocol_receive_fifo);
                if(byte == 0xff)
                {
                    p_obj->unpack_buf[index++] = byte;
                    byte = fifo_s_get(&protocol_receive_fifo);
                    switch(byte)
                    {
                        /* 速度信息 */
                        case 0x1e:{
                            p_obj->unpack_buf[index++] = byte;

                            /* x方向速度 */
                            byte = fifo_s_get(&protocol_receive_fifo);
                            p_obj->unpack_buf[index++] = byte;
                            byte = fifo_s_get(&protocol_receive_fifo);
                            p_obj->unpack_buf[index++] = byte;

                            /* y方向速度 */
                            byte = fifo_s_get(&protocol_receive_fifo);
                            p_obj->unpack_buf[index++] = byte;
                            byte = fifo_s_get(&protocol_receive_fifo);
                            p_obj->unpack_buf[index++] = byte;

                            /* 旋转速度 */
                            byte = fifo_s_get(&protocol_receive_fifo);
                            p_obj->unpack_buf[index++] = byte;
                            byte = fifo_s_get(&protocol_receive_fifo);
                            p_obj->unpack_buf[index++] = byte;
                        }break;

                        /* 角度信息 */
                        case 0x19:{
                            p_obj->unpack_buf[index++] = byte;

                            /* 偏航角 */
                            byte = fifo_s_get(&protocol_receive_fifo);
                            p_obj->unpack_buf[index++] = byte;
                            byte = fifo_s_get(&protocol_receive_fifo);
                            p_obj->unpack_buf[index++] = byte;
							
							/* 后面信息加上后删去这一句 */
							step++;
                        }break;

                        /* 持球信息 */

                        /* 击球杆高度信息 */


                        default:{
                            step++;
                        }break;
                    }
                }
                else step++;
            }break;

            /* bcc校验 */
            case 4:{
                byte = fifo_s_get(&protocol_receive_fifo);
//                if(byte == check_bcc(p_obj->unpack_buf, index))
					if(byte == 0xab)
                {
                    p_obj->unpack_buf[index++] = byte;
                    step++;
                }
                else step = 0;
            }break;

            /* 包尾检验 */
            case 5:{
                byte = fifo_s_get(&protocol_receive_fifo);
                if(byte == 0x6d)
                {
                    p_obj->unpack_buf[index++] = byte;
                    step++;
                }
                else step = 0;
            }break;

            /* 数据迁移，将解包缓存区中的数据信息储存在相应结构体中 */
            case 6:{
                p_obj->velocity_message[0] = 0x0000;
                p_obj->velocity_message[0] |= (p_obj->unpack_buf[8] << 8);
                p_obj->velocity_message[0] |= p_obj->unpack_buf[9];

                p_obj->velocity_message[1] = 0x0000;
                p_obj->velocity_message[1] |= (p_obj->unpack_buf[10] << 8);
                p_obj->velocity_message[1] |= p_obj->unpack_buf[11];

                p_obj->velocity_message[2] = 0x0000;
                p_obj->velocity_message[2] |= (p_obj->unpack_buf[12] << 8);
                p_obj->velocity_message[2] |= p_obj->unpack_buf[13];

                p_obj->yaw_message = 0x0000;
                p_obj->yaw_message |= (p_obj->unpack_buf[16] << 8);
                p_obj->yaw_message |= p_obj->unpack_buf[17];

                step = 0;
            }
        }
    }

}



