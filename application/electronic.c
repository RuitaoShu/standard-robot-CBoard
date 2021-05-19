/*
 * @Author: your name
 * @Date: 2021-05-18 21:40:58
 * @LastEditTime: 2021-05-19 07:52:43
 * @LastEditors: Please set LastEditors
 * @Description: In User Settings Edit
 * @FilePath: \standard_robot\application\electronic.c
 */
#include "electronic.h"
#include "struct_typedef.h"
#include "cmsis_os.h"

#include "bsp_usart.h"

#include "detect_task.h"
#include "remote_control.h"
#include "unpack_task.h"

//DIANCI dianci;


const RC_ctrl_t *electronic_rc;
//uint8_t stop_dat[]= {0x01,0x02,0x03,0x04,0x05};
//uint8_t charge_dat[]= {0x74,0xd0,0x02,0x03,0xb8};
//uint8_t shoot_dat[]= {0x74,0x01,0x02,0xe0,0xb8};
//uint8_t discharge_dat[]= {0x74,0x01,0xb0,0x03,0xb8};


electronic_t electronic;
// void electronic_read_init(void)
// {
//     HAL_UART_Receive_DMA(&huart6,dianci.buf,7);// 启动DMA接收
// }

//void stop_dianci(void)
//{
//    HAL_UART_Transmit_DMA(&huart6,stop_dat,5);// 启动DMA接收
//}

//void charge_dianci(void)
//{
//    while(dianci.now_voltage<dianci.expect_voltage) //期望电压由上位机控制
//    {
//        HAL_UART_Transmit_DMA(&huart6,charge_dat,5);// 启动DMA接收
//    }
//    stop_dianci();
//}

//void shoot_dianci(void)
//{
//    HAL_UART_Transmit_DMA(&huart6,shoot_dat,5);// 启动DMA接收
//    osDelay(1000);//延时1000ms后停止
//    stop_dianci();
//}

//void discharge_dianci(void)
//{
//    while(dianci.now_voltage<dianci.expect_voltage) //期望电压由上位机控制
//    {
//        HAL_UART_Transmit_DMA(&huart6,discharge_dat,5);// 启动DMA接收
//    }
//    stop_dianci();
//}
/**
 * @brief                   初始化电磁弹射
 * @param  electronic       My Param doc
 */
void electronic_init(electronic_t* electronic);

/**
 * @brief                   获取期望电压值
 * @param  electronic       My Param doc
 */
void read_exepert_voltage(electronic_t* electronic);

/**
 * @brief                   设置期望电压值
 * @param  electronic       My Param doc
 */
void set_exepert_voltage(electronic_t* electronic);

/**
 * @brief 读取电磁弹射板子的状态
 */
void read_actual_electronic_state(void);

/**
 * @brief                   设置电磁弹射板子的状态
 * @param  electronic       My Param doc
 */
void set_actual_electronic_state(electronic_t* electronic);
	
void electronic_task(void const * argument)  //电磁任务
{
    //wait a time
    //空闲一段时间
    vTaskDelay(500);
    //电磁弹射dma初始化
    //electronic_read_init();
    //stop_dianci();
    electronic_init(&electronic);
    while(1)
    {
        read_exepert_voltage(&electronic);
        set_exepert_voltage(&electronic);
        read_actual_electronic_state();
        set_actual_electronic_state(&electronic);
        osDelay(20);
        // switch(dianci.state)//state和expect_voltage由上位机来控制
        // {
        // case 0:
        //     stop_dianci();
        //     break;
        // case 1:
        //     charge_dianci();
        //     break;
        // case 2:
        //     discharge_dianci();
        //     break;
        // case 3:
        //     shoot_dianci();
        //     break;
        // }
    }
}

/**
 * @brief                   初始化电磁弹射
 * @param  electronic       My Param doc
 */
void electronic_init(electronic_t* electronic)
{
    //获取遥控器指针
    electronic_rc = get_remote_control_point();
    //初始化要发送的数据报的内容
    electronic->transmit_data[HEAD_CHANNEL] = HEAD;
    electronic->transmit_data[END_CHANNEL] = END;
}

/**
 * @brief                   获取期望电压值
 * @param  electronic       My Param doc
 */
void read_exepert_voltage(electronic_t* electronic)
{
	//读取遥控器的通道值
    electronic->rc_cap_value = electronic_rc->rc.ch[ELECTRONIC_CAP_CHANNEL];
    electronic->rc_shoot_value = electronic_rc->rc.s[ELECTRONIC_SHOOT_CHANNEL];
}

/**
 * @brief                   设置期望电压值
 * @param  electronic       My Param doc
 */
void set_exepert_voltage(electronic_t* electronic)
{
		//更据遥控器的值改变期望的电磁弹射电压值
    electronic->cap_change_value = electronic->rc_cap_value>>4;
    electronic->cap_expert_value += electronic->cap_change_value;
		//电磁弹射电压限幅
    if(electronic->cap_expert_value<MIN_ELECTRONIC_VALUE)
    {
        electronic->cap_expert_value = MIN_ELECTRONIC_VALUE;
    }
    if(electronic->cap_expert_value>MAX_ELECTRONIC_VALUE)
    {
        electronic->cap_expert_value = MAX_ELECTRONIC_VALUE;
    }
}

/**
 * @brief 读取电磁弹射板子的状态
 */
void read_actual_electronic_state()
{
    //启动电磁弹射板子的DMA接收	
    //HAL_UART_Receive_DMA(&huart6,dianci.buf,7);// 启动DMA接收
}

/**
 * @brief                   设置电磁弹射板子的状态
 * @param  electronic       My Param doc
 */
void set_actual_electronic_state(electronic_t* electronic)
{
    //控制射击状态
    if(electronic->rc_shoot_value == SHOOT)
    {
        electronic->transmit_data[STATE_CHANNEL] = SHOOT;
    }
    else
    {
        electronic->transmit_data[STATE_CHANNEL] = UNSHOOT;
    }
    //发送期望电容电量
    electronic->transmit_data[CAP_CHANNEL] = electronic->cap_expert_value;
    electronic->transmit_data[CAP_CHANNEL+1] = (electronic->cap_expert_value)>>8;
    //bcc校验
    electronic->transmit_data[BCC_CHANNEL] = check_bcc(electronic->transmit_data,END_CHANNEL-1);
    //DMA发送
    //HAL_UART_Transmit_DMA(&huart6,electronic->transmit_data,sizeof(electronic->transmit_data));
}
