/**
 * @file dcts.h
 * @brief
 * @author HeYingmeng (XiaoMengmeng@lanmeng.com)
 * @version 1.0
 * @date 2022-01-17
 *
 * @copyright Copyright (c) 2022  蓝萌电子
 *
 * @par 修改日志:
 */
#ifndef __DCTS_H__
#define __DCTS_H__

#include "main.h"

#define USART_REC_LEN  			200  	//定义最大接收字节数 200
#define DATA_LENGTH (USART_RX_STA&0x3fff)//得到此次接收到的数据长度

void Reset_DCTS(void);
void Shoot(void);
void Discharge(void);
void Charge(void);
void Init_DCTS(void);
void Data_Handling(void);
void Key_Handling(void);

#endif
