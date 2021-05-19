/*
 * @Author: your name
 * @Date: 2021-05-18 17:29:54
 * @LastEditTime: 2021-05-18 20:53:48
 * @LastEditors: Please set LastEditors
 * @Description: In User Settings Edit
 * @FilePath: \electromagnetic_launch\lib\diancitanshe.h
 */
#ifndef __ELECTRONIC_H__
#define __ELECTRONIC_H__

#include "main.h"
#include "olediic.h"

#define CHARGE_VALUE 		HAL_GPIO_ReadPin(KEY0_GPIO_Port,KEY0_Pin)
#define DISCHARGE_VALUE		HAL_GPIO_ReadPin(KEY1_GPIO_Port,KEY1_Pin)
#define SHOOT_VALUE		HAL_GPIO_ReadPin(KEY2_GPIO_Port,KEY2_Pin)

#define CONTROLED_BY_MCU 1
#define CONTROLED_BY_EXTI 0

void START_CHARGING(void);
void STOP_CHARGING(void);
void START_DISCHARGING(void);
void STOP_DISCHARGING(void);
void START_SHOOTING(void);
void STOP_SHOOTING(void);
void mcu_control(void);
void exti_control(void);
void electronic_dispatch(void);

extern uint8_t received_data[5];
extern uint8_t transmit_data[7];
extern uint8_t control_source;
#endif
