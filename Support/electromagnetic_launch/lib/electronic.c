/*
 * @Author: your name
 * @Date: 2021-05-18 17:29:54
 * @LastEditTime: 2021-05-18 20:52:29
 * @LastEditors: Please set LastEditors
 * @Description: In User Settings Edit
 * @FilePath: \electromagnetic_launch\lib\diancitanshe.c
 */
#include "electronic.h"


void START_CHARGING(void) 
{
	HAL_GPIO_WritePin(CHARGE_GPIO_Port,CHARGE_Pin,GPIO_PIN_SET);
	OLED_ShowString(80,2," ",16);
	OLED_ShowString(80,2,"Y",16);
}

void STOP_CHARGING(void)
{
	HAL_GPIO_WritePin(CHARGE_GPIO_Port,CHARGE_Pin,GPIO_PIN_RESET);
	OLED_ShowString(80,2," ",16);
	OLED_ShowString(80,2,"N",16);
}

void START_DISCHARGING(void)
{
	HAL_GPIO_WritePin(FANGDIAN_GPIO_Port,FANGDIAN_Pin,GPIO_PIN_SET);
	OLED_ShowString(80,4," ",16);
	OLED_ShowString(80,4,"Y",16);
}
		
void STOP_DISCHARGING(void)
{
	HAL_GPIO_WritePin(FANGDIAN_GPIO_Port,FANGDIAN_Pin,GPIO_PIN_RESET);
	OLED_ShowString(80,4," ",16);
	OLED_ShowString(80,4,"N",16);
}

void START_SHOOTING(void)
{
	HAL_GPIO_WritePin(IGBT_GPIO_Port,IGBT_Pin,GPIO_PIN_SET);
	OLED_ShowString(80,6," ",16);
	OLED_ShowString(80,6,"Y",16);
}

void STOP_SHOOTING(void)
{
	HAL_GPIO_WritePin(IGBT_GPIO_Port,IGBT_Pin,GPIO_PIN_RESET);
	OLED_ShowString(80,6," ",16);
	OLED_ShowString(80,6,"N",16);
}

void mcu_control()
{
			if(received_data[1]==0xd0)
			{
				START_CHARGING();
			}
			else
			{
				STOP_CHARGING();
			}
			
			if(received_data[2]==0xb0)
			{
				START_DISCHARGING();
			}
			else
			{
				STOP_DISCHARGING();
			}
			
			if(received_data[3]==0xe0)
			{
				START_SHOOTING();
			}
			else
			{
				STOP_SHOOTING();
			}
}

void exti_control()
{
	if(CHARGE_VALUE==GPIO_PIN_RESET)
			{
				START_CHARGING();
			}
			else
			{
				STOP_CHARGING();
			}
			
			if(DISCHARGE_VALUE==GPIO_PIN_RESET)
			{
				START_DISCHARGING();
			}
			else
			{
				STOP_DISCHARGING();
			}
			
			if(SHOOT_VALUE==GPIO_PIN_RESET)
			{
				START_SHOOTING();
			}
			else
			{
				STOP_SHOOTING();
			}
}


void electronic_dispatch()
{
		if(control_source==CONTROLED_BY_MCU)
		{
      mcu_control();
		}
		
		else if(control_source==CONTROLED_BY_EXTI)
		{
      exti_control();
		}		
}
/*
			if(shoot_data[1]==1)
		{
		greenlight=1;
		shoot=1;
		}
		else
		{
		greenlight=0;
		shoot=0;
		}


		if(button2==0)//按键2被按下
		{
		chongdian=1;
		} 
		if(button2==1)//按键2未被按下
		{
		chongdian=0;
		}

		if(button1==0)//按键1被按下
		{
		fangdian=1;
		bluelight=1;
		} 
		if(button1==1)//按键1未被按下
		{
		fangdian=0;
		bluelight=0;
		}
		
*/
