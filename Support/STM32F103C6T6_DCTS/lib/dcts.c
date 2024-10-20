/**
 * @file dcts.c
 * @brief
 * @author HeYingmeng (XiaoMengmeng@lanmeng.com)
 * @version 1.0
 * @date 2022-01-17
 *
 * @copyright Copyright (c) 2022  蓝萌电子
 *
 *
 * @par 修改日志:
 */
#include "dcts.h"
#include "usart.h"
#include "stdlib.h"
#include "string.h"
#include "tim.h"
#include "adc.h"
#include "aip1637.h"
uint8_t  USART_RX_BUF[USART_REC_LEN]; //接收缓冲,最大USART_REC_LEN个字节.末字节为换行符
uint16_t USART_RX_STA;         		//接收状态标记
uint8_t  receive;                 //接收到的数据
uint16_t target_voltage = 400;    //目标电压
uint8_t isconnect = 0;           //判断是否连接的标志位
uint16_t adc_value = 0;         //得到的ADC值
uint8_t adc_flag = 0;
/**
 * @brief 电磁弹射复位
 */
void Reset_DCTS(void)
{
    HAL_GPIO_WritePin(SHOOT_GPIO_Port, SHOOT_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(FANGDIAN_GPIO_Port, FANGDIAN_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(CHARGE_GPIO_Port, CHARGE_Pin, GPIO_PIN_SET);

	HAL_GPIO_WritePin(CHARGE_LED_GPIO_Port,CHARGE_LED_Pin,GPIO_PIN_SET);
	HAL_GPIO_WritePin(DISCHARGE_LED_GPIO_Port,DISCHARGE_LED_Pin,GPIO_PIN_SET);
	HAL_GPIO_WritePin(SHOOT_LED_GPIO_Port,SHOOT_LED_Pin,GPIO_PIN_SET);
    //Usart1DmaPrintf("Reset succeed!\r\n");
}
/**
 * @brief 射击
 */
void Shoot(void)
{
    HAL_GPIO_WritePin(SHOOT_GPIO_Port, SHOOT_Pin, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(SHOOT_LED_GPIO_Port,SHOOT_LED_Pin,GPIO_PIN_RESET);
    //Usart1DmaPrintf("Now is shooting!\r\n");
}
/**
 * @brief 放电
 */
void Discharge(void)
{
    if((adc_value*666/4092>target_voltage&&isconnect == 1)||isconnect==0)
    {
		HAL_GPIO_WritePin(FANGDIAN_GPIO_Port, FANGDIAN_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(DISCHARGE_LED_GPIO_Port,DISCHARGE_LED_Pin,GPIO_PIN_RESET);
        //Usart1DmaPrintf("Now is discharging!\r\n");
    }
    else
    {
        Reset_DCTS();
        //Usart1DmaPrintf("It's reached target!\r\n");
    }
}
/**
 * @brief 充电
 */
void Charge(void)
{
    if((adc_value*666/4092<target_voltage&&isconnect == 1)||isconnect==0)
    {
        HAL_GPIO_WritePin(CHARGE_GPIO_Port, CHARGE_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(CHARGE_LED_GPIO_Port,CHARGE_LED_Pin,GPIO_PIN_RESET);
        //Usart1DmaPrintf("Now is charging!\r\n");
    }
    else
    {
        Reset_DCTS();
        //Usart1DmaPrintf("It's reached target!\r\n");
    }
}
/**
 * @brief 初始化电磁弹射
 */
void Init_DCTS(void)
{
	HAL_Delay(500);
    HAL_UART_Receive_IT(&huart1,&receive,1);
    // HAL_UART_Receive_IT(&huart2,&receive,1);
    memset(USART_RX_BUF,0,sizeof(USART_RX_BUF));
	HAL_GPIO_WritePin(FULL_LED_GPIO_Port,FULL_LED_Pin,GPIO_PIN_SET);
    HAL_TIM_Base_Start_IT(&htim3);
}
/**
 * @brief 数据处理
 */
void Data_Handling(void)
{
	uint16_t len;
    if(USART_RX_STA&0x8000)
    {
        len=USART_RX_STA&0x3fff;//得到此次接收到的数据长度
        //恢复原状
        if(strncmp("RESET",(const char*)USART_RX_BUF,len)==0)
        {
            Reset_DCTS();
        }
        //充电模式
        else if(strncmp("CHARGE",(const char*)USART_RX_BUF,len)==0)
        {
            Charge();
        }
        //放电模式
        else if(strncmp("DISCHARGE",(const char*)USART_RX_BUF,len)==0)
        {
            Discharge();
        }
        //发射模式
        else if(strncmp("SHOOT",(const char*)USART_RX_BUF,len)==0)
        {
            Shoot();
        }
        else if(strncmp("SETVOLTAGE",(const char*)USART_RX_BUF,10)==0)
        {
            sscanf((const char*)USART_RX_BUF, "SETVOLTAGE%d",&target_voltage);
            if(target_voltage>400)
            {
                target_voltage = 400;
                //Usart1DmaPrintf("Voltage cound not higher than 400V.\r\n");
            }
            else
            {
                //Usart1DmaPrintf("Now the target voltage is %d.\r\n",target_voltage);
            }
        }
        else if(strncmp("CONNECT",(const char*)USART_RX_BUF,len)==0)
        {
            isconnect = 1;
			HAL_GPIO_WritePin(FULL_LED_GPIO_Port,FULL_LED_Pin,GPIO_PIN_RESET);
            //Usart1DmaPrintf("The system is connected.\r\n");
        }
        else if(strncmp("DISCONNECT",(const char*)USART_RX_BUF,len)==0)
        {
            isconnect = 0;
			HAL_GPIO_WritePin(FULL_LED_GPIO_Port,FULL_LED_Pin,GPIO_PIN_SET);
            //Usart1DmaPrintf("The system is disconnected.\r\n");
        }
        else
        {
            //Usart1DmaPrintf("Command error.\r\n");
        }
        //把数据全部清零
        memset(USART_RX_BUF,0,sizeof(USART_RX_BUF));
        USART_RX_STA=0;
    }
}
/**
 * @brief 按键处理
 */
void Key_Handling(void)
{
    if(HAL_GPIO_ReadPin(KEY_CHARGE_GPIO_Port,KEY_CHARGE_Pin)==GPIO_PIN_RESET)
    {
        Charge();
    }
    else if(HAL_GPIO_ReadPin(KEY_FANGDIAN_GPIO_Port,KEY_FANGDIAN_Pin)==GPIO_PIN_RESET)
    {
        Discharge();
    }
    else if(HAL_GPIO_ReadPin(KEY_SHOOT_GPIO_Port,KEY_SHOOT_Pin)==GPIO_PIN_RESET)
    {
        Shoot();
    }
    else
    {
        Reset_DCTS();
        //Usart1DmaPrintf("Reset succeed!\r\n");
    }
}
/**
 * @brief 串口中断回调函数
 * @param huart
 */
//void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
//{
//	if(huart->Instance==USART1)//如果是串口1
//	{
//		HAL_UART_Receive_IT(&huart1,&receive,1);
//		if((USART_RX_STA&0x8000)==0)//接收未完成
//		{
//			if(USART_RX_STA&0x4000)//接收到了0x0d
//			{
//				if(receive!=0x0a)USART_RX_STA=0;//接收错误,重新开始
//				else USART_RX_STA|=0x8000;	//接收完成了
//			}
//			else //还没收到0X0D
//			{
//				if(receive==0x0d)USART_RX_STA|=0x4000;
//				else
//				{
//					USART_RX_BUF[USART_RX_STA&0X3FFF]=receive;
//					USART_RX_STA++;
//					if(USART_RX_STA>(USART_REC_LEN-1))USART_RX_STA=0;//接收数据错误,重新开始接收
//				}
//			}
//		}
//	}

//	// if(huart->Instance==USART2)//如果是串口1
//	// {
//	// 	HAL_UART_Receive_IT(&huart2,&receive,1);
//	// 	if((USART_RX_STA&0x8000)==0)//接收未完成
//	// 	{
//	// 		if(USART_RX_STA&0x4000)//接收到了0x0d
//	// 		{
//	// 			if(receive!=0x0a)USART_RX_STA=0;//接收错误,重新开始
//	// 			else USART_RX_STA|=0x8000;	//接收完成了
//	// 		}
//	// 		else //还没收到0X0D
//	// 		{
//	// 			if(receive==0x0d)USART_RX_STA|=0x4000;
//	// 			else
//	// 			{
//	// 				USART_RX_BUF[USART_RX_STA&0X3FFF]=receive;
//	// 				USART_RX_STA++;
//	// 				if(USART_RX_STA>(USART_REC_LEN-1))USART_RX_STA=0;//接收数据错误,重新开始接收
//	// 			}
//	// 		}
//	// 	}
//	// }
//}

/**
 * @brief 定时器中断回调函数 10ms
 * @param htim
 */
//void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)    //
//{
//	static int count = 0;
//    if(htim->Instance==TIM3)
//    {
//        /*查询方式获取ADC*/
//        HAL_ADC_Start(&hadc1);
//        HAL_ADC_PollForConversion(&hadc1, 10);
//        if(HAL_IS_BIT_SET(HAL_ADC_GetState(&hadc1), HAL_ADC_STATE_REG_EOC))
//        {
//            adc_value=HAL_ADC_GetValue(&hadc1);
//        }
//        if(isconnect==1)
//        {
//            //ADC_VALUE:0-4096   电路图：VADC=VDCTS/202   Voltage=3.3*202/4096=adc_value*666/4092
//            //Usart1DmaPrintf("Voltage is %d V\r\n",adc_value*666/4092);
//            //Usart1DmaPrintf("V%03dV",adc_value*666/4092);
//        }
//		else
//		{
//			//Usart1DmaPrintf("Please Connect.\r\n");
//		}
//		count ++;
//		if(count == 10)
//		{
//			count = 0;
//			adc_flag = 1;
//		}

//        //showADCValue();//Usart2DmaPrintf("Voltage is %d V\r\n",adc_value*666/4092);
//    }
//}

