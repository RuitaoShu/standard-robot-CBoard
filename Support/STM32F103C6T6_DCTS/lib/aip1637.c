#include "aip1637.h"

uint8_t NUM[]={0X3F,0X06,0X5B,0X4F,0X66,0X6D,0X7D,0X07,0X7F,0X6F};
uint8_t abc[]={0x00,0x00,0x00,0x00};

extern uint16_t actual_cap_value;         //得到的ADC值

void ALIX_Delay_us(uint32_t nus)
{
	uint32_t temp;
    while(nus--)
    {
        temp = 24;
        while(temp--);
    }

}

void TMserialstart(void)
{
    //AIP_DAT_Pin
	HAL_GPIO_WritePin(AIP_CLK_GPIO_Port,AIP_CLK_Pin,GPIO_PIN_SET); // CLK = 1
	HAL_GPIO_WritePin(AIP_DAT_GPIO_Port,AIP_DAT_Pin,GPIO_PIN_SET); // DIO = 1
	ALIX_Delay_us(2);
	HAL_GPIO_WritePin(AIP_DAT_GPIO_Port,AIP_DAT_Pin,GPIO_PIN_RESET); // DIO = 0
}

void TMserialstop(void)
{
	HAL_GPIO_WritePin(AIP_CLK_GPIO_Port,AIP_CLK_Pin,GPIO_PIN_RESET); // CLK = 0
	ALIX_Delay_us(2);
	HAL_GPIO_WritePin(AIP_DAT_GPIO_Port,AIP_DAT_Pin,GPIO_PIN_RESET); // DIO = 0
	ALIX_Delay_us(2);
	HAL_GPIO_WritePin(AIP_CLK_GPIO_Port,AIP_CLK_Pin,GPIO_PIN_SET); // CLK = 1
	ALIX_Delay_us(2);
	HAL_GPIO_WritePin(AIP_DAT_GPIO_Port,AIP_DAT_Pin,GPIO_PIN_SET); // DIO = 1
}

void TMserialask(void)
{
	TM1637_DIO_IN();
	HAL_GPIO_WritePin(AIP_CLK_GPIO_Port,AIP_CLK_Pin,GPIO_PIN_RESET); // CLK = 0
	ALIX_Delay_us(5);
	while(HAL_GPIO_ReadPin(AIP_DAT_GPIO_Port,AIP_DAT_Pin));
	HAL_GPIO_WritePin(AIP_CLK_GPIO_Port,AIP_CLK_Pin,GPIO_PIN_SET); // CLK = 1
	ALIX_Delay_us(2);
	HAL_GPIO_WritePin(AIP_CLK_GPIO_Port,AIP_CLK_Pin,GPIO_PIN_RESET); // CLK = 0
	TM1637_DIO_OUT();
}

void TMserialWrByte(uint8_t oneByte)
{
	uint8_t i;
	for(i=0;i<8;i++)
	{
		HAL_GPIO_WritePin(AIP_CLK_GPIO_Port,AIP_CLK_Pin,GPIO_PIN_RESET); // CLK = 0
		if(oneByte&0x01)
		{
			HAL_GPIO_WritePin(AIP_DAT_GPIO_Port,AIP_DAT_Pin,GPIO_PIN_SET); // DIO = 1
		}
		else
		{
			HAL_GPIO_WritePin(AIP_DAT_GPIO_Port,AIP_DAT_Pin,GPIO_PIN_RESET); // DIO = 0
		}
		ALIX_Delay_us(3);
		oneByte=oneByte>>1;
		HAL_GPIO_WritePin(AIP_CLK_GPIO_Port,AIP_CLK_Pin,GPIO_PIN_SET); // CLK = 1
		ALIX_Delay_us(3);
	}
}

void TMSegDisplay(uint8_t *DISCODE)
{
	uint8_t i;
	TMserialstart();
	TMserialWrByte(0x40);
	TMserialask();
	TMserialstop();
	TMserialstart();
	TMserialWrByte(0xc0);
	TMserialask();
	for(i=0;i<4;i++)
	{
		TMserialWrByte(*(DISCODE+i));
		TMserialask();
	}
	TMserialstop();
	TMserialstart();
	TMserialWrByte(0x8f);
	TMserialask();
	TMserialstop();
}

void showADCValue(void)
{
    uint8_t c, d, e, f;
    //uint16_t adc_value2 = adc_value * 666 / 4092;
	uint16_t adc_value2 = actual_cap_value;
    c = 0x3e;
    d=adc_value2%10;
    e=adc_value2%100/10;
    f=adc_value2%1000/100;
	
    abc[0]=NUM[f];
    abc[1]=NUM[e];
    abc[2]=NUM[d];
    abc[3]=c;
    TMSegDisplay(abc);
}
