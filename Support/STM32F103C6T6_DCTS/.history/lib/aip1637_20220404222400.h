#ifndef __AIP1637_H__
#define __AIP1637_H__

#include "main.h"

//void aip1637Init(void);
void showADCValue(void);
void TMSegDisplay(uint8_t *DISCODE);

#define TM1637_DIO_IN()     {GPIOA->CRL&=0XFFFFF0FF;GPIOA->CRL|=8<<8;}
#define TM1637_DIO_OUT()    {GPIOA->CRL&=0XFFFFF0FF;GPIOA->CRL|=3<<8;}

#endif
