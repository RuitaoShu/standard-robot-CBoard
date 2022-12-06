/**
 * @file st7549.h
 * @brief
 * @author HeYingmeng (XiaoMengmeng@lanmeng.com)
 * @version 1.0
 * @date 2022-03-20
 *
 * @copyright Copyright (c) 2022  蓝萌电子
 *
 * @par 修改日志: ST7549 9616 OLED显示
 */

#include "main.h"

#define oled_ADDR  0x78
#define oled_CMD 0x00
#define oled_DAT 0X40



void oled_WriteCmd(uint8_t cmd);
void oled_WriteData(uint8_t dat);
void oled_SetPos(uint8_t x, uint8_t y);
void oled_Clear(void);
void init_oled(void);
void oled_P6x8Str(uint16_t x, uint16_t y, uint8_t* ch);

void st7549_Handling(void);
