/**
******************************************************************************
* @file    delay.h 
* @author  yj3360652783@126.com
* @version 
* @date    2026-10-18
* @brief   利用SysTick系统时钟实现延时功能
* @note    板子型号为：大越创新STM32F407ZET6
******************************************************************************
**/

#ifndef _DELAY_H
#define _DELAY_H

#include "stm32f4xx.h"

void delay_us(uint32_t us);
void delay_ms(uint32_t ms);

#endif
