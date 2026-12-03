/**
******************************************************************************
* @file    delay.c 
* @author  yj3360652783@126.com
* @version 
* @date    2026-11-18
* @brief   利用SysTick的计数器节拍数实现非阻塞态（死等）延时
* @note    1、板子型号为：大越创新STM32F407ZET6
		   2、不能随意改动SysTick的寄存器，防止扰乱FreeRTOS系统的运行
		   3、
******************************************************************************
**/


#include "delay.h"

/**
 * @brief 微秒级延时（通过读取 SysTick 的 VAL 寄存器计数实现）
 * @param um: 要延时的微秒数
 * @note  SysTick 是向下计数的（从 LOAD 递减到 0 后重载），系统时钟 168MHz 下
 *        168 个时钟周期 ≈ 1us，所以累计计数达到 um*168 即表示延时 um 微秒。
 *        本函数只读取 VAL/LOAD，不修改 SysTick 寄存器，因此不会扰乱 FreeRTOS 的节拍。
 */
void delay_us(u32 um)
{
	int sum = 0;					// 用于记录系统计数器累计计数了多少次
	int load = SysTick->LOAD;		// 用于记录重载值
	int told = 0;					// 用于存储SysTick的VAL寄存器1第一次读取时的值
	int tnew = 0;					// 用于存储SysTick的VAL寄存器1第二次读取时的值
	
	told = SysTick->VAL;			// 第一次读取VAL寄存器的值
	
	while(1)
	{
		tnew = SysTick->VAL;
		if( tnew != told )
		{
			/* SysTick 向下计数：tnew 小于 told 说明还在同一轮内 */
			if( tnew < told )					// tnew<told,一轮之内
				sum += told - tnew;
			else
				sum += load - tnew + told;		// tnew>told,说明计数值已重载进入下一轮
			told = tnew;
			/* 168MHz 下 168 个周期约 1us，累计达到 um*168 即延时结束 */
			if( sum >= um*168 )						//	延时时间已到，退出·循环
				break;
		}
	}
}


/**
 * @brief 毫秒级延时：通过循环调用 delay_us(1000) 实现
 * @param ms: 要延时的毫秒数
 * @note  注意这是阻塞式延时，在 FreeRTOS 任务中建议改用 vTaskDelay() 让出 CPU
 */
void delay_ms(u32 ms)
{
	while(ms--)
	{
		delay_us(1000);   // 1000us = 1ms
	}
}
