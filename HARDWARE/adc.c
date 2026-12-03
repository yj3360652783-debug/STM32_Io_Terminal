/**
******************************************************************************
* @file    uart.c
* @author  yj3360652783@126.com
* @version 
* @date    2026-10-18
* @brief   利用USART外设实现板子与计算机和手机之间的通信
* @note    板子型号为：大越创新STM32F407ZET6
		   USB串口 		ADC1：  ADC123_IN0 -- PA0
******************************************************************************
**/




#include "adc.h"


/**
 * @brief 初始化 ADC1（PA0 作为模拟输入通道 0，采集光照强度）
 * @note  独立模式 / 12位分辨率 / 软件触发 / 单通道单次转换
 */
void ADC1_config(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
    ADC_CommonInitTypeDef ADC_CommonInitStructure;
    ADC_InitTypeDef ADC_InitStructure;
	
	// 1.打开 ADC1 外设时钟和 GPIO 外设时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE); 
	
	 // 2. 配置 PA0 为模拟模式
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN; 		 // 模拟输入
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;	 // 禁用上下拉
    GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	 // 3. 通用 ADC 配置（设置分频和 DMA 模式）
    ADC_CommonInitStructure.ADC_Mode = ADC_Mode_Independent; 					// 独立模式
    ADC_CommonInitStructure.ADC_Prescaler = ADC_Prescaler_Div4;					// ADC 时钟 = 84MHz / 4 = 21MHz
    ADC_CommonInitStructure.ADC_DMAAccessMode = ADC_DMAAccessMode_Disabled;
    ADC_CommonInitStructure.ADC_TwoSamplingDelay = ADC_TwoSamplingDelay_5Cycles;
    ADC_CommonInit(&ADC_CommonInitStructure);

    // 4. 配置 ADC1 参数
    ADC_InitStructure.ADC_Resolution = ADC_Resolution_12b; // 12位分辨率（0~4095）
    ADC_InitStructure.ADC_ScanConvMode = DISABLE;          // 单通道，不用扫描
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;     // 连续转换
    ADC_InitStructure.ADC_ExternalTrigConvEdge = ADC_ExternalTrigConvEdge_None; // 软件触发
    ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right; // 数据右对齐
    ADC_InitStructure.ADC_NbrOfConversion = 1;             // 转换通道数为 1
    ADC_Init(ADC1, &ADC_InitStructure);

    // 5. 配置规则通道（把通道 0 排在队列第 1 位，采样时间设为 144 周期）
    ADC_RegularChannelConfig(ADC1, ADC_Channel_0, 1, ADC_SampleTime_3Cycles);

    // 6. 开启 ADC1
    ADC_Cmd(ADC1, ENABLE);
}
