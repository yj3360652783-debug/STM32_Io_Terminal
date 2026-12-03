/**
******************************************************************************
* @file    uart.c
* @author  yj3360652783@126.com
* @version 
* @date    2026-10-18
* @brief   利用USART外设实现板子与计算机和手机之间的通信
* @note    板子型号为：大越创新STM32F407ZET6
		   数据口 	单总线：  AO -- PB9
******************************************************************************
**/


#include "DHT11.h"

/**
 * @brief 配置 DHT11 数据引脚（PB9）为输入模式
 * @note  读取传感器数据前要切到输入模式，开内部上拉
 */
void DHT11_Inputconfig(void)
{
	// 1.定义GPIO结构体变量
	GPIO_InitTypeDef  GPIO_InitStructure;
	
	// 2.打开GPIOB的时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
	
	// 3.对GPIO进行赋值（PB9 设为输入）
	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
}



/**
 * @brief 配置 DHT11 数据引脚（PB9）为输出模式
 * @note  发送起始信号时需要输出高低电平
 */
void DHT11_Outputconfig(void)
{
	// 1.定义GPIO结构体变量
	GPIO_InitTypeDef  GPIO_InitStructure;
	
	// 2.打开GPIOB的时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
	
	// 3.对GPIO进行赋值（PB9 设为输出）
	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
}


/**
 * @brief 发送 DHT11 起始信号
 * @note  主机先拉低 20ms 再拉高 30us，通知传感器准备传输数据
 */
void DHT11_StartSend(void)
{
	// 初始化 DHT11 引脚为输出模式
	DHT11_Outputconfig();
	delay_ms(5);
	
	// 把电平拉低并持续20ms（起始信号）
	GPIO_ResetBits( GPIOB, GPIO_Pin_9);
	delay_ms(20);
	
	// 把电平拉高并持续30us，然后转为输入等待传感器响应
	GPIO_SetBits( GPIOB, GPIO_Pin_9);
	delay_us(30);
}


/**
 * @brief 检测 DHT11 的响应信号
 * @return true=传感器正常响应，false=响应超时
 * @note  传感器收到起始信号后会先拉低 80us 再拉高 80us 作为应答
 */
bool DHT11_IsACK(void)
{
	uint32_t cnt = 0;		// 计数（用于超时保护）
	
	// 初始化 DHT11 引脚为输入模式
	DHT11_Inputconfig();
	
	// 等待传感器响应低电平
	while( GPIO_ReadInputDataBit( GPIOB, GPIO_Pin_9) == 1 )
	{
		delay_us(1);
		if( ++cnt > 1000 )
		{
			USART1_SendString("响应超时\r\n");
			return false;
		}
	}
	cnt = 0;
	
	// 等待传感器响应高电平
	while( GPIO_ReadInputDataBit( GPIOB, GPIO_Pin_9) == 0 )
	{
		delay_us(1);
		if( ++cnt > 1000 )
		{
			USART1_SendString("响应超时\r\n");
			return false;
		}
	}
	cnt = 0;
	
	return true;
}


/**
 * @brief 读取 DHT11 送来的 1 个bit位
 * @return 0 或 1
 * @note  每位数据以 50us 低电平前导，随后高电平持续 26~28us 表示0，70us 表示1；
 *        这里延时 40us 后再采样，若为高则是1，否则是0
 */
uint8_t DHT11_ReadBit(void)
{	
	uint32_t cnt = 0;				//计数（超时保护）
	
	
	// 等待高电平结束
	while( GPIO_ReadInputDataBit( GPIOB, GPIO_Pin_9) == 1 )
	{
		delay_us(1);
		if( ++cnt > 1000 )
		{
			USART1_SendString("数据传输错误\r\n");
			return false;
		}
	}
	cnt = 0;
	
	// 等待前奏低电平结束
	while( GPIO_ReadInputDataBit( GPIOB, GPIO_Pin_9) == 0 )
	{
		delay_us(1);
		if( ++cnt > 1000 )
		{
			USART1_SendString("响应超时\r\n");
			return false;
		}
	}
	cnt = 0;
	
	// 接收传送过来的数据为是0还是1
	delay_us(40);
	if( GPIO_ReadInputDataBit( GPIOB, GPIO_Pin_9) == 0 )
		return 0;
	else
		return 1;
}

/**
 * @brief 读取完整的温湿度数据
 * @param temp: 存放温度的指针
 * @param humi: 存放湿度的指针
 * @return true=读取成功
 * @note  一次读取 5 字节共 40bit：湿度整数/小数 + 温度整数/小数 + 校验和
 */
bool DHT11_ReadData( uint8_t *temp, uint8_t *humi)
{
	uint8_t data = 0;
	uint8_t buf[5] = {0};   // 存放 5 字节数据
	
	// 向传感器发送开始信号
	DHT11_StartSend();
	
	// 判断传感器是否响应
	if( DHT11_IsACK() == false )
	{
		USART1_SendString("传感器未响应开始信号\r\n");
		return false;
	}
	
	// 读取传感器发来的数据
	for( int i=0; i<5; i++)
	{
		for( int y=0; y<8; y++)
		{
			data <<= 1;
			data |= DHT11_ReadBit();
		}
		buf[i] = data;
	}
	
	// 向指针指向的地址内写入对应的数据
	*humi = buf[0];
	*temp = buf[2];
	
	return true;
}
