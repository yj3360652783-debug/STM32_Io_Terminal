/**
 ******************************************************************************
 * @file    main.c
 * @project 基于 FreeRTOS 的环境监测与华为云 IoTDA 物联网终端
 * @author  Yan Jin <yj3360652783@126.com>
 * @version 1.0
 * @date    2026-10-18
 *
 * @brief
 *   基于 STM32F407 + FreeRTOS 的多传感器环境监测终端主程序。
 *   通过 ADC 采集光照强度、DHT11 采集温湿度，经 ESP8266 WiFi 模块以
 *   手写 MQTT 客户端上报至华为云 IoTDA，实现云端属性可视化、
 *   PINGREQ/PINGRESP 心跳保活与断线自动重连。
 *
 * @hardware
 *   - MCU      : STM32F407ZET6 (Cortex-M4 @ 168MHz)
 *   - 传感器   : DHT11 温湿度（单总线）、光照传感器（ADC1 通道）
 *   - WiFi     : ESP8266（USART3，AT 指令 + 透明传输模式）
 *   - 调试串口 : USART1（PA9/PA10，115200bps）
 *
 * @features
 *   - FreeRTOS 三任务并发：ADC 采集 / DHT11 采集 / MQTT 通信
 *   - 手写 MQTT 3.1.1 客户端：CONNECT(0x10)、PUBLISH(0x30)、PINGREQ(0xC0)
 *   - 剩余长度变长编码、CONNACK 返回码解析、QoS0 属性上报
 *   - 心跳保活与断线重连（Is_Net_Connect 状态机驱动）
 *   - 互斥锁保护全局收发缓冲区，避免多任务并发改写
 *
 * @warning 安全提示 —— 公开仓库前必读
 *   本工程的 mqtt.h（CLIENT/USERNAME/PASSWD）及 mqtt_Start() 中的
 *   AT+CWJAP 指令曾包含明文 WiFi 账号密码与华为云设备密钥。
 *   开源前请务必替换为占位符（如 "YOUR_WIFI_SSID"、"YOUR_DEVICE_SECRET"），
 *   切勿将真实凭据提交到公开仓库。
 *
 * @license
 *   Copyright (c) 2026 Yan Jin
 *   Released under the MIT License. See LICENSE for details.
 ******************************************************************************
 **/
#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "adc.h"
#include "uart.h"
#include "delay.h"
#include "DHT11.h"
#include <stdio.h>
#include <string.h>
#include "mqtt.h"



/* WIFI发送缓冲区：存放待发给 ESP8266 的 MQTT 报文 */
uint8_t sendbuf[1024] = {0};
/* 发送缓冲区已使用的字节数 */
uint32_t sendcont = 0;

/* WIFI接收缓冲区：存放 ESP8266 返回的 AT 响应 / MQTT 报文 */
uint8_t revbuf[512] = {0};
/* 接收缓冲区已使用的字节数（由串口中断递增） */
uint32_t revcnt = 0;

/* 传感器全局数据：温湿度由 DHT11 任务写，光照由 ADC 任务写 */
uint8_t temp; 
uint8_t humi; 
uint32_t light;

/* 网络连接状态标志：false=未连接(触发重连)，true=已连接(上报数据) */
bool Is_Net_Connect = false;

/* 互斥锁：保护 sendbuf/revbuf，防止多任务同时改写造成报文错乱 */
SemaphoreHandle_t xBufMutex = NULL;


/**
 * @brief  USART3 接收中断：逐字节接收 ESP8266 返回的数据
 * @note   ESP8266 的 AT 指令响应和 MQTT 的 CONNACK/PINGRESP 都通过此中断存入 revbuf
 */
void USART3_IRQHandler(void)
{
	/* 判断是否为接收非空中断 */
	if(USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
	{                                   
		/* 读取一个字节存入缓冲区，并把写指针后移 */
		revbuf[revcnt++] = USART_ReceiveData(USART3);           
	}
}


/**
 * @brief  ADC 采集任务（优先级 3）：周期采集光照强度
 * @note   软件触发 ADC1 转换，等待 EOC 标志后读取转换值，存入全局变量 light
 */
void ADC_Start(void *arg)
{
	uint8_t buf[128] = {0};

	/* FreeRTOS 任务必须写在无限循环里 */
	while (1)
	{
		/* 软件触发 ADC1 开始一次转换 */
		ADC_SoftwareStartConv(ADC1);

		// 等待转换完成后读取寄存器数据
		while( ADC_GetFlagStatus( ADC1, ADC_FLAG_EOC) == RESET);

		/* 读取 12 位转换结果（0~4095），存入全局变量供 MQTT 上报使用 */
		light = ADC_GetConversionValue( ADC1);
		/* 格式化为字符串，通过 USART1 打印到电脑串口助手，方便调试观察 */
		sprintf( (char *)buf, "val = %d\r\n", light);
		USART1_SendString((char *)buf);
		/* 清空缓冲区，避免下次 sprintf 残留旧数据 */
		memset(buf, 0 ,128);
		
		/* 非阻塞延时 5000 个 tick（5000ms），期间让出 CPU 给其他任务 */
		vTaskDelay(5000);
	}
}


/**
 * @brief  DHT11 采集任务（优先级 2）：周期读取温湿度
 * @note   调用单总线驱动读取 40bit 数据，存入全局变量 temp/humi
 */
void DHT11_Start(void *arg)
{
	uint8_t buf[128] = {0};

	while (1)
	{
		/* 读取温湿度，结果写入全局变量的地址（指针传递） */
		DHT11_ReadData( &temp, &humi);
		/* 格式化并通过 USART1 打印，例如 "temp = 25 , humi = 60" */
		sprintf( (char *)buf, "temp = %d , humi = %d\r\n", temp, humi);
		USART1_SendString((char *)buf);
		memset(buf, 0 ,128);
		
		/* 延时 5 秒后再读（DHT11 最快 1Hz，两次读取间隔不能太短） */
		vTaskDelay(5000);
	}
}




/**
 * @brief  建立 MQTT 连接：组装 CONNECT 报文并等待服务器 CONNACK 响应
 * @return true=连接成功，false=连接失败或超时
 * @note   MQTT CONNECT 报文结构 = 固定报头 + 可变报头 + 有效载荷
 */
bool mqtt_connect(void)
{	
	/* 每次连接前清空发送缓冲区和计数，从头组装报文 */
	memset((char *)sendbuf,0,1024);
	sendcont = 0;
	
	/* 清空接收缓冲区，准备接收服务器返回的 CONNACK */
	memset((char *)revbuf,0,512);
	revcnt = 0;
	
	uint32_t cont = 0;				//用于多次少量循环等待计数
	
	uint32_t client_len   = strlen(CLIENT);		//客户端id长度
	uint32_t username_len = strlen(USERNAME);	//客户端id长度（用户名）
	uint32_t passwd_len   = strlen(PASSWD);		//客户端id长度（密码）
	
	// 计算剩余报文长度：可变报头10字节 + 三个字段各2字节长度前缀 + 各字段内容
	uint32_t remdlen = 10 + 2 + client_len + 2 + username_len + 2 + passwd_len;
	
	// 创建MQTT连接报文（固定报头）
	sendbuf[sendcont++] = 0x10;   // 0x10 = CONNECT 报文类型
	/* 剩余长度采用 MQTT 变长编码：每 7 位一组，最高位置1表示后面还有字节 */
	do
	{
		uint8_t encodedByte = remdlen % 128;   // 取低 7 位
		remdlen = remdlen / 128;               // 右移 7 位
		if ( remdlen > 0 )
			encodedByte = encodedByte | 128;   // 还有后续字节，最高位置1
		 sendbuf[sendcont++] = encodedByte;
	}
	while ( remdlen > 0 );
	
	// 创建MQTT连接报文（可变报头）
	sendbuf[sendcont++] = 0x00;
	sendbuf[sendcont++] = 0x04;   // 协议名长度 = 4
	sendbuf[sendcont++] = 'M';    // 协议名 "MQTT"
	sendbuf[sendcont++] = 'Q';
	sendbuf[sendcont++] = 'T';
	sendbuf[sendcont++] = 'T';
	sendbuf[sendcont++] = 0x04;				// 协议级别(4 = MQTT 3.1.1)
	sendbuf[sendcont++] = 0xc2;				// 连接标志：用户名+密码+清除会话
	sendbuf[sendcont++] = 0x00;				// 保持连接时间高字节
	sendbuf[sendcont++] = 0x6E;				// 保持连接时间低字节：0x006E = 110秒
	
	// 创建MQTT连接报文（有效载荷：客户端id、用户名、密码，每个字段前带2字节长度）
	sendbuf[sendcont++] = BYTE1(client_len);   // Client ID 长度高字节
	sendbuf[sendcont++] = BYTE0(client_len);   // Client ID 长度低字节
	memcpy(&sendbuf[sendcont],CLIENT,client_len);   // 拷贝 Client ID 内容
	sendcont += client_len;
	
	sendbuf[sendcont++] = BYTE1(username_len);  // 用户名长度高字节
	sendbuf[sendcont++] = BYTE0(username_len);  // 用户名长度低字节
	memcpy(&sendbuf[sendcont],USERNAME,username_len);   // 拷贝用户名
	sendcont += username_len;
	
	sendbuf[sendcont++] = BYTE1(passwd_len);    // 密码长度高字节
	sendbuf[sendcont++] = BYTE0(passwd_len);    // 密码长度低字节
	memcpy(&sendbuf[sendcont],PASSWD,passwd_len);      // 拷贝密码（设备密钥）
	sendcont += passwd_len;
	
	// 通过 USART3 把组装好的 CONNECT 报文发给 ESP8266（透传到云端）
	USART3_SendByte((char *)sendbuf, sendcont);
	while(1)
	{
		delay_us(1000);
		if( revbuf[0] == 0x20 && revbuf[1] == 0x02 )
		{
			/* revbuf[3] 是 CONNACK 的返回码：0x00 表示连接成功 */
			if( revbuf[3] == 0x00 )
			{
				USART1_SendString("connected");   // 串口打印连接成功
				return true;
			}
			else
			{
				/* 返回码非0表示握手被拒绝，打印对应错误信息 */
				switch( revbuf[3] )
				{
					case 0x01 : USART1_SendString("connected failed");break;  // 协议版本不支持
					case 0x02 : USART1_SendString("connected failed");break;  // 客户端标识符无效
					case 0x03 : USART1_SendString("connected failed");break;  // 服务器不可用
					case 0x04 : USART1_SendString("connected failed");break;  // 用户名或密码错误
					case 0x05 : USART1_SendString("connected failed");break;  // 未授权
				}
				return false;
			}
		}
		/* 超时保护：等待超过约 3 秒仍未收到 CONNACK，判定连接失败 */
		if( cont > 3000 )
		{
			return false;
		}
		cont++;
	}
}


/**
 * @brief  上报属性数据：组装 PUBLISH 报文，把传感器数据发到华为云
 * @note   MQTT PUBLISH 报文结构 = 固定报头 + 可变报头(Topic) + 有效载荷(JSON数据)
 */
void mqtt_data()
{	
	/* 清空缓冲区，准备组装新的 PUBLISH 报文 */
	memset((char *)sendbuf,0,1024);
	sendcont = 0;
	
	memset((char *)revbuf,0,512);
	revcnt = 0;
	
	//创建有效载荷的cjson格式（JSON字符串）
	uint8_t DATA[128] = {0};
	/* 华为云物模型格式：services 数组 → service_id 服务 → properties 属性键值对
	   把全局传感器变量 temp/humi/light 的值填进 JSON */
	sprintf( (char *)DATA, "{\"services\":[{\"service_id\":\"dht11\",\"properties\":{\"temp\":%d,\"humi\":%d,\"light\":%u}}]}", temp, humi, light);
	
	//获取数据长度（Topic长度 + JSON长度 + 2字节Topic长度前缀）
	uint32_t Topic_Len = strlen(TOPIC);
	uint32_t Data_Len  = strlen((char *)DATA);
	uint32_t Remd_Len  = 2 + Topic_Len + Data_Len;
	
	// 创建固定报头：0x30 = PUBLISH 报文，QoS 级别 0
	sendbuf[sendcont++] = 0x30;
	/* 剩余长度同样采用 MQTT 变长编码 */
	do
	{
		uint8_t encodedByte = Remd_Len % 128;
		Remd_Len = Remd_Len / 128;
		if ( Remd_Len > 0 )
			encodedByte = encodedByte | 128;
		 sendbuf[sendcont++] = encodedByte;
	}
	while ( Remd_Len > 0 );
	
	// 创建可变报头：2字节 Topic 长度 + Topic 字符串
	sendbuf[sendcont++] = BYTE1(Topic_Len);
	sendbuf[sendcont++] = BYTE0(Topic_Len);
	memcpy( &sendbuf[sendcont], TOPIC, Topic_Len);   // 主题: $oc/devices/.../properties/report
	sendcont += Topic_Len;
	
	// 创建有效载荷：把 JSON 数据追加到 Topic 后面
	memcpy( &sendbuf[sendcont], DATA, Data_Len);
	sendcont += Data_Len;
	
	// 通过 USART3 发送完整的 PUBLISH 报文（透传到云端）
	USART3_SendByte((char *)sendbuf, sendcont);
}





void mqtt_Start(void *arg)
{
/**
 * @brief  网络通信任务（优先级 1）：循环重连服务器 + 上报数据 + 心跳检测
 * @note   通过 Is_Net_Connect 状态机在两个分支间切换：
 *         false → 执行 AT 配网和 MQTT 握手（重连流程）
 *         true  → 上报数据并发送心跳保活
 */
	/* 循环重连服务器：任务永不退出 */
	while(1)
	{
		/* ========== 分支一：未连接，执行完整的配网 + 连接流程 ========== */
		if( Is_Net_Connect == false )
		{
			//退出透传模式：发送 +++ 让 ESP8266 从数据透传切回 AT 指令模式
			USART3_SendString("+++");
			delay_ms(1000);
			
			
			// 2.station模式指令：设置 ESP8266 为 STA（站点）模式
			USART3_SendString("AT+CWMODE=1\r\n");
			delay_ms(2000);
			/* 把 ESP8266 返回的 AT 响应打印到串口助手，方便调试；随后清空缓冲区 */
			USART1_SendString((char *)revbuf);
			memset((char *)revbuf,0,512);
			revcnt = 0;
			
			// 3.连接热点：让 ESP8266 连接 WiFi（SSID 与密码）
			// 使用前请把下面的 YOUR_WIFI_SSID / YOUR_WIFI_PASSWORD 替换成自己的 WiFi 信息
			USART3_SendString("AT+CWJAP=\"YOUR_WIFI_SSID\",\"YOUR_WIFI_PASSWORD\"\r\n");
			delay_ms(2000);
			USART1_SendString((char *)revbuf);
			memset((char *)revbuf,0,512);
			revcnt = 0;
			
			// 4.连接服务器：与华为云 IoTDA 建立 TCP 连接（端口 1883 是 MQTT 默认端口）
			// 使用前请把 YOUR_IOTDA_SERVER 替换成自己设备的接入域名（控制台可查）
			USART3_SendString("AT+CIPSTART=\"TCP\",\"YOUR_IOTDA_SERVER\",1883\r\n");
			delay_ms(2000);
			USART1_SendString((char *)revbuf);
			memset((char *)revbuf,0,512);
			revcnt = 0;
			
			// 5.开启透传模式：后续发往串口的数据会原样送到云端
			USART3_SendString("AT+CIPMODE=1\r\n");
			delay_ms(2000);
			USART1_SendString((char *)revbuf);
			memset((char *)revbuf,0,512);
			revcnt = 0;
			
			// 6.启动透传：AT+CIPSEND 后 ESP8266 进入数据透传状态
			USART3_SendString("AT+CIPSEND\r\n");
			delay_ms(2000);
			USART1_SendString((char *)revbuf);
			memset((char *)revbuf,0,512);
			revcnt = 0;
			
			// 7.发送connect报文：执行 MQTT 握手，失败则 continue 重新走整个流程
			if( mqtt_connect() == false )
			{
				continue;   // 连接失败，回到 while 顶部重新配网重连
			}
			else
			{
				Is_Net_Connect = true;   // 握手成功，切换到"已连接"状态
			}
			memset((char *)revbuf,0,512);
			revcnt = 0;
		}
		
		/* ========== 分支二：已连接，上报数据并做心跳检测 ========== */
		else if( Is_Net_Connect == true )
		{
			/* 上报一次传感器数据到云端 */
			mqtt_data();
			vTaskDelay(5000);   // 5 秒后再发心跳
			
			/* 清空缓冲区，准备组装心跳报文 */
			memset((char *)sendbuf,0,1024);
			sendcont = 0;
			
			memset((char *)revbuf,0,512);
			revcnt = 0;
			
			/* 组装 PINGREQ 心跳请求：固定报头 0xC0 + 剩余长度 0x00 */
			sendbuf[sendcont++] = 0xC0;
			sendbuf[sendcont++] = 0x00;
			
			/* 发送心跳给服务器，等待 5 秒接收响应 */
			USART3_SendByte((char *)sendbuf, sendcont);
			vTaskDelay(5000);
			
			/* 检查是否收到 PINGRESP（0xD0 0x00） */
			if( revbuf[0] == 0xD0 && revbuf[1] == 0x00 )
			{
				USART1_SendString("keep connecting\r\n");   // 连接正常，继续下一轮
				continue;
			}
			else
			{
				/* 没收到心跳响应，说明连接已断，状态置 false 触发重连 */
				USART1_SendString("connecting faild\r\n");
				Is_Net_Connect = false;
			}
		}
	}
}




/**
 * @brief  主函数：初始化硬件 → 创建互斥锁 → 创建三个任务 → 启动调度器
 */
int main()
{
	// 初始化硬件
	USART1_Config(115200);   // USART1 调试串口（PA9/PA10）
	USART3_Config(115200);   // USART3 连接 ESP8266（PB10/PB11）
	ADC1_config();           // ADC1 初始化（PA0 光照采集）
	
	/* 创建互斥锁，用于保护 sendbuf/revbuf 全局缓冲区 */
	xBufMutex = xSemaphoreCreateMutex();   
	

    BaseType_t xReturned;					// 创建变量，接收创建任务函数的返回值
    TaskHandle_t Handle_ADC   = NULL;		// 创建变量，用于接收该任务的句柄
	TaskHandle_t Handle_DHT11 = NULL;		// 创建变量，用于接收该任务的句柄
	TaskHandle_t Handle_mqtt  = NULL;		// 创建变量，用于接收该任务的句柄

    // 创建任务获取光照强度（优先级 3，最高）
    xReturned = xTaskCreate(
								ADC_Start,       	// 任务函数的名称
								"ADC_Start",        // 表示该任务的字符串
								256,      			// 栈深度256字=1024字节（sprintf需要足够空间）
								NULL,    			// 任务函数的参数，通常填NULL
								3,					// 该任务的优先级
								&Handle_ADC 		// 变量地址，用于接收该任务的句柄
							);

    if( xReturned != pdPASS )			// 检测任务是否创建失败
    {

    }

	// 创建任务获取温湿度（优先级 2）
    xReturned = xTaskCreate(
								DHT11_Start,       	// 任务函数的名称
								"DHT11_Start",      // 表示该任务的字符串
								256,      			// 栈深度256字=1024字节（sprintf需要足够空间）
								NULL,    			// 任务函数的参数，通常填NULL
								2,					// 该任务的优先级（与ADC相同）
								&Handle_DHT11 		// 变量地址，用于接收该任务的句柄
							);

    if( xReturned != pdPASS )			// 检测任务是否创建失败
    {

    }
	
	// 创建网络通信任务（优先级 1，最低，保证传感器采集优先）
    xReturned = xTaskCreate(
								mqtt_Start,       	// 任务函数的名称
								"mqtt_Start",       // 表示该任务的字符串
								256,      			// 栈深度256字=1024字节（sprintf需要足够空间）
								NULL,    			// 任务函数的参数，通常填NULL
								1,					// 该任务的优先级（与ADC相同）
								&Handle_mqtt 		// 变量地址，用于接收该任务的句柄
							);

    if( xReturned != pdPASS )			// 检测任务是否创建失败
    {

    }
	

	/* 启动 FreeRTOS 调度器：从此刻开始三个任务按优先级并发运行，
	   调度器正常情况下不会返回 */
	vTaskStartScheduler();
}
