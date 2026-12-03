#include "mqtt.h"



uint8_t sendbuf[1024] = {0};		// WIFI发送缓冲区
uint32_t sendcont = 0;

uint8_t revbuf[512] = {0};			// WIFI接收缓冲区
uint32_t revcnt = 0;


void USART3_IRQHandler(void)
{
	if(USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
	{
		revbuf[revcnt++] = USART_ReceiveData(USART3);
	}
}


bool mqtt_connect(char *client,char *username, char *passwd)
{
	memset((char *)sendbuf,0,1024);
	sendcont = 0;
	
	uint32_t cont = 0;				//用于多次少量循环等待计数
	
	uint32_t client_len   = strlen(client);		//客户端id长度
	uint32_t username_len = strlen(username);	//客户端id长度
	uint32_t passwd_len   = strlen(passwd);		//客户端id长度
	
	// 计算剩余报文长度
	uint32_t remdlen = 10 + 2 + client_len + 2 + username_len + 2 + passwd_len;
	
	// 创建MQTT连接报文（固定报头）
	sendbuf[sendcont++] = 0x10;
	do
	{
		uint8_t encodedByte = remdlen % 128;
		remdlen = remdlen / 128;
		if ( remdlen > 0 )
			encodedByte = encodedByte | 128;
		 sendbuf[sendcont++] = encodedByte;
	}
	while ( remdlen > 0 );
	
	// 创建MQTT连接报文（可变报头）
	sendbuf[sendcont++] = 0x00;
	sendbuf[sendcont++] = 0x04;
	sendbuf[sendcont++] = 'M';
	sendbuf[sendcont++] = 'Q';
	sendbuf[sendcont++] = 'T';
	sendbuf[sendcont++] = 'T';
	sendbuf[sendcont++] = 0x04;				// 协议级别(4)
	sendbuf[sendcont++] = 0xc2;				// 连接标志
	sendbuf[sendcont++] = 0x00;				// 保持连接时间（秒/S）
	sendbuf[sendcont++] = 0x6E;				// 保持连接120S
	
	// 创建MQTT连接报文（有效载荷：客户端id、用户名、密码）
	sendbuf[sendcont++] = BYTE1(client_len);
	sendbuf[sendcont++] = BYTE0(client_len);
	memcpy(&sendbuf[sendcont],client,client_len);
	sendcont += client_len;
	
	sendbuf[sendcont++] = BYTE1(username_len);
	sendbuf[sendcont++] = BYTE0(username_len);
	memcpy(&sendbuf[sendcont],username,username_len);
	sendcont += username_len;
	
	sendbuf[sendcont++] = BYTE1(passwd_len);
	sendbuf[sendcont++] = BYTE0(passwd_len);
	memcpy(&sendbuf[sendcont],passwd,passwd_len);
	sendcont += passwd_len;
	
	// 分析响应报文，判断是否连接成功
	USART3_SendByte((char *)sendbuf, sendcont);
	while(1)
	{
		delay_us(1000);
		if( revbuf[0] == 0x20 && revbuf[1] == 0x02 )
		{
			if( revbuf[3] == 0x00 )
			{
				USART1_SendString("连接已被服务端接受");
				return true;
			}
			else
			{
				switch( revbuf[3] )
				{
					case 0x00 : USART1_SendString("连接已被服务端接受");break;
					case 0x01 : USART1_SendString("服务端不支持客户端请求的 MQTT 协议级别");break;
					case 0x02 : USART1_SendString("客户端标识符是正确的 UTF-8 编码，但服务端不允许使用");break;
					case 0x03 : USART1_SendString("网络连接已建立，但 MQTT 服务不可用");break;
					case 0x04 : USART1_SendString("用户名或密码的数据格式无效");break;
					case 0x05 : USART1_SendString("客户端未被授权连接到此服务器");break;
				}
				return false;
			}
		}
		if( cont > 3000 )
		{
			return false;
		}
		cont++;
	}
}



/*
void mqtt_KeepLive( uint8_t secend)		//secend < 120
{
	uint8_t buf[3] = {0};				//用于存储待发送的心跳报文
	
	buf[0] = 0xc0;
	buf[1] = 0x00;
	
	USART3_SendByte((char *)buf, 2);	//发送心跳报文
}
*/



void mqtt_data()
{	
	memset((char *)sendbuf,0,1024);
	sendcont = 0;
	
	//创建有效载荷的cjson格式
	uint8_t DATA[128] = {0};
	sprintf( (char *)DATA, "{\"services\":[{\"service_id\":\"dht11\",\"properties\":{\"temp\":%d,\"humi\":%d,\"light\":%u}}]}", *temp, *humi, *light);
	
	//获取数据长度
	uint32_t Topic_Len = strlen(TOPIC);
	uint32_t Data_Len  = strlen((char *)DATA);
	uint32_t Remd_Len  = 2 + Topic_Len + Data_Len;
	
	// 创建固定报头
	sendbuf[sendcont++] = 0x30;
	do
	{
		uint8_t encodedByte = Remd_Len % 128;
		Remd_Len = Remd_Len / 128;
		if ( Remd_Len > 0 )
			encodedByte = encodedByte | 128;
		 sendbuf[sendcont++] = encodedByte;
	}
	while ( Remd_Len > 0 );
	
	// 创建可变报头
	sendbuf[sendcont++] = BYTE1(Topic_Len);
	sendbuf[sendcont++] = BYTE0(Topic_Len);
	memcpy( &sendbuf[sendcont], TOPIC, Topic_Len);
	sendcont += Topic_Len;
	
	// 创建有效载荷
	memcpy( &sendbuf[sendcont], DATA, Data_Len);
	sendcont += Data_Len;
	
	// 上传数据报文
	USART3_SendByte((char *)sendbuf, sendcont);
}
