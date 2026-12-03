#ifndef _DHTT11_H
#define _DHTT11_H

#include "stm32f4xx.h"
#include "delay.h"
#include "uart.h"
#include <stdbool.h>

bool DHT11_ReadData( uint8_t *temp, uint8_t *humi);

#endif
