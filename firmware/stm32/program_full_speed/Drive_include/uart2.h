#ifndef __UART2_H
#define __UART2_H

#include "stm32f4xx.h"
#include <stdio.h>

void UART2_Init(uint32_t baud);
void uart2_send_byte(uint8_t dat); //°lËÍ×Ô¹
void uart2_send_str(uint8_t *s); //°lËÍ×Ö·û´®
void uart2_printf(const char *fmt, ...); //°lËÍ¸ñÊ½»¯×Ö·û´®


#endif
