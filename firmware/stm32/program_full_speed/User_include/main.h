#ifndef __MAIN_H
#define __MAIN_H
#include <stdio.h>
#include <math.h>
#include "stm32f4xx.h"
#include "stdio.h"
#include "Sys.h"
#include "GPIO_int.h"

#include "uart1.h"
#include "y_motor.h"
#include "ultrasonic.h"
#include "uart2.h"
// --- 將這行加進去 ---
void UART1_Init(uint32_t bound); 
// ------------------

// Sys.c 的函式 (上一輪我們加的)
void SysTickConfig(void);
void Delay_us(uint32_t t);
void Delay_ms(uint32_t t);
u32 millis(void);

#endif
