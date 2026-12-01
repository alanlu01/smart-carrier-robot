#ifndef __ULTRASONIC_H
#define __ULTRASONIC_H

#include "stm32f4xx.h"

// =========================================================
// 腳位定義 (與你原本的一模一樣，完全保留)
// =========================================================
// --- 超音波 1 號 ---
#define TRIG1_PORT GPIOC
#define TRIG1_PIN  GPIO_Pin_12
#define ECHO1_PORT GPIOC
#define ECHO1_PIN  GPIO_Pin_3

// --- 超音波 2 號 ---
#define TRIG2_PORT GPIOC
#define TRIG2_PIN  GPIO_Pin_8
#define ECHO2_PORT GPIOD
#define ECHO2_PIN  GPIO_Pin_15

// --- 超音波 3 號 ---
#define TRIG3_PORT GPIOD
#define TRIG3_PIN  GPIO_Pin_14
#define ECHO3_PORT GPIOD
#define ECHO3_PIN  GPIO_Pin_11

// --- 超音波 4 號 ---
#define TRIG4_PORT GPIOD
#define TRIG4_PIN  GPIO_Pin_10
#define ECHO4_PORT GPIOD
#define ECHO4_PIN  GPIO_Pin_9

// =========================================================
#define HCSR04_TIM_CLK  RCC_APB1Periph_TIM6
#define HCSR04_TIM      TIM6

// 全域距離變數，主程式可以直接讀取這些數值 (0是保留位，1~4對應四顆感測器)
extern volatile float Sensor_Distance[5];

// 函式宣告
void HCSR04_Init(void);
void HCSR04_Trigger(uint8_t sensor_id);    // 只負責發射超音波 (不阻塞)
float HCSR04_Read(uint8_t sensor_id);      // 讀取最新算出的距離

#endif
