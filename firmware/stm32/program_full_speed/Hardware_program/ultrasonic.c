#include "ultrasonic.h"
#include "main.h" // 確保裡面有 Delay_us 的宣告

// 儲存4顆超音波的距離，陣列大小設5，索引 1~4 對應 ID 1~4
volatile float Sensor_Distance[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

// 儲存 Echo 上升沿的時間點
volatile uint16_t start_time[5] = {0};

void HCSR04_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    // 1. 開啟 GPIO, TIM6, 以及 SYSCFG 的時鐘 (SYSCFG 是設定外部中斷必備的!)
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB | 
                           RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_GPIOD, ENABLE);
    RCC_APB1PeriphClockCmd(HCSR04_TIM_CLK, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE); // 重要！要你要用外部中斷 (EXTI)，就一定要開這個時鐘

    // 2. 設定所有的 Trig 為推輓輸出
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;

    GPIO_InitStructure.GPIO_Pin = TRIG1_PIN; GPIO_Init(TRIG1_PORT, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = TRIG2_PIN; GPIO_Init(TRIG2_PORT, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = TRIG3_PIN; GPIO_Init(TRIG3_PORT, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = TRIG4_PIN; GPIO_Init(TRIG4_PORT, &GPIO_InitStructure);

    // 3. 設定所有的 Echo 為浮空輸入
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;

    GPIO_InitStructure.GPIO_Pin = ECHO1_PIN; GPIO_Init(ECHO1_PORT, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = ECHO2_PIN; GPIO_Init(ECHO2_PORT, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = ECHO3_PIN; GPIO_Init(ECHO3_PORT, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = ECHO4_PIN; GPIO_Init(ECHO4_PORT, &GPIO_InitStructure);

    // --- 4. EXTI 外部中斷腳位映射設定 ---
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOC, EXTI_PinSource3);  // ECHO1: PC3  -> EXTI3 命令 SYSCFG 把開關切換到 GPIOC
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOD, EXTI_PinSource15); // ECHO2: PD15 -> EXTI15
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOD, EXTI_PinSource11); // ECHO3: PD11 -> EXTI11
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOD, EXTI_PinSource9);  // ECHO4: PD9  -> EXTI9

    // --- 5. EXTI 初始化設定 (設定為雙邊沿觸發: 上升沿與下降沿都會觸發中斷) ---
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    
    EXTI_InitStructure.EXTI_Line = EXTI_Line3 | EXTI_Line9 | EXTI_Line11 | EXTI_Line15;
    EXTI_Init(&EXTI_InitStructure);

    // --- 6. NVIC 中斷優先級設定 ---
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2; // 優先級可以稍微調低，避免影響核心控制
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;

    // PC3 (EXTI3)
    NVIC_InitStructure.NVIC_IRQChannel = EXTI3_IRQn;
    NVIC_Init(&NVIC_InitStructure);
    
    // PD9 (EXTI9_5)
    NVIC_InitStructure.NVIC_IRQChannel = EXTI9_5_IRQn;
    NVIC_Init(&NVIC_InitStructure);
    
    // PD11, PD15 (EXTI15_10)
    NVIC_InitStructure.NVIC_IRQChannel = EXTI15_10_IRQn;
    NVIC_Init(&NVIC_InitStructure);

    // --- 7. TIM6 設定 (1us) ---
    TIM_TimeBaseStructure.TIM_Period = 0xFFFF; // 設為最大值，讓它自由溢位
    TIM_TimeBaseStructure.TIM_Prescaler = 84 - 1;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM6, &TIM_TimeBaseStructure);

    // 啟動 TIM6 (從此以後它就會一直在背景數數，我們不關閉它)
    TIM_Cmd(TIM6, ENABLE);

    // 預設將所有 Trig 拉低
    GPIO_ResetBits(TRIG1_PORT, TRIG1_PIN);
    GPIO_ResetBits(TRIG2_PORT, TRIG2_PIN);
    GPIO_ResetBits(TRIG3_PORT, TRIG3_PIN);
    GPIO_ResetBits(TRIG4_PORT, TRIG4_PIN);
}

// 觸發指定 ID 的超音波 (只發射，不等待！)
void HCSR04_Trigger(uint8_t sensor_id)
{
    GPIO_TypeDef* port_trig;
    uint16_t      pin_trig;

    switch(sensor_id)
    {
        case 1: port_trig = TRIG1_PORT; pin_trig = TRIG1_PIN; break;
        case 2: port_trig = TRIG2_PORT; pin_trig = TRIG2_PIN; break;
        case 3: port_trig = TRIG3_PORT; pin_trig = TRIG3_PIN; break;
        case 4: port_trig = TRIG4_PORT; pin_trig = TRIG4_PIN; break;
        default: return; 
    }

    // 發送 20us 高電位脈衝 (這裡微小的 20us Delay 是可以接受的，不會卡死主迴圈)
    GPIO_SetBits(port_trig, pin_trig);
    Delay_us(20); 
    GPIO_ResetBits(port_trig, pin_trig);
}

// 直接回傳記憶體中最新的距離值
float HCSR04_Read(uint8_t sensor_id)
{
    if(sensor_id >= 1 && sensor_id <= 4) {
        return Sensor_Distance[sensor_id];
    }
    return -1.0f;
}

// ==============================================================================
// 中斷服務常式 (ISRs) - 這裡處理時間的計算
// ==============================================================================

// 計算時間差與距離的共用小函式
void Calculate_Distance(uint8_t id, GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin)
{
    if (GPIO_ReadInputDataBit(GPIOx, GPIO_Pin) == SET) {
        // 升波：記錄起始時間
        start_time[id] = TIM_GetCounter(TIM6);
    } else {
        // 降波：計算時間差 (由於 TIM6 是一直跑的 16-bit Timer，強制轉型成 uint16_t 相減即可自動處理溢位)
        uint16_t end_time = TIM_GetCounter(TIM6);
        uint16_t time_diff = end_time - start_time[id];
        
        // 如果時間過長 (>30000us) 視為超距或錯誤，不更新距離
        if (time_diff < 30000) {
            Sensor_Distance[id] = (float)time_diff * 0.017f;
        }
    }
}

// EXTI3 處理 ECHO1 (PC3)
void EXTI3_IRQHandler(void)
{
    if(EXTI_GetITStatus(EXTI_Line3) != RESET) {
        Calculate_Distance(1, ECHO1_PORT, ECHO1_PIN);
        EXTI_ClearITPendingBit(EXTI_Line3); //將中斷清零
    }
}

// EXTI9_5 處理 ECHO4 (PD9)
void EXTI9_5_IRQHandler(void)
{
    if(EXTI_GetITStatus(EXTI_Line9) != RESET) {
        Calculate_Distance(4, ECHO4_PORT, ECHO4_PIN);
        EXTI_ClearITPendingBit(EXTI_Line9);
    }
}

// EXTI15_10 處理 ECHO2 (PD15) 與 ECHO3 (PD11)
void EXTI15_10_IRQHandler(void)
{
    if(EXTI_GetITStatus(EXTI_Line11) != RESET) {
        Calculate_Distance(3, ECHO3_PORT, ECHO3_PIN);
        EXTI_ClearITPendingBit(EXTI_Line11); 
    }
    
    if(EXTI_GetITStatus(EXTI_Line15) != RESET) {
        Calculate_Distance(2, ECHO2_PORT, ECHO2_PIN);
        EXTI_ClearITPendingBit(EXTI_Line15);
    }
}
