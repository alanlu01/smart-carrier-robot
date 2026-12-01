#include "main.h"

// --- 新增這區塊：引入 main.c 的全域變數 ---
#define RX_BUF_SIZE 64
extern char rx_buffer[RX_BUF_SIZE];
extern uint8_t rx_index;
extern uint8_t cmd_received_flag;
// ------------------------------------------

/**
 * @简  述  UART 串口初始化
 * @参  数  baud： 波特率设置
 * @返回值	 无
 */
// 串口1，自动下载电路
void UART1_Init(uint32_t baud)
{

	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;

	/* 串口 USART1配置 */
	// 打开GPIO和USART部件的时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

	// USART1对应引脚复用映射
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

	// USART1 端口配置
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	// USART1参数配置
	USART_InitStructure.USART_BaudRate = baud; // 波特率
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
	USART_Init(USART1, &USART_InitStructure);
	
	// --- 新增：開啟 UART1 接收中斷 (RXNE) ---
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    
  // --- 新增：NVIC 中斷優先級設定 ---
  NVIC_InitTypeDef NVIC_InitStructure;
  NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1; 
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  NVIC_Init(&NVIC_InitStructure);

	// 使能 USART， 配置完毕
	USART_Cmd(USART1, ENABLE);


}


/***********************************************
	功能介绍：	串口1发送字节
	函数参数：	dat 发送的字节
	返回值：		无
 ***********************************************/
void uart1_send_byte(u8 dat)
{
	USART_SendData(USART1, dat);
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)
		;
}

/***********************************************
	功能介绍：	串口1发送字符串
	函数参数：	*s 发送的字符串
	返回值：		无
 ***********************************************/
void uart1_send_str(u8 *s)
{
	while (*s)
	{
		uart1_send_byte(*s++);
	}
}




/**************************串口打印相关函数重定义********************************/
/**
 * @简  述  重定义putc函数（USART1）
 */
int fputc(int ch, FILE *f)
{
	/* Place your implementation of fputc here */
	/* e.g. write a character to the USART */
	USART_SendData(USART1, (uint8_t)ch);

	/* Loop until the end of transmission */
	while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET)
	{
	}

	return ch;
}

/**
 * @简  述  重定义getc函数（USART1）
 */
int fgetc(FILE *f)
{
	/* 等待串口1输入数据 */
	while (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) == RESET)
	{
	}

	return (int)USART_ReceiveData(USART1);
}

/******************* (C) 版权 2022 XTARK **************************************/

// 攔截 UART1 接收中斷
void USART1_IRQHandler(void)
{
    // 注意這裡全部改成 USART1
    if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        char res = USART_ReceiveData(USART1);
        
        // 如果收到起始字元 '$'，清空索引開始接收
        if (res == '$') {
            rx_index = 0;
            rx_buffer[rx_index++] = res;
        } 
        // 確保沒有超出緩衝區大小
        else if (rx_index > 0 && rx_index < RX_BUF_SIZE - 1) {
            rx_buffer[rx_index++] = res;
            
            // 收到結束字元 '#' 或換行符號 '\n'
            if (res == '#' || res == '\n') {
                rx_buffer[rx_index] = '\0'; // 補上字串結尾
                cmd_received_flag = 1;      // 立起處理旗標
            }
        }
        
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
}
