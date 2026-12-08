#include "stm32f10x.h"                  // Device header
#include "stdio.h"

extern volatile uint32_t g_ms; //定义在 stm32f10x_it.c

#define MIN_PLAY_GAP_MS   200 

void Delay(uint32_t time)  
{
    while(time--);
}

void GPIO_init()
{ 
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitTypeDef GPIO_InitStruct;
    
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStruct.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStruct);
    
    GPIO_InitStruct.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStruct.GPIO_Mode = GPIO_Mode_IPU;  
    GPIO_Init(GPIOA, &GPIO_InitStruct);
}

void USART_init()
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
    USART_InitTypeDef USART_InitStruct;
    USART_InitStruct.USART_BaudRate = 9600;
    USART_InitStruct.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStruct.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_InitStruct.USART_Parity = USART_Parity_No;
    USART_InitStruct.USART_StopBits = USART_StopBits_1;
    USART_InitStruct.USART_WordLength = USART_WordLength_8b;
    USART_Init(USART1, &USART_InitStruct);
    USART_Cmd(USART1, ENABLE);
}

void Send_Bytes(uint8_t bytes) 
{
    USART_SendData(USART1, bytes);
    while(USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
}

int fputc(int ch, FILE *f)
{
    Send_Bytes(ch);
    return ch;
}

int main()
{
    uint16_t data = 0;
		uint32_t last_play;
	
	
    GPIO_init();
    USART_init();
		
		if (SysTick_Config(SystemCoreClock / 1000) != 0)
		{
			while(1);
		}
		
		last_play = g_ms - MIN_PLAY_GAP_MS;
	
    while(1)
    {
        if(USART_GetFlagStatus(USART1, USART_FLAG_RXNE) == SET)
        {	  
            data = USART_ReceiveData(USART1);
					if(data == 'D' || (data >= '1' && data <= '8'))
					{
						if((uint32_t)(g_ms - last_play) >= MIN_PLAY_GAP_MS)
						{
							last_play = g_ms;
							
							if(data == 'D')
								printf("<G>1\r\n");
							else
								printf("<G>%c\r\n", (char)data);
						}
					}
				}
				else if (USART_GetFlagStatus(USART1,USART_FLAG_ORE) == SET)
					{
						(void)USART_ReceiveData(USART1);
					}	
        }
    }
