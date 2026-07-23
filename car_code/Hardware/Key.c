#include "stm32f10x.h"
#include "Delay.h"

void Key_Init(void)
{
    // 使能 GPIOC 时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;   // 上拉输入
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    // 按键1 -> PC13, 按键2 -> PC14
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_14;
    GPIO_Init(GPIOC, &GPIO_InitStructure);
}

uint8_t Key_GetNum(void)
{
    uint8_t KeyNum = 0;
    // 按键1 (PC13) 按下为低电平
    if (GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_13) == 0)
    {
        Delay_ms(20);
        while (GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_13) == 0);
        Delay_ms(20);
        KeyNum = 1;
    }
    // 按键2 (PC14) 按下为低电平
    if (GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_14) == 0)
    {
        Delay_ms(20);
        while (GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_14) == 0);
        Delay_ms(20);
        KeyNum = 2;
    }
    return KeyNum;
}