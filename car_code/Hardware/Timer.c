
#include "stm32f10x.h"                  // 包含STM32F10x标准外设库头文件，提供寄存器定义和库函数声明

/**
 * @brief  TIM3定时器中断初始化函数
 * @param  arr: 自动重装载值（ARR），决定定时周期
 * @param  psc: 预分频器值（PSC），决定定时器时钟频率
 * @note   定时时间 = (psc+1)*(arr+1) / TIM3时钟频率（72MHz）
 */
void TIM3_Int_Init(u16 arr, u16 psc)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStruct;  // 定义定时器时基初始化结构体变量
    NVIC_InitTypeDef NVIC_InitStruct;                // 定义NVIC（嵌套向量中断控制器）初始化结构体变量

    // 步骤1：使能TIM3时钟（TIM3挂载在APB1总线上）
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    // 配置定时器时基参数
    TIM_TimeBaseInitStruct.TIM_Period = arr;         // 设置自动重装载值（ARR），计数器计数到该值后归零
    TIM_TimeBaseInitStruct.TIM_Prescaler = psc;      // 设置预分频器值（PSC），对72MHz时钟进行分频
    TIM_TimeBaseInitStruct.TIM_ClockDivision = 0;    // 时钟分频因子，0表示不分频（用于数字滤波器，这里不影响定时）
    TIM_TimeBaseInitStruct.TIM_CounterMode = TIM_CounterMode_Up; // 设置为向上计数模式（从0计数到ARR）

    // 步骤2：初始化TIM3时基单元（将上述配置写入TIM3寄存器）
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStruct);

    // 步骤3：使能TIM3的更新中断（当计数器溢出时产生中断）
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);

    // 配置NVIC中断优先级（使CPU能响应TIM3中断）
    NVIC_InitStruct.NVIC_IRQChannel = TIM3_IRQn;     // 指定中断通道为TIM3全局中断
    NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;     // 使能该中断通道
    NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 1; // 设置抢占优先级为1（数字越小优先级越高）
    NVIC_InitStruct.NVIC_IRQChannelSubPriority = 3;       // 设置响应优先级为3
    NVIC_Init(&NVIC_InitStruct);                     // 调用NVIC初始化函数，将配置应用到硬件寄存器
}
