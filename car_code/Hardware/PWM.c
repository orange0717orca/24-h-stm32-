#include "stm32f10x.h"                  // STM32F1系列设备头文件
#include "PWM.h"

void PWM_Init(void)
{
    // ====== 1. 使能时钟 ======
    RCC_APB1PeriphClockCmd(PWM_TIM_CLK, ENABLE);   // 使能TIM2时钟（TIM2在APB1总线上）
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);  // 使能GPIOA时钟
    
    // ====== 2. 配置GPIO为复用推挽输出 ======
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;         // 复用推挽输出（让GPIO由定时器控制）
    GPIO_InitStructure.GPIO_Pin = PWM_PIN_A | PWM_PIN_B;    // PA2和PA1两个引脚
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;       // 引脚翻转速度50MHz
    GPIO_Init(PWM_GPIO, &GPIO_InitStructure);
    
    // ====== 3. 配置定时器时钟源 ======
    TIM_InternalClockConfig(PWM_TIMX);  // 使用内部时钟（72MHz）驱动定时器
    
    // ====== 4. 配置时基单元 ======
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;  // 不分频
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;  // 向上计数
    TIM_TimeBaseInitStructure.TIM_Period = 100 - 1;         // ARR自动重装载值=99
    TIM_TimeBaseInitStructure.TIM_Prescaler = 36 - 1;        // PSC预分频=35
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;      // 重复计数器=0
    TIM_TimeBaseInit(PWM_TIMX, &TIM_TimeBaseInitStructure);
    // PWM频率 = 72MHz / 36 / 100 = 20kHz
    
    // ====== 5. 配置输出比较通道 ======
    TIM_OCInitTypeDef TIM_OCInitStructure;
    TIM_OCStructInit(&TIM_OCInitStructure);  // 先填充默认值
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;        // PWM1模式
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High; // 输出高电平有效
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;  // 使能输出
    TIM_OCInitStructure.TIM_Pulse = 0;             // CCR捕获比较值=0（占空比初始为0%）
    TIM_OC3Init(PWM_TIMX, &TIM_OCInitStructure);   // 配置CH3 -> PA2
    TIM_OC2Init(PWM_TIMX, &TIM_OCInitStructure);   // 配置CH2 -> PA1 (LEFT电机)
    
    // ====== 6. 启动定时器 ======
    TIM_Cmd(PWM_TIMX, ENABLE);
}