#ifndef __PWM_H
#define __PWM_H

#define PWM_MAX  50
#define PWM_MIN -50

#define PWM_PIN_A               GPIO_Pin_2  // PA2 -> 右电机PWM (CH3? 原为CH3，注意核对)
#define PWM_PIN_B               GPIO_Pin_1  // PA1 -> 左电机PWM (CH2)
#define PWM_GPIO                GPIOA
#define PWM_TIMX                TIM2
#define PWM_PORT_CLK            RCC_APB2Periph_GPIOA
#define PWM_TIM_CLK             RCC_APB1Periph_TIM2

void PWM_Init(void);

#endif