#include "stm32f10x.h"
#include "PWM.h"

// 电机方向控制引脚（PB3,PB4 左电机；PB5,PB6 右电机）
#define LEFT_IN1_PORT    GPIOB
#define LEFT_IN1_PIN     GPIO_Pin_3
#define LEFT_IN2_PORT    GPIOB
#define LEFT_IN2_PIN     GPIO_Pin_4

#define RIGHT_IN3_PORT   GPIOB
#define RIGHT_IN3_PIN    GPIO_Pin_5
#define RIGHT_IN4_PORT   GPIOB
#define RIGHT_IN4_PIN    GPIO_Pin_6

void Motor_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    // 左电机 IN1, IN2
    GPIO_InitStructure.GPIO_Pin = LEFT_IN1_PIN;
    GPIO_Init(LEFT_IN1_PORT, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = LEFT_IN2_PIN;
    GPIO_Init(LEFT_IN2_PORT, &GPIO_InitStructure);
    // 右电机 IN3, IN4
    GPIO_InitStructure.GPIO_Pin = RIGHT_IN3_PIN;
    GPIO_Init(RIGHT_IN3_PORT, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = RIGHT_IN4_PIN;
    GPIO_Init(RIGHT_IN4_PORT, &GPIO_InitStructure);

    PWM_Init();
}

int myabs(int a)
{
    return (a >= 0) ? a : -a;
}

void Limit(int *motor_left, int *motor_right)
{
    if (*motor_left > PWM_MAX)  *motor_left = PWM_MAX;
    if (*motor_left < PWM_MIN)  *motor_left = PWM_MIN;
    if (*motor_right > PWM_MAX) *motor_right = PWM_MAX;
    if (*motor_right < PWM_MIN) *motor_right = PWM_MIN;
}

void Set_Speed(int motor_l, int motor_r)
{
    // 左电机
    if (motor_l >= 0)
    {
        GPIO_WriteBit(LEFT_IN1_PORT, LEFT_IN1_PIN, Bit_SET);
        GPIO_WriteBit(LEFT_IN2_PORT, LEFT_IN2_PIN, Bit_RESET);
        TIM_SetCompare3(TIM2, motor_l);
    }
    else
    {
        GPIO_WriteBit(LEFT_IN1_PORT, LEFT_IN1_PIN, Bit_RESET);
        GPIO_WriteBit(LEFT_IN2_PORT, LEFT_IN2_PIN, Bit_SET);
        TIM_SetCompare3(TIM2, -motor_l);
    }
    // 右电机
    if (motor_r >= 0)
    {
        GPIO_WriteBit(RIGHT_IN3_PORT, RIGHT_IN3_PIN, Bit_SET);
        GPIO_WriteBit(RIGHT_IN4_PORT, RIGHT_IN4_PIN, Bit_RESET);
        TIM_SetCompare2(TIM2, motor_r);
    }
    else
    {
        GPIO_WriteBit(RIGHT_IN3_PORT, RIGHT_IN3_PIN, Bit_RESET);
        GPIO_WriteBit(RIGHT_IN4_PORT, RIGHT_IN4_PIN, Bit_SET);
        TIM_SetCompare2(TIM2, -motor_r);
    }
	if (motor_l > -8 && motor_l < 8) motor_l = 0;
    if (motor_r > -8 && motor_r < 8) motor_r = 0;
}