#ifndef __TRACK_H
#define __TRACK_H

#include "stm32f10x.h"

// 传感器信号反转：1 = 反转（黑线输出高电平的模块请设为1），0 = 不反转
#define INFRARED_REVERSE   1

void Track_Init(void);
u8 Get_Infrared_State(void);

// 8路循迹引脚定义（第1路 PB7，原 PB12 空闲）
#define TRACK_PORT_SENSOR1   GPIOB
#define TRACK_PIN_SENSOR1    GPIO_Pin_7    // 第1路 (最高位)

#define TRACK_PORT_SENSOR2   GPIOB
#define TRACK_PIN_SENSOR2    GPIO_Pin_1    // 第2路

#define TRACK_PORT_SENSOR3   GPIOB
#define TRACK_PIN_SENSOR3    GPIO_Pin_0    // 第3路

#define TRACK_PORT_SENSOR4   GPIOA
#define TRACK_PIN_SENSOR4    GPIO_Pin_7    // 第4路

#define TRACK_PORT_SENSOR5   GPIOA
#define TRACK_PIN_SENSOR5    GPIO_Pin_6    // 第5路

#define TRACK_PORT_SENSOR6   GPIOA
#define TRACK_PIN_SENSOR6    GPIO_Pin_5    // 第6路

#define TRACK_PORT_SENSOR7   GPIOA
#define TRACK_PIN_SENSOR7    GPIO_Pin_4    // 第7路

#define TRACK_PORT_SENSOR8   GPIOA
#define TRACK_PIN_SENSOR8    GPIO_Pin_3    // 第8路 (最低位)

extern uint8_t TRACK1, TRACK2, TRACK3, TRACK4, TRACK5, TRACK6, TRACK7, TRACK8;

#endif