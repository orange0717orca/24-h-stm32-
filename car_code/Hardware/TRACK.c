#include "stm32f10x.h"
#include "TRACK.h"

uint8_t TRACK1, TRACK2, TRACK3, TRACK4, TRACK5, TRACK6, TRACK7, TRACK8;

void Track_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_InitStructure.GPIO_Pin = TRACK_PIN_SENSOR1;
    GPIO_Init(TRACK_PORT_SENSOR1, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = TRACK_PIN_SENSOR2;
    GPIO_Init(TRACK_PORT_SENSOR2, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = TRACK_PIN_SENSOR3;
    GPIO_Init(TRACK_PORT_SENSOR3, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = TRACK_PIN_SENSOR4;
    GPIO_Init(TRACK_PORT_SENSOR4, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = TRACK_PIN_SENSOR5;
    GPIO_Init(TRACK_PORT_SENSOR5, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = TRACK_PIN_SENSOR6;
    GPIO_Init(TRACK_PORT_SENSOR6, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = TRACK_PIN_SENSOR7;
    GPIO_Init(TRACK_PORT_SENSOR7, &GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Pin = TRACK_PIN_SENSOR8;
    GPIO_Init(TRACK_PORT_SENSOR8, &GPIO_InitStructure);
}

u8 Get_Infrared_State(void)
{
    // 读取原始电平（假设白线=1，黑线=0，具体由模块决定）
    TRACK1 = GPIO_ReadInputDataBit(TRACK_PORT_SENSOR1, TRACK_PIN_SENSOR1);
    TRACK2 = GPIO_ReadInputDataBit(TRACK_PORT_SENSOR2, TRACK_PIN_SENSOR2);
    TRACK3 = GPIO_ReadInputDataBit(TRACK_PORT_SENSOR3, TRACK_PIN_SENSOR3);
    TRACK4 = GPIO_ReadInputDataBit(TRACK_PORT_SENSOR4, TRACK_PIN_SENSOR4);
    TRACK5 = GPIO_ReadInputDataBit(TRACK_PORT_SENSOR5, TRACK_PIN_SENSOR5);
    TRACK6 = GPIO_ReadInputDataBit(TRACK_PORT_SENSOR6, TRACK_PIN_SENSOR6);
    TRACK7 = GPIO_ReadInputDataBit(TRACK_PORT_SENSOR7, TRACK_PIN_SENSOR7);
    TRACK8 = GPIO_ReadInputDataBit(TRACK_PORT_SENSOR8, TRACK_PIN_SENSOR8);

#if INFRARED_REVERSE
    // 反转信号：黑线为1 -> 取反后变为0，白线为0 -> 取反后变为1
    TRACK1 = !TRACK1;
    TRACK2 = !TRACK2;
    TRACK3 = !TRACK3;
    TRACK4 = !TRACK4;
    TRACK5 = !TRACK5;
    TRACK6 = !TRACK6;
    TRACK7 = !TRACK7;
    TRACK8 = !TRACK8;
#endif

    // 组合成8位状态（第1路为最高位，第8路为最低位）
    u8 state = (TRACK1 << 7) | (TRACK2 << 6) | (TRACK3 << 5) | (TRACK4 << 4) |
               (TRACK5 << 3) | (TRACK6 << 2) | (TRACK7 << 1) | (TRACK8 << 0);

    return state;
}