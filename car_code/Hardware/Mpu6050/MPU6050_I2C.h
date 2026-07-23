#ifndef __MPU6050_I2C_H
#define __MPU6050_I2C_H
#include "sys.h"
#include "delay.h"

// 重新定义 I2C 引脚为 PB10(SCL), PB11(SDA)
#define MPU6050_IIC_GPIO                   GPIOB
#define MPU6050_IIC_SCL_Pin                GPIO_Pin_10
#define MPU6050_IIC_SDA_Pin                GPIO_Pin_11

#define MPU6050_IIC_SCL                    PBout(10)
#define MPU6050_IIC_SDA                    PBout(11)
#define MPU6050_IIC_SDA_IN                 PBin(11)
#define MPU6050_IIC_delay_4us()            delay_us(4)

void MPU6050_IIC_IO_Init(void);
void MPU6050_IIC_SDA_IO_OUT(void);
void MPU6050_IIC_SDA_IO_IN(void);
void MPU6050_IIC_Start(void);
void MPU6050_IIC_Stop(void);
void MPU6050_IIC_Send_Byte(u8 txd);
u8   MPU6050_IIC_Read_Byte(u8 ack);
u8   MPU6050_IIC_Read_Ack(void);
void MPU6050_IIC_Send_Ack(u8 ack);

#endif