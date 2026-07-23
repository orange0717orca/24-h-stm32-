#ifndef __ENCODER_H
#define __ENCODER_H

// 包含基础类型定义（u8等）
#include "stm32f10x.h"

float Track_err(void);

int PID_out(float error,int Target);
int PID_out_group1(float error,int Target);
int PID_out_group2(float error,int Target);
int pid_angle2(int target,int yaw);
int pid_angle_group1(int target,int yaw);
int pid_angle_group2(int target,int yaw);
void Final_Speed(int pid_out ,int base_speed);

// 新增：全黑线速度调整函数
void AdjustSpeedForAllOnes(int *left, int *right);

#endif