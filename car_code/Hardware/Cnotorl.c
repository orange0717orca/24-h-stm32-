/************************* 头文件包含模块 *************************/
#include "stm32f10x.h"          // STM32F10x标准库头文件，包含寄存器定义和库函数
#include "Motor.h"              // 电机控制模块头文件，提供Set_Speed等函数
#include "Timer.h"              // 定时器模块头文件（本文件中未直接使用，但保留依赖）
#include "TRACK.h"              // 循迹传感器模块头文件，提供Get_Infrared_State函数
#include "Cnotorl.h"            // 本模块自己的头文件，声明对外接口函数

/************************* 全局变量与宏定义模块 *************************/
float error;                    // 全局循迹误差变量（黑线偏移量），供外部调试使用

#define Kp    1.4               // 循迹PD控制的比例系数（模式1/2通用）
#define Kd    4.8               // 循迹PD控制的微分系数（模式1/2通用）

// 定义一个结构体，用于存储PID参数（比例和微分）
typedef struct { float kp; float kd; } PID_Params;
// 定义一个结构体，用于存储航向角PD参数
typedef struct { float kp; float kd; } HeadingPD_Params;

// 模式1/2循迹PID参数组（与上面Kp/Kd值相同，但独立存储，便于切换）
static const PID_Params pid_params_group1 = { 1.4f, 4.8f };
// 模式3/4循迹PID参数组（比例系数增大，微分相同，适合圆弧循迹）
static const PID_Params pid_params_group2 = { 2.8f, 4.8f };
// 模式1/2航向角PD参数组（比例0.5，微分3.5，适合直线行驶）
static const HeadingPD_Params pd_heading_group1 = { 0.5f, 3.5f };
// 模式3/4航向角PD参数组（较小参数，适合对角线行驶，避免过冲）
static const HeadingPD_Params pd_heading_group2 = { 0.07f, 0.45f };

u8 last_infrared_state = 0;     // 上一次读取的8路传感器状态，用于防抖

// 记录上一次正常行驶时的偏转方向（1=右转，-1=左转，0=未知）
static int last_turn_dir = 0;

// 全黑线时强制反向转向的差速强度（数值越大，转向越急）
#define ALL_ONES_TURN_FORCE  40

/************************* 循迹误差计算模块 *************************/
// 功能：根据8路传感器状态计算黑线偏移量（带防抖）
// 返回值：>0表示黑线偏右，<0偏左，0居中
float Track_err(void)
{
    u8 state = Get_Infrared_State();   // 读取当前8路传感器状态（bit7~bit0）
    static u8 same_state_cnt = 0;      // 连续相同状态的计数器（用于防抖）
    
    // 判断当前状态是否与上一次相同
    if (state == last_infrared_state)
        same_state_cnt++;               // 相同则计数器加1
    else                                // 状态发生变化
    {
        same_state_cnt = 0;             // 计数器清零
        last_infrared_state = state;    // 更新上一次状态
    }
    
    // 如果连续相同状态不足2次，说明可能是抖动，返回上一次的误差值
    if (same_state_cnt < 1)
        return error;                   // 防抖：忽略本次变化
    
    // 根据传感器状态查表确定误差值（黑线偏移量）
    switch(state)
    {
        case 0:     error= 0 ;  break;  // 00000000 无黑线
        case 16:    error= 1 ;  break;  // 00010000 中间偏右1格
        case 8:     error= 1 ;  break;  // 00001000 中间偏右1格
        case 24:    error= 0 ;  break;  // 00011000 黑线居中
        case 60:    error= 0 ;  break;  // 00111100 黑线居中
        case 126:   error= 0 ;  break;  // 01111110 黑线居中
        case 48:    error= 2 ;  break;  // 00110000 偏右2格
        case 32:    error= 2 ;  break;  // 00100000 偏右2格
        case 64:    error= 4 ;  break;  // 01000000 偏右4格
        case 96:    error= 4 ;  break;  // 01100000 偏右4格
        case 128:   error= 6 ;  break;  // 10000000 偏右6格（最右）
        case 192:   error= 6 ;  break;  // 11000000 偏右6格
        case 224:   error= 6 ;  break;  // 11100000 偏右6格
        case 160:   error= 6 ;  break;  // 10100000 偏右6格
        case 254:   error= 6 ;  break;  // 11111110 偏右6格
        case 252:   error= 6 ;  break;  // 11111100 偏右6格
        case 248:   error= 6 ;  break;  // 11111000 偏右6格
        case 240:   error= 6 ;  break;  // 11110000 偏右6格
        case 124:   error= 4 ;  break;  // 01111100 偏右4格
        case 120:   error= 4 ;  break;  // 01111000 偏右4格
        case 56:    error= 2 ;  break;  // 00111000 偏右2格
        case 12:    error= -2;  break;  // 00001100 偏左2格
        case 14:    error= -4;  break;  // 00001110 偏左4格
        case 30:    error= -4;  break;  // 00011110 偏左4格
        case 62:    error= -4;  break;  // 00111110 偏左4格
        case 31:    error= -6;  break;  // 00011111 偏左6格（最左）
        case 63:    error= -6;  break;  // 00111111 偏左6格
        case 125:   error= -6;  break;  // 01111111 偏左6格
        case 4:     error= -2;  break;  // 00000100 偏左2格
        case 28:    error= -2;  break;  // 00011100 偏左2格
        case 2:     error= -4;  break;  // 00000010 偏左4格
        case 6:     error= -4;  break;  // 00000110 偏左4格
        case 1:     error= -6;  break;  // 00000001 偏左6格
        case 3:     error= -6;  break;  // 00000011 偏左6格
        case 7:     error= -6;  break;  // 00000111 偏左6格
        case 15:    error= -6;  break;  // 00001111 偏左6格
        default: break;                  // 未知状态，保持上一次误差值
    }
    last_infrared_state = state;   // 更新上一次状态（已防抖确认）
    same_state_cnt = 0;            // 防抖计数器清零
    return error;                  // 返回计算好的误差值
}

/************************* 循迹PD控制模块 *************************/
// 通用循迹PD控制器（已废弃，仅保留兼容性，建议使用group版本）
int PID_out(float error, int Target)
{
    static int last_err = 0;       // 上一次的误差值（用于微分计算）
    int err = (int)error;          // 将浮点误差转为整数
    int out;                       // PID输出值
    int diff = err - last_err;     // 微分项 = 当前误差 - 上一次误差
    if (last_err == 0 && err != 0) // 若刚从0变为非0（刚进入黑线）
        diff = err / 2;            // 微分项减半，避免启动冲击
    out = Kp * err + Kd * diff;    // PD控制公式（无积分，防止超调）
    if (out > 35) out = 35;        // 输出限幅，防止差速过大导致甩尾
    if (out < -35) out = -35;
    last_err = err;                // 保存当前误差供下次使用
    return out;                    // 返回控制量（用于左右轮差速）
}

// 模式1/2专用循迹PID控制器（独立状态，使用pid_params_group1参数）
int PID_out_group1(float error, int Target)
{
    static int last_err1 = 0;      // 模式1/2的上一次误差
    int err = (int)error;
    int out;
    int diff = err - last_err1;
    if (last_err1 == 0 && err != 0)
        diff = err / 2;
    out = pid_params_group1.kp * err + pid_params_group1.kd * diff; // PD公式
    if (out > 35) out = 35;        // 限幅
    if (out < -35) out = -35;
    last_err1 = err;
    return out;
}

// 模式3/4专用循迹PID控制器（独立状态，使用pid_params_group2参数）
int PID_out_group2(float error, int Target)
{
    static int last_err2 = 0;      // 模式3/4的上一次误差
    int err = (int)error;
    int out;
    int diff = err - last_err2;
    if (last_err2 == 0 && err != 0)
        diff = err / 2;
    out = pid_params_group2.kp * err + pid_params_group2.kd * diff;
    if (out > 35) out = 35;
    if (out < -35) out = -35;
    last_err2 = err;
    return out;
}

/************************* 最终速度设置模块 *************************/
// 功能：根据PID输出和基础速度计算左右电机最终速度，并处理全黑线情况
void Final_Speed(int pid_out ,int base_speed)
{
    int left_speed = base_speed - pid_out;   // 左轮速度 = 基础 - PID（负反馈）
    int right_speed = base_speed + pid_out;  // 右轮速度 = 基础 + PID
    
    // 速度限幅（防止电机堵转或失控）
    #define MIN_SPEED 5
    #define MAX_SPEED 40
    left_speed = left_speed < MIN_SPEED ? MIN_SPEED : left_speed; // 下限5
    left_speed = left_speed > MAX_SPEED ? MAX_SPEED : left_speed; // 上限40
    right_speed = right_speed < MIN_SPEED ? MIN_SPEED : right_speed;
    right_speed = right_speed > MAX_SPEED ? MAX_SPEED : right_speed;
    
    // 全黑线时调整速度（持续反向直到退出）
    AdjustSpeedForAllOnes(&left_speed, &right_speed);
    
    Set_Speed(left_speed, right_speed);      // 设置电机最终速度
}

/************************* 航向角PD控制模块 *************************/
// 功能：直行时用航向角PD控制器保持直线（参数硬编码，兼容旧版）
int pid_angle2(int target, int yaw)
{
    static int err_last = 0;           // 上一次的航向误差
    int pid_a_out, err;
    int yaw0_360 = (yaw < 0) ? (yaw + 360) : yaw; // 将-180~180转换为0~360
    int target_360 = target;
    err = target_360 - yaw0_360;       // 计算角度误差
    if (err > 180)  err -= 360;        // 解决0-360°跳变问题（例如359°与0°）
    else if (err < -180) err += 360;
    int diff = err - err_last;         // 微分项
    if (err_last == 0 && err != 0)     // 启动时微分减半，避免冲击
        diff = err / 2;
    pid_a_out = (int)(0.5f * err + 3.5f * diff); // PD计算
    #define PID_A_OUT_MAX 20
    if (pid_a_out > PID_A_OUT_MAX) pid_a_out = PID_A_OUT_MAX; // 限幅
    if (pid_a_out < -PID_A_OUT_MAX) pid_a_out = -PID_A_OUT_MAX;
    err_last = err;
    return pid_a_out;                  // 返回控制量（用于调整左右速度差）
}

// 模式1/2专用航向角PD控制器（使用pd_heading_group1参数）
int pid_angle_group1(int target, int yaw)
{
    static int err_last1 = 0;          // 模式1/2的上一轮航向误差
    int pid_a_out, err;
    int yaw0_360 = (yaw < 0) ? (yaw + 360) : yaw;
    int target_360 = target;
    err = target_360 - yaw0_360;
    if (err > 180) err -= 360;
    else if (err < -180) err += 360;
    int diff = err - err_last1;
    if (err_last1 == 0 && err != 0)
        diff = err / 2;
    pid_a_out = (int)(pd_heading_group1.kp * err + pd_heading_group1.kd * diff);
    if (pid_a_out > PID_A_OUT_MAX) pid_a_out = PID_A_OUT_MAX;
    if (pid_a_out < -PID_A_OUT_MAX) pid_a_out = -PID_A_OUT_MAX;
    err_last1 = err;
    return pid_a_out;
}

// 模式3/4专用航向角PD控制器（使用pd_heading_group2参数）
int pid_angle_group2(int target, int yaw)
{
    static int err_last2 = 0;          // 模式3/4的上一轮航向误差
    int pid_a_out, err;
    int yaw0_360 = (yaw < 0) ? (yaw + 360) : yaw;
    int target_360 = target;
    err = target_360 - yaw0_360;
    if (err > 180) err -= 360;
    else if (err < -180) err += 360;
    int diff = err - err_last2;
    if (err_last2 == 0 && err != 0)
        diff = err / 2;
    pid_a_out = (int)(pd_heading_group2.kp * err + pd_heading_group2.kd * diff);
    if (pid_a_out > PID_A_OUT_MAX) pid_a_out = PID_A_OUT_MAX;
    if (pid_a_out < -PID_A_OUT_MAX) pid_a_out = -PID_A_OUT_MAX;
    err_last2 = err;
    return pid_a_out;
}

/************************* 全黑线处理函数（持续反向） *************************/
// 功能：当八路传感器状态为全1时，强制小车朝与上一次偏转相反的方向持续偏转
// 参数：left, right - 指向左右电机速度的指针，函数会直接修改它们
void AdjustSpeedForAllOnes(int *left, int *right)
{
    u8 state = Get_Infrared_State();   // 获取当前传感器状态
    
    if (state == 0xFF)   // 全黑线（11111111）：强制反向偏转（持续，直到状态退出）
    {
        // 根据上一次正常行驶时的偏转方向施加相反的差速
        if (last_turn_dir == 1)       // 上一次右转 → 现在左转（左轮减速，右轮加速）
        {
            *left  -= ALL_ONES_TURN_FORCE;
            *right += ALL_ONES_TURN_FORCE;
        }
        else if (last_turn_dir == -1) // 上一次左转 → 现在右转（左轮加速，右轮减速）
        {
            *left  += ALL_ONES_TURN_FORCE;
            *right -= ALL_ONES_TURN_FORCE;
        }
        else                          // 无历史方向，默认左转（右轮更快）
        {
            *left  -= ALL_ONES_TURN_FORCE;
            *right += ALL_ONES_TURN_FORCE;
        }
        
        // 限幅，防止超出电机允许范围（假设PWM范围为0~100）
        if (*left > 100) *left = 100;
        if (*left < 0)   *left = 0;
        if (*right > 100) *right = 100;
        if (*right < 0)   *right = 0;
    }
    else   // 非全黑线（包括全无和其他情况）：更新方向记录，不修改速度
    {
        // 根据左右速度差判断当前偏转方向，用于下一次全黑线时反向
        if (*left > *right)
            last_turn_dir = 1;    // 左轮更快 → 小车右转
        else if (*left < *right)
            last_turn_dir = -1;   // 右轮更快 → 小车左转
        // 速度相等则保持上次方向不变（不更新）
    }
}