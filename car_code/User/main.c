/************************* 头文件包含模块 *************************/
#include "stm32f10x.h"
#include "Delay.h"
#include "OLED.h"
#include "Motor.h"
#include "Key.h"
#include "TRACK.h"
#include "Cnotorl.h"
#include "mpu6050.h"
#include "inv_mpu.h"
#include "buzzer.h"
#include "LED.h"
#include "uart.h"

/************************* 全局变量定义模块 *************************/
int pid_out;
int find_err;
int pid_angle_group1(int target, int yaw); // 模式1/2航向角PD函数
int pid_angle_group2(int target, int yaw); // 模式3/4航向角PD函数

float target_angle = 0;
float Pitch, Roll, Yaw;
int16_t ax, ay, az, gx, gy, gz;

u8 MPU_Get_Gyroscope(short *gx, short *gy, short *gz);
u8 MPU_Get_Accelerometer(short *ax, short *ay, short *az);

int left=0, right=0, aleft=0, aright=0;
float Yaw0_360 = 0;
int ack = 0;

void Prompt_SoundLight(void);  // 声光提示辅助函数

/************************* 核心状态机变量 *************************/
uint8_t all_state = 0;
int step = 1;
int count = 0;

/************************* 主函数模块 *************************/
int main(void)
{
    // 禁用JTAG，释放PB3,PB4为普通GPIO（保留SWD调试）
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    Track_Init();
    LED_Init();
    buzzer_Init();
    Motor_Init();
    Key_Init();
    OLED_Init();
    MPU6050_Init();
    MPU6050_DMP_Init();

//	Set_Speed(25, 25);   // 左右速度相等
//    Delay_ms(5000);      // 运行5秒
//    Set_Speed(0, 0);     // 停止
    while (1)
    {
        buzzer_off();
        LED1_ON();

      

        OLED_ShowSignedNum(1, 1, Yaw, 5);
        OLED_ShowHexNum(2, 1, all_state, 4);
        OLED_ShowSignedNum(3, 1, step, 3);
        OLED_ShowBinNum(4, 1, Get_Infrared_State(), 8);

        switch (Key_GetNum())
        {
            case 1:
                if ((all_state & 0x000f) == 0x0000) all_state = 0x0001;
                else if ((all_state & 0x000f) == 0x0001) all_state = 0x0002;
                else if ((all_state & 0x000f) == 0x0002) all_state = 0x0003;
                else if ((all_state & 0x000f) == 0x0003) all_state = 0x0004;
                else if ((all_state & 0x000f) == 0x0004) all_state = 0x0001;
                break;
            case 2:
                all_state = all_state | 0x0010;
                break;
        }
        delay_ms(10);

        switch(all_state)
        {
            /************************* 模式1:基础要求1 A→B直行停车 *************************/
			// 路径:A点→直线100cm→B点停车,声光提示
			// 原理:MPU6050保持0°航向,直到检测到黑线(到达B点)
			case 17:  // 0x0011=模式1+启动标志
				delay_ms(200);  // 启动防抖延时
				while (Get_Infrared_State() == 0)  // 无黑线时保持直行
				{
					while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }
					ack = 1;
					
					// 将-180~+180°转换为0~360°航向角
					Yaw0_360 = (Yaw < 0) ? (Yaw + 360) : Yaw;
					int yaw_int = (int)(Yaw0_360 + 0.5f);  // 四舍五入为整数

					int pid_out = pid_angle_group1(0, yaw_int);  // 航向角PD控制，使用模式1/2参数组
					int aleft = 30 + pid_out;              // 左电机速度=基础速度-PID输出
					int aright = 30 - pid_out;             // 右电机速度=基础速度+PID输出
					Limit(&aleft, &aright);                // 速度限幅(0-100)
					Set_Speed(aleft, aright);              // 设置电机最终速度
					OLED_ShowSignedNum(1, 1, Yaw, 5);      // 实时显示航向角
				}				
				Set_Speed(0, 0);                          // 检测到黑线(到达B点),立即停车
				LED1_Turn();                              // LED翻转(光提示)
				buzzer_turn();                            // 蜂鸣器响一声(声提示)
				break;

			/************************* 模式2:基础要求2 顺向环形一圈 *************************/
			// 路径:A→B(直行)→B→C(右圆弧)→C→D(直行)→D→A(左圆弧)→停车
			// 要求:每点有声光提示,总时间≤30s
			case 18:  // 0x0012=模式2+启动标志
				buzzer_off();
				LED1_ON();
				delay_ms(100);  // 启动防抖延时
				while (1)
				{			
					switch (step)
					{
						case 1:  // 阶段1:A→B直行
							while (Get_Infrared_State() == 0)  // 无黑线时直行
							{	
								while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }
								ack = 1;
								Yaw0_360 = (Yaw < 0) ? (Yaw + 360) : Yaw;
								int yaw_int = (int)(Yaw0_360 + 0.5f);
								int pid_out = pid_angle_group1(0, yaw_int);  // 保持0°航向，使用模式1/2参数组
								int aleft = 25 + pid_out;
								int aright = 25 - pid_out;
								Limit(&aleft, &aright);
								Set_Speed(aleft, aright);
								OLED_ShowSignedNum(1, 1, Yaw, 5);
							}
							if (Get_Infrared_State() != 0)  // 检测到黑线(到达B点)
							{
								Set_Speed(0, 0);          // 立即停车
								delay_ms(50);             // 防抖延时
								PID_out_group1(0, 0);            // 重置模式1/2循迹PID
								find_err = 0.0f;
								step = 2;                 // 切换到右圆弧循迹
							}				
							break;
					
						case 2:  // 阶段2:B→C右圆弧循迹
							LED1_Turn();                  // 到达B点,光提示
							buzzer_turn();                // 到达B点,声提示
							while (Get_Infrared_State() != 0)  // 有黑线时循迹
							{
								while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }
								ack = 1;	
								OLED_ShowSignedNum(1, 1, Yaw, 5);
								OLED_ShowBinNum(4,1,Get_Infrared_State(),8);
								find_err = Track_err();    // 计算黑线偏移量
								pid_out = PID_out_group1(find_err, 0);  // 循迹PID控制，使用模式1/2参数组
								Final_Speed(pid_out, 25);  // 设置最终电机速度
							}		
							while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }
							if (Get_Infrared_State() == 0)  // 无黑线(到达C点)
							{
								LED1_Turn();              // 到达C点,光提示
								buzzer_turn();            // 到达C点,声提示
								Set_Speed(0, 0);
								delay_ms(200);					
								while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }
								ack = 1;
								step = 3;                 // 切换到C→D直行
							}
							else step = 2;
							break;			
					
						case 3:  // 阶段3:C→D直行
							while (Get_Infrared_State() == 0)  // 无黑线时直行
							{
								while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }
								ack = 1;			
								Yaw0_360 = (Yaw < 0) ? (Yaw + 360) : Yaw;
								int yaw_int = (int)(Yaw0_360 + 0.5f);
								int pid_out = pid_angle_group1(195, yaw_int);  // 保持180°航向，使用模式1/2参数组
								int aleft = 25  + pid_out;
								int aright = 25 - pid_out;
								Limit(&aleft, &aright);
								Set_Speed(aleft, aright);
								OLED_ShowSignedNum(1, 1, Yaw, 5);
							}
							if (Get_Infrared_State() != 0)  // 检测到黑线(到达D点)
							{
								Set_Speed(0, 0);
								delay_ms(50);
								PID_out_group1(0, 0);
								find_err = 0.0f;
								step = 4;                 // 切换到左圆弧循迹
							}
							else step = 3;
							break;	
	
						case 4:  // 阶段4:D→A左圆弧循迹
							LED1_Turn();                  // 到达D点,光提示
							buzzer_turn();                // 到达D点,声提示
							while (Get_Infrared_State() != 0)  // 有黑线时循迹
							{
								while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }
								ack = 1;	
								OLED_ShowSignedNum(1, 1, Yaw, 5);
								find_err = Track_err();
								pid_out = PID_out_group1(find_err, 0);
								Final_Speed(pid_out, 25);
							}
							if (Get_Infrared_State() == 0) step = 5;  // 无黑线(到达A点)
							else step = 4;
							break;				
						
						case 5:  // 阶段5:停车
							LED1_Turn();                  // 到达A点,光提示
							buzzer_turn();                // 到达A点,声提示
							while(1)                      // 永久停车
							{
								OLED_ShowSignedNum(1, 1, Yaw, 5);
								Set_Speed(0, 0);
								step = 999;
							}
							break;	
					}				
				}

            /************************* 模式3:基础要求3 交叉环形一圈 *************************/
			// 路径:A→C(对角线)→C→B(右圆弧反向)→B→D(对角线)→D→A(左圆弧反向)→停车
			case 19:  // 0x0013=模式3+启动标志
    buzzer_off();                          // 关闭蜂鸣器，确保启动时无声音
    LED1_ON();                             // 点亮LED1，作为启动指示
    delay_ms(10);                          // 延时10ms，防抖/等待外设稳定
    while (1)                              // 进入模式3主循环，直到任务完成停车
    {			
        switch (step)                      // 根据当前阶段step执行相应操作
        {
            case 1:  // 阶段1:A→C对角线直行
                delay_ms(100);             // 启动后延时100ms，避免误触发
                while (Get_Infrared_State() == 0)  // 未检测到黑线时，持续直行
                {	
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 阻塞等待DMP数据准备就绪，超时则设置ack=999
                    ack = 1;               // 数据读取成功，置ack标志
                    Yaw0_360 = (Yaw < 0) ? (Yaw + 360) : Yaw;  // 将-180~180°航向角转换为0~360°
                    int yaw_int = (int)(Yaw0_360 + 0.5f);       // 四舍五入取整，得到整数航向角
                    
					int pid_out = pid_angle_group2(143, yaw_int);     // 计算航向角PD，目标143°，使用模式3/4参数组
                    int aleft = 25 - pid_out;                   // 左轮速度 = 基础速度30 - PID输出
                    int aright = 25 + pid_out;                  // 右轮速度 = 基础速度30 + PID输出
                    Limit(&aleft, &aright);                     // 限制左右轮速度在0~100范围内
					AdjustSpeedForAllOnes(&aleft, &aright);   // 新增
                    Set_Speed(aleft, aright);                   // 设置电机速度
                    OLED_ShowSignedNum(1, 1, Yaw, 5);           // 在OLED第一行显示当前航向角
                }
                if (Get_Infrared_State() != 0)  // 检测到黑线（到达C点）
                {
                    Set_Speed(0, 0);             // 立即停车
                    delay_ms(50);                // 短暂延时防抖
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID积分量
                    find_err = 0.0f;            // 清除循迹误差
                    step = 2;                   // 切换到阶段2（C→B右圆弧反向循迹）
                }
                break;
        
            case 2:  // 阶段2:C→B右圆弧反向循迹
                LED1_Turn();                     // 翻转LED1，声光提示到达C点
                buzzer_turn();                   // 蜂鸣器响一声，声光提示到达C点
                while (Get_Infrared_State() != 0)  // 有黑线时持续循迹
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待DMP数据
                    ack = 1;                     // 数据就绪
                    OLED_ShowSignedNum(1, 1, Yaw, 5);          // 显示当前航向角
                    find_err = Track_err();                    // 读取红外传感器，计算黑线偏移量
					pid_out = PID_out_group2(find_err, 0);            // 循迹PID计算，使用模式3/4参数组
                    Final_Speed(pid_out, 25);                  // 根据PID输出设定电机速度，基础速度25
                }	
                LED1_Turn();                     // 检测到黑线消失（到达B点），翻转LED提示
                buzzer_turn();                   // 蜂鸣器提示到达B点
                if (Get_Infrared_State() == 0)   // 确认无黑线（到达B点）
                {
                    Set_Speed(0, 0);             // 停车
                    delay_ms(50);                // 防抖延时
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID积分
                    find_err = 0.0f;            // 清除误差
                    step = 3;                   // 切换到阶段3（B→D对角线直行）
                }
                break;			
        
            case 3:  // 阶段3:B→D对角线直行
                while (Get_Infrared_State() == 0)  // 无黑线时持续直行
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待DMP数据
                    ack = 1;                     // 数据就绪
                    Yaw0_360 = (Yaw < 0) ? (Yaw + 360) : Yaw;  // 转换航向角为0~360°
                    int yaw_int = (int)(Yaw0_360 + 0.5f);       // 取整
					int pid_out = pid_angle_group2(40, yaw_int);      // 航向角PD，目标37°，使用模式3/4参数组
                    int aleft = 25 - pid_out;                   // 左轮速度
                    int aright = 25 + pid_out;                  // 右轮速度
                    Limit(&aleft, &aright);                     // 限幅
                    Set_Speed(aleft, aright);                   // 设置电机
                    OLED_ShowSignedNum(1, 1, Yaw, 5);           // 显示航向角
                }
                if (Get_Infrared_State() != 0)  // 检测到黑线（到达D点）
                {
                    Set_Speed(0, 0);             // 停车
                    delay_ms(50);                // 延时防抖
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID
                    find_err = 0.0f;            // 清除误差
                    step = 4;                   // 切换到阶段4（D→A左圆弧反向循迹）
                }
                break;	
        
            case 4:  // 阶段4:D→A左圆弧反向循迹
                LED1_Turn();                     // 翻转LED，提示到达D点
                buzzer_turn();                   // 蜂鸣器提示
                while (Get_Infrared_State() != 0)  // 有黑线时持续循迹
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待数据
                    ack = 1;                     // 数据就绪
                    OLED_ShowSignedNum(1, 1, Yaw, 5);          // 显示航向角
                    find_err = Track_err();                    // 读取黑线偏差
					pid_out = PID_out_group2(find_err, 0);            // 循迹PID，使用模式3/4参数组
                    Final_Speed(pid_out, 22);                  // 设置电机速度，基础速度22
                }
                if (Get_Infrared_State() == 0)   // 无黑线（到达A点）
                {
                    Set_Speed(0, 0);             // 停车
                    delay_ms(50);                // 防抖
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID
                    find_err = 0.0f;            // 清除误差
                    step = 5;                   // 切换到阶段5（永久停车）
                }
                break;				
        
            case 5:  // 阶段5:停车
                LED1_Turn();                     // 翻转LED，提示到达A点
                buzzer_turn();                   // 蜂鸣器提示任务完成
                while(1)                         // 永久循环，保持停车状态
                {
                    OLED_ShowSignedNum(1, 1, Yaw, 5);  // 显示当前航向角（维持）
                    Set_Speed(0, 0);                   // 保持停车
                    step = 999;                        // 设置一个非运行状态，防止意外跳转
                }
                break;	
        }				
    }

            /************************* 模式4:基础要求4 交叉环形连续4圈 *************************/
			// 路径:重复A-C-B-D-A路径4次后停车
			case 20:  // 0x0014=模式4+启动标志
				buzzer_off();
				LED1_ON();
				delay_ms(10);
				while (1)
				{			
					switch (step)
					{
						// 第1圈
						case 1:  // 阶段1:A→C对角线直行
                delay_ms(100);             // 启动后延时100ms，避免误触发
                while (Get_Infrared_State() == 0)  // 未检测到黑线时，持续直行
                {	
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 阻塞等待DMP数据准备就绪，超时则设置ack=999
                    ack = 1;               // 数据读取成功，置ack标志
                    Yaw0_360 = (Yaw < 0) ? (Yaw + 360) : Yaw;  // 将-180~180°航向角转换为0~360°
                    int yaw_int = (int)(Yaw0_360 + 0.5f);       // 四舍五入取整，得到整数航向角
                    
					int pid_out = pid_angle_group2(143, yaw_int);     // 计算航向角PD，目标143°，使用模式3/4参数组
                    int aleft = 25 - pid_out;                   // 左轮速度 = 基础速度30 - PID输出
                    int aright = 25 + pid_out;                  // 右轮速度 = 基础速度30 + PID输出
                    Limit(&aleft, &aright);                     // 限制左右轮速度在0~100范围内
                    Set_Speed(aleft, aright);                   // 设置电机速度
					AdjustSpeedForAllOnes(&aleft, &aright);
                    OLED_ShowSignedNum(1, 1, Yaw, 5);           // 在OLED第一行显示当前航向角
                }
                if (Get_Infrared_State() != 0)  // 检测到黑线（到达C点）
                {
                    Set_Speed(0, 0);             // 立即停车
                    delay_ms(50);                // 短暂延时防抖
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID积分量
                    find_err = 0.0f;            // 清除循迹误差
                    step = 2;                   // 切换到阶段2（C→B右圆弧反向循迹）
                }
                break;
        
            case 2:  // 阶段2:C→B右圆弧反向循迹
                LED1_Turn();                     // 翻转LED1，声光提示到达C点
                buzzer_turn();                   // 蜂鸣器响一声，声光提示到达C点
                while (Get_Infrared_State() != 0)  // 有黑线时持续循迹
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待DMP数据
                    ack = 1;                     // 数据就绪
                    OLED_ShowSignedNum(1, 1, Yaw, 5);          // 显示当前航向角
                    find_err = Track_err();                    // 读取红外传感器，计算黑线偏移量
					pid_out = PID_out_group2(find_err, 0);            // 循迹PID计算，使用模式3/4参数组
                    Final_Speed(pid_out, 25);                  // 根据PID输出设定电机速度，基础速度25
                }	
                LED1_Turn();                     // 检测到黑线消失（到达B点），翻转LED提示
                buzzer_turn();                   // 蜂鸣器提示到达B点
                if (Get_Infrared_State() == 0)   // 确认无黑线（到达B点）
                {
                    Set_Speed(0, 0);             // 停车
                    delay_ms(50);                // 防抖延时
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID积分
                    find_err = 0.0f;            // 清除误差
                    step = 3;                   // 切换到阶段3（B→D对角线直行）
                }
                break;			
        
            case 3:  // 阶段3:B→D对角线直行
                while (Get_Infrared_State() == 0)  // 无黑线时持续直行
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待DMP数据
                    ack = 1;                     // 数据就绪
                    Yaw0_360 = (Yaw < 0) ? (Yaw + 360) : Yaw;  // 转换航向角为0~360°
                    int yaw_int = (int)(Yaw0_360 + 0.5f);       // 取整
					int pid_out = pid_angle_group2(40, yaw_int);      // 航向角PD，目标37°，使用模式3/4参数组
                    int aleft = 25 - pid_out;                   // 左轮速度
                    int aright = 25 + pid_out;                  // 右轮速度
                    Limit(&aleft, &aright);                     // 限幅
					AdjustSpeedForAllOnes(&aleft, &aright);
                    Set_Speed(aleft, aright);                   // 设置电机
                    OLED_ShowSignedNum(1, 1, Yaw, 5);           // 显示航向角
                }
                if (Get_Infrared_State() != 0)  // 检测到黑线（到达D点）
                {
                    Set_Speed(0, 0);             // 停车
                    delay_ms(50);                // 延时防抖
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID
                    find_err = 0.0f;            // 清除误差
                    step = 4;                   // 切换到阶段4（D→A左圆弧反向循迹）
                }
                break;	
						
						case 4:  // 阶段4:D→A左圆弧反向循迹
                LED1_Turn();                     // 翻转LED，提示到达D点
                buzzer_turn();                   // 蜂鸣器提示
                while (Get_Infrared_State() != 0)  // 有黑线时持续循迹
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待数据
                    ack = 1;                     // 数据就绪
                    OLED_ShowSignedNum(1, 1, Yaw, 5);          // 显示航向角
                    find_err = Track_err();                    // 读取黑线偏差
					pid_out = PID_out_group2(find_err, 0);            // 循迹PID，使用模式3/4参数组
                    Final_Speed(pid_out, 22);                  // 设置电机速度，基础速度22
                }
				LED1_Turn();                     // 检测到黑线消失（到达B点），翻转LED提示
                buzzer_turn();
							if (Get_Infrared_State() == 0)
							{
								Set_Speed(0, 0);
								delay_ms(50);
								PID_out_group2(0, 0);
								find_err = 0.0f;
								step = 5;
							}
							break;				
						
						// 第2圈
						case 5:  // 阶段1:A→C对角线直行
                delay_ms(100);             // 启动后延时100ms，避免误触发
                while (Get_Infrared_State() == 0)  // 未检测到黑线时，持续直行
                {	
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 阻塞等待DMP数据准备就绪，超时则设置ack=999
                    ack = 1;               // 数据读取成功，置ack标志
                    Yaw0_360 = (Yaw < 0) ? (Yaw + 360) : Yaw;  // 将-180~180°航向角转换为0~360°
                    int yaw_int = (int)(Yaw0_360 + 0.5f);       // 四舍五入取整，得到整数航向角
                    
					int pid_out = pid_angle_group2(153, yaw_int);     // 计算航向角PD，目标143°，使用模式3/4参数组
                    int aleft = 25 - pid_out;                   // 左轮速度 = 基础速度30 - PID输出
                    int aright = 25 + pid_out;                  // 右轮速度 = 基础速度30 + PID输出
                    Limit(&aleft, &aright);                     // 限制左右轮速度在0~100范围内
					AdjustSpeedForAllOnes(&aleft, &aright);
                    Set_Speed(aleft, aright);                   // 设置电机速度
                    OLED_ShowSignedNum(1, 1, Yaw, 5);           // 在OLED第一行显示当前航向角
                }
                if (Get_Infrared_State() != 0)  // 检测到黑线（到达C点）
                {
                    Set_Speed(0, 0);             // 立即停车
                    delay_ms(50);                // 短暂延时防抖
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID积分量
                    find_err = 0.0f;            // 清除循迹误差
                    step = 6;                   // 切换到阶段2（C→B右圆弧反向循迹）
                }
                break;
        
            case 6:  // 阶段2:C→B右圆弧反向循迹
                LED1_Turn();                     // 翻转LED1，声光提示到达C点
                buzzer_turn();                   // 蜂鸣器响一声，声光提示到达C点
                while (Get_Infrared_State() != 0)  // 有黑线时持续循迹
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待DMP数据
                    ack = 1;                     // 数据就绪
                    OLED_ShowSignedNum(1, 1, Yaw, 5);          // 显示当前航向角
                    find_err = Track_err();                    // 读取红外传感器，计算黑线偏移量
					pid_out = PID_out_group2(find_err, 0);            // 循迹PID计算，使用模式3/4参数组
                    Final_Speed(pid_out, 25);                  // 根据PID输出设定电机速度，基础速度25
                }	
                LED1_Turn();                     // 检测到黑线消失（到达B点），翻转LED提示
                buzzer_turn();                   // 蜂鸣器提示到达B点
                if (Get_Infrared_State() == 0)   // 确认无黑线（到达B点）
                {
                    Set_Speed(0, 0);             // 停车
                    delay_ms(50);                // 防抖延时
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID积分
                    find_err = 0.0f;            // 清除误差
                    step = 7;                   // 切换到阶段3（B→D对角线直行）
                }
                break;			
        
            case 7:  // 阶段3:B→D对角线直行
                while (Get_Infrared_State() == 0)  // 无黑线时持续直行
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待DMP数据
                    ack = 1;                     // 数据就绪
                    Yaw0_360 = (Yaw < 0) ? (Yaw + 360) : Yaw;  // 转换航向角为0~360°
                    int yaw_int = (int)(Yaw0_360 + 0.5f);       // 取整
					int pid_out = pid_angle_group2(49, yaw_int);      // 航向角PD，目标37°，使用模式3/4参数组
                    int aleft = 25 - pid_out;                   // 左轮速度
                    int aright = 25 + pid_out;                  // 右轮速度
                    Limit(&aleft, &aright);                     // 限幅
					AdjustSpeedForAllOnes(&aleft, &aright);
                    Set_Speed(aleft, aright);                   // 设置电机
                    OLED_ShowSignedNum(1, 1, Yaw, 5);           // 显示航向角
                }
                if (Get_Infrared_State() != 0)  // 检测到黑线（到达D点）
                {
                    Set_Speed(0, 0);             // 停车
                    delay_ms(50);                // 延时防抖
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID
                    find_err = 0.0f;            // 清除误差
                    step = 8;                   // 切换到阶段4（D→A左圆弧反向循迹）
                }
                break;	
						
						case 8:  // 阶段4:D→A左圆弧反向循迹
                LED1_Turn();                     // 翻转LED，提示到达D点
                buzzer_turn();                   // 蜂鸣器提示
                while (Get_Infrared_State() != 0)  // 有黑线时持续循迹
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待数据
                    ack = 1;                     // 数据就绪
                    OLED_ShowSignedNum(1, 1, Yaw, 5);          // 显示航向角
                    find_err = Track_err();                    // 读取黑线偏差
					pid_out = PID_out_group2(find_err, 0);            // 循迹PID，使用模式3/4参数组
                    Final_Speed(pid_out, 22);                  // 设置电机速度，基础速度22
                }
				LED1_Turn();                     // 检测到黑线消失（到达B点），翻转LED提示
                buzzer_turn();
							if (Get_Infrared_State() == 0)
							{
								Set_Speed(0, 0);
								delay_ms(50);
								PID_out_group2(0, 0);
								find_err = 0.0f;
								step = 9;
							}
							break;				
						
						// 第3圈
						case 9:  // 阶段1:A→C对角线直行
                delay_ms(100);             // 启动后延时100ms，避免误触发
                while (Get_Infrared_State() == 0)  // 未检测到黑线时，持续直行
                {	
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 阻塞等待DMP数据准备就绪，超时则设置ack=999
                    ack = 1;               // 数据读取成功，置ack标志
                    Yaw0_360 = (Yaw < 0) ? (Yaw + 360) : Yaw;  // 将-180~180°航向角转换为0~360°
                    int yaw_int = (int)(Yaw0_360 + 0.5f);       // 四舍五入取整，得到整数航向角
                    
					int pid_out = pid_angle_group2(159, yaw_int);     // 计算航向角PD，目标143°，使用模式3/4参数组
                    int aleft = 25 - pid_out;                   // 左轮速度 = 基础速度30 - PID输出
                    int aright = 25 + pid_out;                  // 右轮速度 = 基础速度30 + PID输出
                    Limit(&aleft, &aright);                     // 限制左右轮速度在0~100范围内
                    Set_Speed(aleft, aright);                   // 设置电机速度
                    OLED_ShowSignedNum(1, 1, Yaw, 5);           // 在OLED第一行显示当前航向角
                }
                if (Get_Infrared_State() != 0)  // 检测到黑线（到达C点）
                {
                    Set_Speed(0, 0);             // 立即停车
                    delay_ms(50);                // 短暂延时防抖
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID积分量
                    find_err = 0.0f;            // 清除循迹误差
                    step = 10;                   // 切换到阶段2（C→B右圆弧反向循迹）
                }
                break;
        
            case 10:  // 阶段2:C→B右圆弧反向循迹
                LED1_Turn();                     // 翻转LED1，声光提示到达C点
                buzzer_turn();                   // 蜂鸣器响一声，声光提示到达C点
                while (Get_Infrared_State() != 0)  // 有黑线时持续循迹
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待DMP数据
                    ack = 1;                     // 数据就绪
                    OLED_ShowSignedNum(1, 1, Yaw, 5);          // 显示当前航向角
                    find_err = Track_err();                    // 读取红外传感器，计算黑线偏移量
					pid_out = PID_out_group2(find_err, 0);            // 循迹PID计算，使用模式3/4参数组
                    Final_Speed(pid_out, 25);                  // 根据PID输出设定电机速度，基础速度25
                }	
                LED1_Turn();                     // 检测到黑线消失（到达B点），翻转LED提示
                buzzer_turn();                   // 蜂鸣器提示到达B点
                if (Get_Infrared_State() == 0)   // 确认无黑线（到达B点）
                {
                    Set_Speed(0, 0);             // 停车
                    delay_ms(50);                // 防抖延时
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID积分
                    find_err = 0.0f;            // 清除误差
                    step = 11;                   // 切换到阶段3（B→D对角线直行）
                }
                break;			
        
            case 11:  // 阶段3:B→D对角线直行
                while (Get_Infrared_State() == 0)  // 无黑线时持续直行
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待DMP数据
                    ack = 1;                     // 数据就绪
                    Yaw0_360 = (Yaw < 0) ? (Yaw + 360) : Yaw;  // 转换航向角为0~360°
                    int yaw_int = (int)(Yaw0_360 + 0.5f);       // 取整
					int pid_out = pid_angle_group2(57, yaw_int);      // 航向角PD，目标37°，使用模式3/4参数组
                    int aleft = 25 - pid_out;                   // 左轮速度
                    int aright = 25 + pid_out;                  // 右轮速度
                    Limit(&aleft, &aright);                     // 限幅
                    Set_Speed(aleft, aright);                   // 设置电机
                    OLED_ShowSignedNum(1, 1, Yaw, 5);           // 显示航向角
                }
                if (Get_Infrared_State() != 0)  // 检测到黑线（到达D点）
                {
                    Set_Speed(0, 0);             // 停车
                    delay_ms(50);                // 延时防抖
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID
                    find_err = 0.0f;            // 清除误差
                    step = 12;                   // 切换到阶段4（D→A左圆弧反向循迹）
                }
                break;	
						
						case 12:  // 阶段4:D→A左圆弧反向循迹
                LED1_Turn();                     // 翻转LED，提示到达D点
                buzzer_turn();                   // 蜂鸣器提示
                while (Get_Infrared_State() != 0)  // 有黑线时持续循迹
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待数据
                    ack = 1;                     // 数据就绪
                    OLED_ShowSignedNum(1, 1, Yaw, 5);          // 显示航向角
                    find_err = Track_err();                    // 读取黑线偏差
					pid_out = PID_out_group2(find_err, 0);            // 循迹PID，使用模式3/4参数组
                    Final_Speed(pid_out, 22);                  // 设置电机速度，基础速度22
                }
				LED1_Turn();                     // 翻转LED，提示到达D点
                buzzer_turn();
							if (Get_Infrared_State() == 0)
							{
								Set_Speed(0, 0);
								delay_ms(50);
								PID_out_group2(0, 0);
								find_err = 0.0f;
								step = 13;
							}
							break;				
						
						// 第4圈
						case 13:  // 阶段1:A→C对角线直行
                delay_ms(100);             // 启动后延时100ms，避免误触发
                while (Get_Infrared_State() == 0)  // 未检测到黑线时，持续直行
                {	
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 阻塞等待DMP数据准备就绪，超时则设置ack=999
                    ack = 1;               // 数据读取成功，置ack标志
                    Yaw0_360 = (Yaw < 0) ? (Yaw + 360) : Yaw;  // 将-180~180°航向角转换为0~360°
                    int yaw_int = (int)(Yaw0_360 + 0.5f);       // 四舍五入取整，得到整数航向角
                    
					int pid_out = pid_angle_group2(166, yaw_int);     // 计算航向角PD，目标143°，使用模式3/4参数组
                    int aleft = 25 - pid_out;                   // 左轮速度 = 基础速度30 - PID输出
                    int aright = 25 + pid_out;                  // 右轮速度 = 基础速度30 + PID输出
                    Limit(&aleft, &aright);                     // 限制左右轮速度在0~100范围内
                    Set_Speed(aleft, aright);                   // 设置电机速度
                    OLED_ShowSignedNum(1, 1, Yaw, 5);           // 在OLED第一行显示当前航向角
                }
                if (Get_Infrared_State() != 0)  // 检测到黑线（到达C点）
                {
                    Set_Speed(0, 0);             // 立即停车
                    delay_ms(50);                // 短暂延时防抖
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID积分量
                    find_err = 0.0f;            // 清除循迹误差
                    step = 14;                   // 切换到阶段2（C→B右圆弧反向循迹）
                }
                break;
        
            case 14:  // 阶段2:C→B右圆弧反向循迹
                LED1_Turn();                     // 翻转LED1，声光提示到达C点
                buzzer_turn();                   // 蜂鸣器响一声，声光提示到达C点
                while (Get_Infrared_State() != 0)  // 有黑线时持续循迹
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待DMP数据
                    ack = 1;                     // 数据就绪
                    OLED_ShowSignedNum(1, 1, Yaw, 5);          // 显示当前航向角
                    find_err = Track_err();                    // 读取红外传感器，计算黑线偏移量
					pid_out = PID_out_group2(find_err, 0);            // 循迹PID计算，使用模式3/4参数组
                    Final_Speed(pid_out, 25);                  // 根据PID输出设定电机速度，基础速度25
                }	
                LED1_Turn();                     // 检测到黑线消失（到达B点），翻转LED提示
                buzzer_turn();                   // 蜂鸣器提示到达B点
                if (Get_Infrared_State() == 0)   // 确认无黑线（到达B点）
                {
                    Set_Speed(0, 0);             // 停车
                    delay_ms(50);                // 防抖延时
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID积分
                    find_err = 0.0f;            // 清除误差
                    step = 15;                   // 切换到阶段3（B→D对角线直行）
                }
                break;			
        
            case 15:  // 阶段3:B→D对角线直行
                while (Get_Infrared_State() == 0)  // 无黑线时持续直行
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待DMP数据
                    ack = 1;                     // 数据就绪
                    Yaw0_360 = (Yaw < 0) ? (Yaw + 360) : Yaw;  // 转换航向角为0~360°
                    int yaw_int = (int)(Yaw0_360 + 0.5f);       // 取整
					int pid_out = pid_angle_group2(62, yaw_int);      // 航向角PD，目标37°，使用模式3/4参数组
                    int aleft = 25 - pid_out;                   // 左轮速度
                    int aright = 25 + pid_out;                  // 右轮速度
                    Limit(&aleft, &aright);                     // 限幅
                    Set_Speed(aleft, aright);                   // 设置电机
                    OLED_ShowSignedNum(1, 1, Yaw, 5);           // 显示航向角
                }
                if (Get_Infrared_State() != 0)  // 检测到黑线（到达D点）
                {
                    Set_Speed(0, 0);             // 停车
                    delay_ms(50);                // 延时防抖
					PID_out_group2(0, 0);               // 重置模式3/4循迹PID
                    find_err = 0.0f;            // 清除误差
                    step = 16;                   // 切换到阶段4（D→A左圆弧反向循迹）
                }
                break;	
						
						case 16:  // 阶段4:D→A左圆弧反向循迹
                LED1_Turn();                     // 翻转LED，提示到达D点
                buzzer_turn();                   // 蜂鸣器提示
                while (Get_Infrared_State() != 0)  // 有黑线时持续循迹
                {
                    while(MPU6050_DMP_Get_Data(&Pitch, &Roll, &Yaw)!=0) { ack=999; }  // 等待数据
                    ack = 1;                     // 数据就绪
                    OLED_ShowSignedNum(1, 1, Yaw, 5);          // 显示航向角
                    find_err = Track_err();                    // 读取黑线偏差
					pid_out = PID_out_group2(find_err, 0);            // 循迹PID，使用模式3/4参数组
                    Final_Speed(pid_out, 22);                  // 设置电机速度，基础速度22
                }
				LED1_Turn();                     // 翻转LED，提示到达D点
                buzzer_turn();
							if (Get_Infrared_State() == 0)
							{
								Set_Speed(0, 0);
								delay_ms(50);
								PID_out_group2(0, 0);
								find_err = 0.0f;
							}
							break;
					}				
				}

            default:
                // 未启动时，小车停止
                Set_Speed(0, 0);
                break;
        }
    }
}