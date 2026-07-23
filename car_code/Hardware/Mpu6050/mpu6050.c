/************************* 头文件包含 *************************/
#include "MPU6050.h"  // MPU6050驱动头文件，包含寄存器地址和IIC函数声明


/************************* 基础IIC读写函数 *************************/
// 功能：MPU6050 IIC写操作
// 参数：addr=器件地址(0x68)，reg=起始寄存器地址，len=写入字节数，buf=写入数据缓冲区
// 返回值：0=成功，-1=失败(代码中未实现失败判断)
u8 mpu6050_write(u8 addr, u8 reg, u8 len, u8* buf)
{ 
	unsigned char i;
	addr = addr << 1;  // IIC地址左移1位，最低位为0表示写操作
	MPU6050_IIC_Start();  // 产生IIC起始信号
	MPU6050_IIC_Send_Byte(addr);  // 发送器件地址+写标志
	MPU6050_IIC_Send_Byte(reg);  // 发送要写入的寄存器地址

	for(i=0; i<len; i++)            
		MPU6050_IIC_Send_Byte(*buf++);  // 逐字节发送数据
	MPU6050_IIC_Stop();  // 产生IIC停止信号

	return 0;
}

// 功能：MPU6050 IIC读操作
// 参数：addr=器件地址(0x68)，reg=起始寄存器地址，len=读取字节数，buf=读取数据缓冲区
// 返回值：0=成功，-1=失败(代码中未实现失败判断)
u8 mpu6050_read(u8 addr, u8 reg, u8 len, u8 *buf)
{
	unsigned char i;
	addr = addr << 1;  // IIC地址左移1位
	MPU6050_IIC_Start();  // 产生IIC起始信号           
	MPU6050_IIC_Send_Byte(addr);  // 发送器件地址+写标志            
	MPU6050_IIC_Send_Byte(reg);  // 发送要读取的寄存器地址

	MPU6050_IIC_Start();  // 重复起始信号，切换为读模式
	MPU6050_IIC_Send_Byte(addr+1);  // 发送器件地址+读标志(最低位为1)
	for(i=0; i<len-1; i++)  
		*buf++ = MPU6050_IIC_Read_Byte(0);  // 读取前n-1个字节，发送应答信号
	*buf = MPU6050_IIC_Read_Byte(1);  // 读取最后1个字节，发送非应答信号
	MPU6050_IIC_Stop();  // 产生IIC停止信号

	return 0;
}


/************************* 单字节寄存器读写封装 *************************/
// 功能：向MPU6050指定寄存器写入1个字节
void mpu6050_write_reg(u8 reg, u8 dat)
{
	mpu6050_write(MPU_ADDR, reg, 1, &dat);
}

// 功能：从MPU6050指定寄存器读取1个字节
u8 mpu6050_read_reg(u8 reg)
{
	u8 dat;
	mpu6050_read(MPU_ADDR, reg, 1, &dat);
	return dat;
}


/************************* 传感器参数配置函数 *************************/
// 功能：设置陀螺仪满量程范围
// 参数：fsr=0(±250dps),1(±500dps),2(±1000dps),3(±2000dps)
u8 MPU_Set_Gyro_Fsr(u8 fsr)
{
	mpu6050_write_reg(GYRO_CONFIG, fsr<<3);  // 写入陀螺仪配置寄存器(第3-4位)
	return 0;
}

// 功能：设置加速度计满量程范围
// 参数：fsr=0(±2g),1(±4g),2(±8g),3(±16g)
u8 MPU_Set_Accel_Fsr(u8 fsr)
{
	mpu6050_write_reg(ACCEL_CONFIG, fsr<<3);  // 写入加速度计配置寄存器(第3-4位)
	return 0;
}

// 功能：设置数字低通滤波器(LPF)截止频率
// 参数：lpf=截止频率(Hz)
u8 MPU_Set_LPF(u16 lpf)
{
	u8 data=0;
	if(lpf>=188) data=1;
	else if(lpf>=98) data=2;
	else if(lpf>=42) data=3;
	else if(lpf>=20) data=4;
	else if(lpf>=10) data=5;
	else data=6; 
	mpu6050_write_reg(MPU_CFG_REG, data);  // 写入配置寄存器(第0-2位)
	return 0;
}

// 功能：设置采样率(默认时钟1kHz)
// 参数：rate=采样率(4~1000Hz)
u8 MPU_Set_Rate(u16 rate)
{
	u8 data;
	if(rate>1000) rate=1000;
	if(rate<4) rate=4;
	data = 1000/rate - 1;  // 采样率分频器公式
	mpu6050_write_reg(MPU_SAMPLE_RATE_REG, data);  // 写入采样率分频寄存器
	return MPU_Set_LPF(rate/2);  // 自动设置LPF为采样率的一半
}


// 以下是被注释掉的 MPU6050 初始化代码，原本可能用于配置外部中断和引脚重映射，现逐行添加注释
void MPU6050_Init(void)
{ 
//	GPIO_InitTypeDef  GPIO_InitStructure;              // 定义GPIO初始化结构体变量
//	EXTI_InitTypeDef  EXIT_InitStructure;              // 定义外部中断初始化结构体变量（变量名拼写有误，应为EXTI_InitStructure）
//	NVIC_InitTypeDef NVIC_InitStructure;               // 定义NVIC中断优先级配置结构体变量

//	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO,ENABLE);// 使能AFIO（复用功能IO）时钟，用于引脚重映射和外部中断配置
//	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);// 使能GPIOA端口时钟，为PA15引脚配置做准备
//	GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable,ENABLE);// 禁用JTAG调试接口，将PA15释放为普通GPIO（否则PA15默认被JTAG占用）

//	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;         // 选择PA15引脚
//	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;      // 设置引脚模式为上拉输入（用于检测外部中断信号）
//	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;  // 引脚输出速度设为50MHz（输入模式下该参数可忽略）
//	GPIO_Init(GPIOA, &GPIO_InitStructure);              // 按照上述配置初始化PA15引脚

//	GPIO_EXTILineConfig(GPIO_PortSourceGPIOA,GPIO_PinSource15);  // 将PA15映射到外部中断线15（EXTI15）

//	EXIT_InitStructure.EXTI_Line = EXTI_Line15;        // 选择中断线15
//	EXIT_InitStructure.EXTI_LineCmd = ENABLE;          // 使能该中断线
//	EXIT_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt; // 设置为中断模式（而非事件模式）
//	EXIT_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising_Falling; // 触发方式为上升沿和下降沿均触发

//	EXTI_Init(&EXIT_InitStructure);                    // 初始化EXTI15中断配置

//	NVIC_InitStructure.NVIC_IRQChannel = EXTI15_10_IRQn; // 选择EXTI15_10中断通道（EXTI15到EXTI10共用一个中断向量）
//	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;      // 使能该中断通道
//	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0; // 设置抢占优先级为0（最高）
//	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;       // 设置响应优先级为0
//	NVIC_Init(&NVIC_InitStructure);                    // 应用中断优先级配置

//	MPU_AD0_CTRL=0;     // 设置MPU6050的AD0引脚电平为低（地址选择位，决定I2C从机地址为0x68）
//	PAout(15);          // 读取PA15引脚输出状态（实际该函数通常用于输出，此处可能为冗余操作）
//	PAin(15);           // 读取PA15引脚输入电平
//	GPIO_ResetBits(GPIOA, GPIO_Pin_15);  // 将PA15拉低（清除引脚）
//	GPIO_SetBits(GPIOA, GPIO_Pin_15);    // 将PA15拉高（置位引脚）

//	// 以下重复定义结构体变量，并开始配置PB3引脚的中断
//	GPIO_InitTypeDef  GPIO_InitStructure;              // 重新定义GPIO初始化结构体（实际可以复用上面的变量）
//	EXTI_InitTypeDef  EXIT_InitStructure;              // 重新定义外部中断初始化结构体
//	NVIC_InitTypeDef NVIC_InitStructure;               // 重新定义NVIC结构体

//	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);// 使能GPIOB时钟，为PB3引脚配置做准备

//	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;         // 选择PB3引脚
//	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD;     // 设置引脚模式为下拉输入（与PA15的上拉输入不同）
//	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz; // 引脚速度50MHz
//	GPIO_Init(GPIOB, &GPIO_InitStructure);             // 初始化PB3引脚

//	GPIO_EXTILineConfig(GPIO_PortSourceGPIOB,GPIO_PinSource3);  // 将PB3映射到外部中断线3（EXTI3）

//	EXIT_InitStructure.EXTI_Line = EXTI_Line3;        // 选择中断线3
//	EXIT_InitStructure.EXTI_LineCmd = ENABLE;         // 使能该中断线
//	EXIT_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt; // 中断模式
//	EXIT_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising_Falling; // 双边沿触发

//	EXTI_Init(&EXIT_InitStructure);                   // 初始化EXTI3中断

//	NVIC_InitStructure.NVIC_IRQChannel = EXTI3_IRQn;   // 选择EXTI3中断通道
//	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;     // 使能中断
//	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0; // 抢占优先级0
//	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;       // 响应优先级0
//	NVIC_Init(&NVIC_InitStructure);                   // 应用中断配置	
	
	u8 res; 
	MPU6050_IIC_IO_Init();  // 初始化软件IIC的GPIO引脚(PB6=SCL, PB7=SDA)
	mpu6050_write_reg(PWR_MGMT_1, 0X80);  // 发送复位命令，重启MPU6050
	delay_ms(100);  // 等待复位完成
	mpu6050_write_reg(PWR_MGMT_1, 0X00);  // 唤醒MPU6050，退出睡眠模式

	// 配置传感器参数
	MPU_Set_Gyro_Fsr(3);  // 陀螺仪量程：±2000dps(适合快速转动)
	MPU_Set_Accel_Fsr(0);  // 加速度计量程：±2g(足够小车使用)
	MPU_Set_Rate(200);  // 初始采样率：200Hz

	// 关闭不需要的功能
	mpu6050_write_reg(MPU_INT_EN_REG, 0X00);  // 关闭所有中断
	mpu6050_write_reg(MPU_USER_CTRL_REG, 0X00);  // 关闭IIC主模式
	mpu6050_write_reg(MPU_FIFO_EN_REG, 0X00);  // 关闭FIFO缓存
	mpu6050_write_reg(MPU_INTBP_CFG_REG, 0X80);  // INT引脚低电平有效

	// 读取器件ID，验证MPU6050是否连接正常
	res = mpu6050_read_reg(MPU_DEVICE_ID_REG); 
	if(res == MPU_ADDR)  // 器件ID正确(应为0x68)
	{
		mpu6050_write_reg(PWR_MGMT_1, 0X01);  // 设置时钟源为PLL X轴(更稳定)
		mpu6050_write_reg(PWR_MGMT_2, 0X00);  // 开启加速度计和陀螺仪所有轴
		MPU_Set_Rate(100);  // 最终采样率：100Hz(与DMP解算匹配)
 	}
}
 

/************************* 原始数据读取函数 *************************/
// 功能：读取温度传感器原始值
// 返回值：温度值×100(例如3653表示36.53℃)
short MPU_Get_Temperature(void)
{
    u8 buf[2]; 
    short raw;
	float temp;
	mpu6050_read(MPU_ADDR, TEMP_OUT_H, 2, buf);  // 读取温度寄存器(高8位+低8位)
    raw = ((u16)buf[0]<<8) | buf[1];  // 合并为16位有符号整数
    temp = 36.53 + ((double)raw)/340;  // 温度转换公式
    return temp*100;
}

// 功能：读取陀螺仪原始数据
// 参数：gx,gy,gz=输出x/y/z轴角速度原始值
// 返回值：0=成功，非0=失败
u8 MPU_Get_Gyroscope(short *gx, short *gy, short *gz)
{
    u8 buf[6], res;  
	res = mpu6050_read(MPU_ADDR, GYRO_XOUT_H, 6, buf);  // 连续读取6个寄存器
	if(res == 0)
	{
		*gx = ((u16)buf[0]<<8) | buf[1];  // X轴
		*gy = ((u16)buf[2]<<8) | buf[3];  // Y轴
		*gz = ((u16)buf[4]<<8) | buf[5];  // Z轴
	} 	
    return res;
}

// 功能：读取加速度计原始数据
// 参数：ax,ay,az=输出x/y/z轴加速度原始值
// 返回值：0=成功，非0=失败
u8 MPU_Get_Accelerometer(short *ax, short *ay, short *az)
{
    u8 buf[6], res;  
	res = mpu6050_read(MPU_ADDR, ACCEL_XOUT_H, 6, buf);  // 连续读取6个寄存器
	if(res == 0)
	{
		*ax = ((u16)buf[0]<<8) | buf[1];  // X轴
		*ay = ((u16)buf[2]<<8) | buf[3];  // Y轴
		*az = ((u16)buf[4]<<8) | buf[5];  // Z轴
	} 	
    return res;
}