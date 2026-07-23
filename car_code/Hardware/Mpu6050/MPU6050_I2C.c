#include "MPU6050_I2C.h"               // 包含MPU6050的I2C驱动头文件，内有引脚宏定义和函数声明

/**
 * @brief  初始化MPU6050 IIC通信的GPIO引脚
 *         将SCL和SDA设置为推挽输出，并默认输出高电平（总线空闲状态）
 */
void MPU6050_IIC_IO_Init(void)
{
  // 调用自定义GPIO初始化函数，将SCL和SDA引脚配置为推挽输出，不带上拉，速度50MHz
  My_GPIO_Init(MPU6050_IIC_GPIO, MPU6050_IIC_SCL_Pin|MPU6050_IIC_SDA_Pin, GPIO_TW_OUT, GPIO_P_NO, GPIO_50MHz);
  
  MPU6050_IIC_SCL = 1;   // 将SCL置为高电平，确保总线处于空闲状态
  MPU6050_IIC_SDA = 1;   // 将SDA置为高电平，释放数据线
}

/**
 * @brief  将SDA引脚切换为输出模式（用于发送数据或控制信号）
 */
void MPU6050_IIC_SDA_IO_OUT(void)
{
  // 将SDA引脚配置为推挽输出模式，其余配置不变
  My_GPIO_Init(MPU6050_IIC_GPIO, MPU6050_IIC_SDA_Pin, GPIO_TW_OUT, GPIO_P_NO, GPIO_50MHz);
}

/**
 * @brief  将SDA引脚切换为输入模式（用于接收数据或检查应答），并使能内部上拉
 */
void MPU6050_IIC_SDA_IO_IN(void)
{
  // 将SDA引脚配置为浮空输入并开启上拉，以便读取总线状态
  My_GPIO_Init(MPU6050_IIC_GPIO, MPU6050_IIC_SDA_Pin, GPIO_FK_IN, GPIO_P_UP, GPIO_50MHz);
}

/**
 * @brief  发送IIC起始信号
 *         在SCL高电平期间，SDA产生由高到低的跳变
 */
void MPU6050_IIC_Start(void)
{
    MPU6050_IIC_SDA_IO_OUT();   // 先确保SDA为输出模式
    MPU6050_IIC_SDA = 1;        // SDA输出高
    MPU6050_IIC_SCL = 1;        // SCL输出高
    MPU6050_IIC_delay_4us();    // 延时4us，满足IIC时序要求
    MPU6050_IIC_SDA = 0;        // SDA输出低，产生下降沿
    MPU6050_IIC_delay_4us();    // 保持低电平一段时间
    MPU6050_IIC_SCL = 0;        // 拉低SCL，为后续数据传输做准备
}

/**
 * @brief  发送IIC停止信号
 *         在SCL高电平期间，SDA产生由低到高的跳变
 */
void MPU6050_IIC_Stop(void)
{
    MPU6050_IIC_SDA_IO_OUT();   // SDA设为输出模式
    MPU6050_IIC_SCL = 0;        // 先将SCL拉低
    MPU6050_IIC_SDA = 0;        // SDA输出低
    MPU6050_IIC_delay_4us();    // 延时
    MPU6050_IIC_SCL = 1;        // SCL拉高，此时SDA仍为低
    MPU6050_IIC_delay_4us();    // 延时
    MPU6050_IIC_SDA = 1;        // SDA拉高，产生上升沿，停止信号完成
    MPU6050_IIC_delay_4us();    // 延时，等待总线恢复
}

/**
 * @brief  读取从机发送的应答位（ACK）
 *         返回0表示收到应答，返回1表示未收到应答（超时或NACK）
 * @note   函数会在SCL的第9个时钟周期检查SDA是否被拉低
 */
u8 MPU6050_IIC_Read_Ack(void)
{
    u8 ucErrTime = 0;                     // 超时计数器，用于检测从机无应答的情况
    MPU6050_IIC_SDA_IO_IN();              // 将SDA切换为输入模式，准备读取
    MPU6050_IIC_SDA = 1;                  // 释放总线（输入模式下置1实际上是使能内部上拉，保证读到高电平）
    MPU6050_IIC_delay_4us();
    MPU6050_IIC_SCL = 1;                  // SCL拉高，产生第9个时钟脉冲，此时从机应拉低SDA表示应答
    MPU6050_IIC_delay_4us();
    while(MPU6050_IIC_SDA_IN)             // 循环检测SDA是否为高电平（高电平表示无应答）
    {
        ucErrTime++;                      // 超时计数累加
        if(ucErrTime > 250)               // 如果等待超过一定次数（约1ms）
        {
            MPU6050_IIC_Stop();           // 发送停止信号，释放总线
            return 1;                     // 返回1，表示接收应答失败
        }
    }
    MPU6050_IIC_SCL = 0;                  // SCL拉低，结束应答检测
    return 0;                             // 返回0，表示成功收到应答
}

/**
 * @brief  主机发送应答位给从机
 * @param  ack: 要发送的应答信号，0表示ACK（继续接收），1表示NACK（停止接收）
 */
void MPU6050_IIC_Send_Ack(u8 ack)
{
    MPU6050_IIC_SDA_IO_OUT();            // SDA设为输出模式
    MPU6050_IIC_SCL = 0;                 // SCL先拉低，准备切换SDA电平
    MPU6050_IIC_SDA = ack;               // 根据参数设置SDA电平（0=ACK，1=NACK）
    MPU6050_IIC_delay_4us();
    MPU6050_IIC_SCL = 1;                 // SCL拉高，产生时钟脉冲，通知从机读取应答位
    MPU6050_IIC_delay_4us();
    MPU6050_IIC_SCL = 0;                 // SCL拉低，完成一个时钟周期
}

/**
 * @brief  发送一个字节数据，并接收从机应答
 * @param  txd: 要发送的字节
 * @note   数据从高位到低位依次发送
 */
void MPU6050_IIC_Send_Byte(u8 txd)
{
    u8 t;                               // 循环变量
    MPU6050_IIC_SDA_IO_OUT();           // SDA设为输出模式
    MPU6050_IIC_SCL = 0;                // SCL拉低，准备发送数据（IIC规定数据在SCL低电平时变化）
    for(t = 0; t < 8; t++)              // 发送8位数据
    {
        if((txd & 0x80) >> 7)           // 判断当前要发送的最高位是否为1
            MPU6050_IIC_SDA = 1;        // 为1，SDA输出高
        else
            MPU6050_IIC_SDA = 0;        // 为0，SDA输出低
        txd <<= 1;                      // 数据左移一位，下一次发送次高位
        MPU6050_IIC_delay_4us();        // 数据建立延时
        MPU6050_IIC_SCL = 1;            // SCL拉高，从机在上升沿采集数据
        MPU6050_IIC_delay_4us();        // 保持高电平时间
        MPU6050_IIC_SCL = 0;            // SCL拉低，准备发送下一位
        MPU6050_IIC_delay_4us();
    }
    MPU6050_IIC_Read_Ack();             // 发送完8位后，读取从机应答
}

/**
 * @brief  从从机读取一个字节数据
 * @param  ack: 读取完成后是否发送应答
 *             ack=1 发送ACK（表示希望继续读取）
 *             ack=0 发送NACK（表示读取结束）
 * @return 读到的字节数据
 */
u8 MPU6050_IIC_Read_Byte(u8 ack)
{
    unsigned char i, receive = 0;       // i为循环变量，receive用于暂存读取结果
    MPU6050_IIC_SDA_IO_IN();            // SDA切换为输入模式
    for(i = 0; i < 8; i++)              // 循环8次，读取一个字节
    {
        MPU6050_IIC_SCL = 0;            // SCL拉低，确保数据稳定
        MPU6050_IIC_delay_4us();        // 延时
        MPU6050_IIC_SCL = 1;            // SCL拉高，产生上升沿，从机更新数据到SDA
        receive <<= 1;                  // 将已接收的数据左移一位，准备接纳新位
        if(MPU6050_IIC_SDA_IN)          // 如果SDA为高电平
            receive++;                  // 则接收到的位为1（自加实现最低位置1）
        MPU6050_IIC_delay_4us();        // 延时等待数据稳定
    }
    MPU6050_IIC_SCL = 0;                // 读完8位后，拉低SCL
    MPU6050_IIC_delay_4us();
    MPU6050_IIC_Send_Ack(ack);          // 发送应答（ACK或NACK）
    return receive;                     // 返回读取到的字节
}