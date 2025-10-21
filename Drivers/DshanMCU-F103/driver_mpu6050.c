// SPDX-License-Identifier: GPL-3.0-only
/*
 * Copyright (c) 2008-2023 100askTeam : Dongshan WEI <weidongshan@qq.com> 
 * Discourse:  https://forums.100ask.net
 */
 
/*  Copyright (C) 2008-2023 深圳百问网科技有限公司
 *  All rights reserved
 *
 * 免责声明: 百问网编写的文档, 仅供学员学习使用, 可以转发或引用(请保留作者信息),禁止用于商业用途！
 * 免责声明: 百问网编写的程序, 可以用于商业用途, 但百问网不承担任何后果！
 * 
 * 本程序遵循GPL V3协议, 请遵循协议
 * 百问网学习平台   : https://www.100ask.net
 * 百问网交流社区   : https://forums.100ask.net
 * 百问网官方B站    : https://space.bilibili.com/275908810
 * 本程序所用开发板 : DShanMCU-F103
 * 百问网官方淘宝   : https://100ask.taobao.com
 * 联系我们(E-mail): weidongshan@qq.com
 *
 *          版权所有，盗版必究。
 *  
 * 修改历史     版本号           作者        修改内容
 *-----------------------------------------------------
 * 2023.08.04      v01         百问科技      创建文件
 *-----------------------------------------------------
 */

// 包含必要的头文件
#include "stm32f1xx_hal.h"
#include "driver_mpu6050.h"
#include "driver_lcd.h"
#include "driver_timer.h"
#include <math.h>
#include "FreeRTOS.h"                   // ARM.FreeRTOS::RTOS:Core
#include "task.h"                       // ARM.FreeRTOS::RTOS:Core
#include "event_groups.h"               // ARM.FreeRTOS::RTOS:Event Groups

// 定义MPU6050队列句柄
static QueueHandle_t g_xQueueMPU6050; /* MPU6050队列 */

//****************************************
// 定义MPU6050内部寄存器地址
//****************************************
#define	MPU6050_SMPLRT_DIV		0x19  // 陀螺仪采样率，典型值：0x07(125Hz)
#define	MPU6050_CONFIG			0x1A  // 低通滤波频率，典型值：0x06(5Hz)
#define	MPU6050_GYRO_CONFIG		0x1B  // 陀螺仪自检及测量范围，典型值：0x18(不自检，2000deg/s)
#define	MPU6050_ACCEL_CONFIG	0x1C  // 加速计自检、测量范围及高通滤波频率，典型值：0x01(不自检，2G，5Hz)

#define	MPU6050_ACCEL_XOUT_H	0x3B  // 加速度计X轴数据高字节
#define	MPU6050_ACCEL_XOUT_L	0x3C  // 加速度计X轴数据低字节
#define	MPU6050_ACCEL_YOUT_H	0x3D  // 加速度计Y轴数据高字节
#define	MPU6050_ACCEL_YOUT_L	0x3E  // 加速度计Y轴数据低字节
#define	MPU6050_ACCEL_ZOUT_H	0x3F  // 加速度计Z轴数据高字节
#define	MPU6050_ACCEL_ZOUT_L	0x40  // 加速度计Z轴数据低字节
#define	MPU6050_TEMP_OUT_H		0x41  // 温度数据高字节
#define	MPU6050_TEMP_OUT_L		0x42  // 温度数据低字节
#define	MPU6050_GYRO_XOUT_H		0x43  // 陀螺仪X轴数据高字节
#define	MPU6050_GYRO_XOUT_L		0x44  // 陀螺仪X轴数据低字节
#define	MPU6050_GYRO_YOUT_H		0x45  // 陀螺仪Y轴数据高字节
#define	MPU6050_GYRO_YOUT_L		0x46  // 陀螺仪Y轴数据低字节
#define	MPU6050_GYRO_ZOUT_H		0x47  // 陀螺仪Z轴数据高字节
#define	MPU6050_GYRO_ZOUT_L		0x48  // 陀螺仪Z轴数据低字节
#define MPU6050_MOT_THR         0x1f  // 运动检测阈值寄存器
#define MPU6050_MOT_DUR         0x20  // 运动检测持续时间寄存器

#define	MPU6050_INT_PIN_CFG     0x37  // 中断引脚配置寄存器
#define	MPU6050_INT_ENABLE      0x38  // 中断使能寄存器

#define	MPU6050_PWR_MGMT_1		0x6B  // 电源管理寄存器1，典型值：0x00(正常启用)
#define	MPU6050_PWR_MGMT_2		0x6C  // 电源管理寄存器2
#define	MPU6050_WHO_AM_I		0x75  // 设备ID寄存器(默认数值0x68，只读)

// I2C通信参数定义
#define MPU6050_I2C_ADDR     0xD0     // MPU6050的I2C设备地址
#define MPU6050_TIMEOUT     500       // I2C通信超时时间(ms)

/* 传感器数据修正值（消除芯片固定误差，根据硬件进行调整） */
#define MPU6050_X_ACCEL_OFFSET	(-64)    // X轴加速度偏移量
#define MPU6050_Y_ACCEL_OFFSET 	(-30)    // Y轴加速度偏移量
#define MPU6050_Z_ACCEL_OFFSET 	(14400)  // Z轴加速度偏移量
#define MPU6050_X_GYRO_OFFSET 	(40)     // X轴陀螺仪偏移量
#define MPU6050_Y_GYRO_OFFSET 	(-7)     // Y轴陀螺仪偏移量
#define MPU6050_Z_GYRO_OFFSET 	(-14)    // Z轴陀螺仪偏移量

// 全局变量声明
static QueueHandle_t g_xQueueMPU6050;     /* MPU6050队列句柄 */
static EventGroupHandle_t g_xEventMPU6050; /* MPU6050事件组句柄 */

// 外部I2C句柄声明
extern I2C_HandleTypeDef hi2c1;
static I2C_HandleTypeDef *g_pHI2C_MPU6050 = &hi2c1;  /* MPU6050使用的I2C句柄指针 */


/**********************************************************************
 * 函数名称： GetQueueMPU6050
 * 功能描述： 返回MPU6050驱动程序里的队列句柄
 * 输入参数： 无
 * 输出参数： 无
 * 返 回 值： 队列句柄
 * 修改日期：      版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/09/05	     V1.0	  韦东山	      创建
 ***********************************************************************/
QueueHandle_t GetQueueMPU6050(void)
{
	return g_xQueueMPU6050;  // 返回MPU6050队列句柄
}

/**********************************************************************
 * 函数名称： MPU6050_WriteRegister
 * 功能描述： 写MPU6050寄存器
 * 输入参数： reg-寄存器地址, data-要写入的数据
 * 输出参数： 无
 * 返 回 值： 0 - 成功, 其他值 - 失败
 * 修改日期        版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/03	     V1.0	  韦东山	      创建
 ***********************************************************************/
static int MPU6050_WriteRegister(uint8_t reg, uint8_t data)
{
    uint8_t tmpbuf[2];  // 临时缓冲区，用于存储寄存器地址和数据

    // 填充缓冲区：第一个字节为寄存器地址，第二个字节为要写入的数据
    tmpbuf[0] = reg;
    tmpbuf[1] = data;
    
    // 通过I2C发送数据到MPU6050
    return HAL_I2C_Master_Transmit(g_pHI2C_MPU6050, MPU6050_I2C_ADDR, tmpbuf, 2, MPU6050_TIMEOUT);
}

/**********************************************************************
 * 函数名称： MPU6050_ReadRegister
 * 功能描述： 读MPU6050寄存器
 * 输入参数： reg-寄存器地址
 * 输出参数： pdata-用来保存读出的数据
 * 返 回 值： 0 - 成功, 其他值 - 失败
 * 修改日期        版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/03	     V1.0	  韦东山	      创建
 ***********************************************************************/
int MPU6050_ReadRegister(uint8_t reg, uint8_t *pdata)
{
    // 通过I2C从MPU6050读取指定寄存器的数据
	return HAL_I2C_Mem_Read(g_pHI2C_MPU6050, MPU6050_I2C_ADDR, reg, 1, pdata, 1, MPU6050_TIMEOUT);
}

/**********************************************************************
 * 函数名称： MPU6050_Init
 * 功能描述： MPU6050初始化函数,
 * 输入参数： 无
 * 输出参数： 无
 * 返 回 值： 0 - 成功, 其他值 - 失败
 * 修改日期        版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/03	     V1.0	  韦东山	      创建
 ***********************************************************************/
int MPU6050_Init(void)
{
#if 0	
    // 初始化方法1（注释掉的旧方法）
	MPU6050_WriteRegister(MPU6050_PWR_MGMT_1, 0x00);	//解除休眠状态
	MPU6050_WriteRegister(MPU6050_PWR_MGMT_2, 0x00);
	MPU6050_WriteRegister(MPU6050_SMPLRT_DIV, 0x09);
	MPU6050_WriteRegister(MPU6050_CONFIG, 0x06);
	MPU6050_WriteRegister(MPU6050_GYRO_CONFIG, 0x18);
	MPU6050_WriteRegister(MPU6050_ACCEL_CONFIG, 0x18);

	/* 参考: https://blog.csdn.net/sjf8888/article/details/97912391 */	
	/* 配置中断引脚 */
	MPU6050_WriteRegister(MPU6050_INT_PIN_CFG, 0);
	
	/* 使能中断 */
	MPU6050_WriteRegister(MPU6050_INT_ENABLE, 0xff);
#else
    // 初始化方法2（当前使用的方法）
    MPU6050_WriteRegister(MPU6050_PWR_MGMT_1, 0x80);        // 复位设备
    mdelay(100);                                             // 延时等待复位完成
    MPU6050_WriteRegister(MPU6050_PWR_MGMT_1, 0x00);        // 解除休眠状态
    MPU6050_WriteRegister(MPU6050_GYRO_CONFIG, 0x0);        // 配置陀螺仪
    MPU6050_WriteRegister(MPU6050_ACCEL_CONFIG, 0x18);      // 配置加速度计
        
    MPU6050_WriteRegister(MPU6050_SMPLRT_DIV, 0x09);        // 设置采样率分频器
    MPU6050_WriteRegister(MPU6050_CONFIG, 0x06);            // 配置数字低通滤波器

    // 运动检测相关配置
    MPU6050_WriteRegister(MPU6050_MOT_THR, 3);              // 设置加速度阈值为74mg
    MPU6050_WriteRegister(MPU6050_MOT_DUR, 20);             // 设置加速度检测时间20ms
    MPU6050_WriteRegister(MPU6050_CONFIG,0x04);             // 配置外部引脚采样和DLPF数字低通滤波器
    MPU6050_WriteRegister(MPU6050_ACCEL_CONFIG,4);          // 加速度传感器量程和高通滤波器配置
        
    /* 参考: https://blog.csdn.net/sjf8888/article/details/97912391 */        
    /* 配置中断引脚 */
    MPU6050_WriteRegister(MPU6050_INT_PIN_CFG, 0x10);
        
    /* 使能中断 */
    MPU6050_WriteRegister(MPU6050_INT_ENABLE, 0x40);        // 使能运动检测中断
#endif	

    // 创建MPU6050数据队列和事件组
    g_xQueueMPU6050 = xQueueCreate(MPU6050_QUEUE_LEN, sizeof(struct mpu6050_data));
    g_xEventMPU6050 = xEventGroupCreate();
	
    return 0;  // 初始化成功
}

/**********************************************************************
 * 函数名称： MPU6050_GetID
 * 功能描述： 读取MPU6050 ID
 * 输入参数： 无
 * 输出参数： 无
 * 返 回 值： -1 - 失败, 其他值 - ID
 * 修改日期        版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/03	     V1.0	  韦东山	      创建
 ***********************************************************************/
int MPU6050_GetID(void)
{
    uint8_t id;  // 存储读取的设备ID
    
    // 读取WHO_AM_I寄存器获取设备ID
    if(0 == MPU6050_ReadRegister(MPU6050_WHO_AM_I, &id))
        return id;    // 读取成功，返回ID
    else
        return -1;    // 读取失败，返回-1
}

/**********************************************************************
 * 函数名称： MPU6050_ReadData
 * 功能描述： 读取MPU6050数据
 * 输入参数： 无
 * 输出参数： pAccX/pAccY/pAccZ         - 用来保存X/Y/Z轴的加速度
 *            pGyroX/pGyroY/pGyroZ - 用来保存X/Y/Z轴的角速度
 * 返 回 值： 0 - 成功, 其他值 - 失败
 * 修改日期        版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/03	     V1.0	  韦东山	      创建
 ***********************************************************************/
int MPU6050_ReadData(int16_t *pAccX, int16_t *pAccY, int16_t *pAccZ, 
                     int16_t *pGyroX, int16_t *pGyroY, int16_t *pGyroZ)
{
    uint8_t datal, datah;  // 存储读取到的数据低字节和高字节
    int err = 0;           // 错误标志，初始化为0（无错误）
	
    // 读取X轴加速度数据（如果指针非空）
    if(pAccX)
    {
        err |= MPU6050_ReadRegister(MPU6050_ACCEL_XOUT_H, &datah);  // 读取高字节
        err |= MPU6050_ReadRegister(MPU6050_ACCEL_XOUT_L, &datal);  // 读取低字节
        *pAccX = (datah << 8) | datal;  // 组合成16位数据
    }

    // 读取Y轴加速度数据（如果指针非空）
    if(pAccY)
    {
        err |= MPU6050_ReadRegister(MPU6050_ACCEL_YOUT_H, &datah);
        err |= MPU6050_ReadRegister(MPU6050_ACCEL_YOUT_L, &datal);
        *pAccY = (datah << 8) | datal;
    }
    
    // 读取Z轴加速度数据（如果指针非空）
    if(pAccZ)
    {
        err |= MPU6050_ReadRegister(MPU6050_ACCEL_ZOUT_H, &datah);
        err |= MPU6050_ReadRegister(MPU6050_ACCEL_ZOUT_L, &datal);
        *pAccZ = (datah << 8) | datal;
    }

    // 读取X轴陀螺仪数据（如果指针非空）
    if(pGyroX)
    {
        err |= MPU6050_ReadRegister(MPU6050_GYRO_XOUT_H, &datah);
        err |= MPU6050_ReadRegister(MPU6050_GYRO_XOUT_L, &datal);
        *pGyroX = (datah << 8) | datal;
    }
    
    // 读取Y轴陀螺仪数据（如果指针非空）
    if(pGyroY)
    {
        err |= MPU6050_ReadRegister(MPU6050_GYRO_YOUT_H, &datah);
        err |= MPU6050_ReadRegister(MPU6050_GYRO_YOUT_L, &datal);
        *pGyroY = (datah << 8) | datal;
    }
    
    // 读取Z轴陀螺仪数据（如果指针非空）
    if(pGyroZ)
    {
        err |= MPU6050_ReadRegister(MPU6050_GYRO_ZOUT_H, &datah);
        err |= MPU6050_ReadRegister(MPU6050_GYRO_ZOUT_L, &datal);
        *pGyroZ = (datah << 8) | datal;
    }

    return err;  // 返回错误标志（0表示成功，非0表示有错误发生）
}

/**********************************************************************
 * 函数名称： MPU6050_ParseData
 * 功能描述： 解析MPU6050数据
 * 输入参数： AccX/AccY/AccZ/GyroX/GyroY/GyroZ
 *            X/Y/Z轴的加速度,X/Y/Z轴的角速度
 * 输出参数： result - 用来保存计算出的结果,目前仅支持X方向的角度
 * 返 回 值： 无
 * 修改日期        版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/09/05	     V1.0	  韦东山	      创建
 ***********************************************************************/
void MPU6050_ParseData(int16_t AccX, int16_t AccY, int16_t AccZ, 
                       int16_t GyroX, int16_t GyroY, int16_t GyroZ, 
                       struct mpu6050_data *result)
{
    // 如果结果指针有效，计算X轴角度
    if (result)
    {
        // 计算X轴角度：使用acos函数计算反余弦，然后转换为角度值
        // 16384.0是加速度计的灵敏度系数（对于±2g量程）
        // 57.29577是弧度到角度的转换系数（180/π）
        result->angle_x = (int32_t)(acos((double)((double)(AccX + MPU6050_X_ACCEL_OFFSET) / 16384.0)) * 57.29577);
    }
}

/**********************************************************************
 * 函数名称： MPU6050_Test
 * 功能描述： MPU6050测试程序
 * 输入参数： 无
 * 输出参数： 无
 *            无
 * 返 回 值： 0 - 成功, 其他值 - 失败
 * 修改日期        版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/08/03	     V1.0	  韦东山	      创建
 ***********************************************************************/
void MPU6050_Test(void)
{
    int id;  // 设备ID
    int16_t AccX, AccY, AccZ, GyroX, GyroY, GyroZ;  // 传感器数据变量
    int len;  // 字符串长度
    struct mpu6050_data result;  // 解析结果

    // 初始化MPU6050
    MPU6050_Init();
    
    // 获取设备ID并在LCD上显示
    id = MPU6050_GetID();
    LCD_PrintString(0, 0, "MPU6050 ID:");
    LCD_PrintHex(0, 2, id, 1);

    mdelay(1000);  // 延时1秒
    LCD_Clear();   // 清屏

    // 主测试循环
    while (1)
    {    
        // 读取传感器数据
        MPU6050_ReadData(&AccX, &AccY, &AccZ, &GyroX, &GyroY, &GyroZ);
        // 解析数据
        MPU6050_ParseData(AccX, AccY, AccZ, GyroX, GyroY, GyroZ, &result);
            
        // 在LCD上显示X轴数据
        LCD_PrintString(0, 0, "X: ");
        LCD_PrintSignedVal(3, 0,  acos((double)((double)(AccX + MPU6050_X_ACCEL_OFFSET) / 16384.0)) * 57.29577);  			
        LCD_PrintSignedVal(10, 0, GyroX + MPU6050_X_GYRO_OFFSET); 

        // 在LCD上显示Y轴数据
        LCD_PrintString(0, 2, "Y: ");
        LCD_PrintSignedVal(3, 2,  acos((double)((double)(AccY + MPU6050_Y_ACCEL_OFFSET) / 16384.0)) * 57.29577);
        LCD_PrintSignedVal(10, 2, GyroY + MPU6050_Y_GYRO_OFFSET);    

        // 在LCD上显示Z轴数据
        LCD_PrintString(0, 4, "Z: ");
        LCD_PrintSignedVal(3, 4,  acos((double)((double)(AccZ + MPU6050_Z_ACCEL_OFFSET) / 16384.0)) * 57.29577);
        LCD_PrintSignedVal(10, 4, GyroZ + MPU6050_Z_GYRO_OFFSET);   

        // 在LCD上显示X轴角度
        len = LCD_PrintString(0, 6, "AngleX: ");
        LCD_PrintSignedVal(len, 6, result.angle_x);	

        mdelay(100);  // 延时100ms
        LCD_Clear();  // 清屏准备下一次显示
    }
}

/**********************************************************************
 * 函数名称： mpu6050_task
 * 功能描述： MPU6050任务,它循环读取MPU6050并把数值写入队列
 * 输入参数： params - 未使用
 * 输出参数： 无
 *            无
 * 返 回 值： 0 - 成功, 其他值 - 失败
 * 修改日期        版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/09/05	     V1.0	  韦东山	      创建
 ***********************************************************************/
void MPU6050_Task(void *params)
{	
    int16_t AccX;                    // X轴加速度数据
    struct mpu6050_data result;      // 解析结果
    int ret;                         // 返回值
    //extern volatile int bInUsed;   // 外部定义的I2C使用标志（已注释）
    extern void GetI2C(void);        // 获取I2C资源函数声明
    extern void PutI2C(void);        // 释放I2C资源函数声明

    // 任务主循环
    while (1)
    {    
        /* 等待事件:bit0 - 等待MPU6050中断事件 */
        xEventGroupWaitBits(g_xEventMPU6050, (1<<0), pdTRUE, pdFALSE, portMAX_DELAY);		
        
        do 
        {
            /* 读数据 */
            //while (bInUsed);  // 等待I2C空闲（已注释，改用信号量方式）
            //bInUsed = 1;      // 标记I2C正在使用（已注释）
            GetI2C();           // 获取I2C资源（信号量方式）
            ret = MPU6050_ReadData(&AccX, NULL, NULL, NULL, NULL, NULL);  // 只读取X轴加速度
            PutI2C();           // 释放I2C资源
            //bInUsed = 0;      // 标记I2C空闲（已注释）
            
            // 如果读取成功
            if (0 == ret)
            {
                /* 解析数据 */
                MPU6050_ParseData(AccX, 0, 0, 0, 0, 0, &result);

                /* 写队列 */
                xQueueSend(g_xQueueMPU6050, &result, 0);
                
                // 如果角度不是90度，延时50ms（可能是某种条件判断）
                if (result.angle_x != 90)
                    vTaskDelay(50);
            }
        } while (!ret && (result.angle_x != 90));  // 当读取成功且角度不是90度时继续循环
		
        /* 延时20ms */
        vTaskDelay(20);
    }
}

/**********************************************************************
 * 函数名称： MPU6050_Callback
 * 功能描述： MPU6050中断回调函数,它会写事件组
 * 输入参数： 无
 * 输出参数： 无
 * 返 回 值： 无
 * 修改日期        版本号     修改人	      修改内容
 * -----------------------------------------------
 * 2023/09/07	     V1.0	  韦东山	      创建
 ***********************************************************************/
//void EXTI9_5_IRQHandler()  // 实际的中断处理函数名（已注释）
void MPU6050_Callback(void)  // MPU6050中断回调函数
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;  // 高优先级任务唤醒标志
	
    /* 设置事件组: bit0 - 通知MPU6050任务有数据可读 */
    xEventGroupSetBitsFromISR(g_xEventMPU6050, (1<<0), &xHigherPriorityTaskWoken);
	
    // 如果有高优先级任务需要唤醒，进行任务切换
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}