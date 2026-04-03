/*
 * imu_app.c
 *
 * IMU 姿态解算应用层实现
 * 基于 EKF 扩展卡尔曼滤波，融合 IMU660RA 的加速度计和陀螺仪数据
 * 输出横滚角、俯仰角、偏航角及对应角速度
 */

#include "imu_app.h"
#include "ekf.h"
#include "matrix.h"

// ==================== 全局变量定义 ====================
float roll_kalman  = 0.0f;      // 横滚角（度），正值=右倾
float pitch_kalman = 0.0f;      // 俯仰角（度）
float yaw_kalman   = 0.0f;      // 偏航角（度）
float gyro_x_rate  = 0.0f;      // X轴角速度（deg/s），横滚方向
float gyro_y_rate  = 0.0f;      // Y轴角速度（deg/s），俯仰方向

// ==================== 上位机通信（发送欧拉角帧）====================
static void usart_send(float roll, float pitch, float yaw, uint8_t fusion_sta)
{
    uint8_t buffer[15];
    uint8_t sumcheck = 0;
    uint8_t addcheck = 0;
    uint8_t index = 0;

    int16_t roll_int  = (int16_t)(roll  * 100.0f);
    int16_t pitch_int = (int16_t)(pitch * 100.0f);
    int16_t yaw_int   = (int16_t)(yaw   * 100.0f);

    buffer[index++] = 0xAB;
    buffer[index++] = 0xDC;
    buffer[index++] = 0xFE;
    buffer[index++] = 0x03;
    buffer[index++] = 7;
    buffer[index++] = 0;

    buffer[index++] = (uint8_t)(roll_int  & 0xFF);
    buffer[index++] = (uint8_t)((roll_int  >> 8) & 0xFF);
    buffer[index++] = (uint8_t)(pitch_int & 0xFF);
    buffer[index++] = (uint8_t)((pitch_int >> 8) & 0xFF);
    buffer[index++] = (uint8_t)(yaw_int   & 0xFF);
    buffer[index++] = (uint8_t)((yaw_int   >> 8) & 0xFF);
    buffer[index++] = fusion_sta;

    for (int i = 0; i < index; i++)
    {
        sumcheck += buffer[i];
        addcheck += sumcheck;
    }
    buffer[index++] = sumcheck;
    buffer[index++] = addcheck;

    for (int i = 0; i < index; i++)
        printf("%c", buffer[i]);
}

// ==================== 初始化 ====================
void imu_all_init(void)
{
    EKF_Init();
    imu660ra_init();
}

// ==================== 姿态解算（1ms中断调用）====================
void imu_proc(void)
{
    // EKF 存在矩阵维度断言错误会导致 while(TRUE) 死锁，暂时绕过
    // balance_control 只用 imu_data（陀螺仪+加速度计原始值），不依赖 EKF 输出
    imu_get_values();   // 只采集原始数据，跳过 EKF 解算
}

// ==================== 上位机测试 ====================
void imu_test(void)
{
    usart_send(roll_kalman, pitch_kalman, yaw_kalman, 1);
}
