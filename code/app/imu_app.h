/*
 * imu_app.h
 *
 * IMU 姿态解算应用层接口
 * 使用 EKF（扩展卡尔曼滤波）融合加速度计与陀螺仪数据
 * 输出全局欧拉角和角速度供控制模块使用
 */

#ifndef CODE_APP_IMU_APP_H_
#define CODE_APP_IMU_APP_H_

#include "zf_common_headfile.h"

// ==================== 全局姿态角（度）====================
extern float roll_kalman;       // 横滚角（左右倾斜）
extern float pitch_kalman;      // 俯仰角（前后倾斜）
extern float yaw_kalman;        // 偏航角

// ==================== 全局角速度（deg/s）====================
extern float gyro_x_rate;       // X轴角速度（横滚方向）
extern float gyro_y_rate;       // Y轴角速度（俯仰方向）

void imu_all_init(void);        // IMU 初始化（含EKF）
void imu_proc(void);            // 姿态解算处理（1ms中断调用）
void imu_test(void);            // 上位机测试输出

#endif /* CODE_APP_IMU_APP_H_ */
