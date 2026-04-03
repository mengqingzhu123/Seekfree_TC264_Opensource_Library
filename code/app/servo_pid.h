/*
 * servo_pid.h
 *
 * 自行车/摩托车转向平衡控制接口
 *
 * 控制原理（转向平衡型）：
 *   通过舵机转向产生的离心力来纠正车身倾斜，
 *   与倒立摆型（车轮前后移动）完全不同。
 *
 * 角速度环说明：
 *   D 项直接使用陀螺仪角速度（gyro_x_rate），
 *   而非误差的微分，形成"角速度内环"。
 *   倾倒越快 → 打舵越急 → 产生更大离心力纠正。
 */

#ifndef CODE_APP_SERVO_PID_H_
#define CODE_APP_SERVO_PID_H_

#include "zf_common_headfile.h"
#include "imu_app.h"      // roll_kalman, gyro_x_rate
#include "pid_driver.h"   // PID_T

extern PID_T balance_pid;
extern float expect_angle;

void balance_pid_init(void);
void balance_control(void);
void balance_zero_test(void);
void balance_set_expect_angle(float angle);
void balance_set_params(float kp, float ki, float kd);

#endif /* CODE_APP_SERVO_PID_H_ */
