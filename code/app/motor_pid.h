/*
 * motor_pid.h
 *
 * 电机速度PID控制接口（适配无刷FOC驱动）
 */

#ifndef CODE_APP_MOTOR_PID_H_
#define CODE_APP_MOTOR_PID_H_

#include "zf_common_headfile.h"

extern PID_T  motor_pid;
extern float  target_speed;     // 目标速度（RPM）

void motor_pid_init(void);
void motor_control(void);
void motor_set_speed(float speed);
void motor_set_params(float kp, float ki, float kd);
void motor_pid_reset(void);
void motor_set_open_loop(int32_t duty);  // 开环模式：duty=600→12%

#endif /* CODE_APP_MOTOR_PID_H_ */
