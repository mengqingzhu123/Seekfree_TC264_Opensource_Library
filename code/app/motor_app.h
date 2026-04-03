/*
 * motor_app.h
 *
 *  Created on: 2025年11月12日
 *      Author: suiyungui
 *  Modified: 改为无刷FOC驱动接口
 */

#ifndef CODE_APP_MOTOR_APP_H_
#define CODE_APP_MOTOR_APP_H_

#include "zf_common_headfile.h"
// small_driver_uart_control.h 已在 zf_common_headfile.h 中包含

// 函数声明（封装驱动层，保持接口兼容）
void motor_init(void);              // 初始化（调用small_driver_uart_init）
void motor_set(int32_t duty);       // 设置占空比（-10000~10000）
int16 motor_get_speed(void);        // 获取速度（返回FOC反馈的RPM）
void motor_test(void);              // 电机正负转测试
#endif /* CODE_APP_MOTOR_APP_H_ */
