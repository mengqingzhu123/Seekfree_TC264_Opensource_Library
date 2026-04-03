/*
 * servo_app.h
 *
 *  Created on: 2025年11月11日
 *      Author: suiyungui
 */

#ifndef CODE_APP_SERVO_APP_H_
#define CODE_APP_SERVO_APP_H_

#include "zf_common_headfile.h"

/* 舵机宏定义（50Hz 模拟舵机，单位约 2μs/count）*/
#define l_max  490              // 右极限（低占空比）- 扩大 50，增加右转角度
#define mid    840              // 中值（约 1680μs，向右补偿 110）
#define r_max  1090             // 左极限（高占空比）- 扩大 50，增加左转角度

void servo_set(uint32_t duty);
void servo_test(void);

#endif /* CODE_APP_SERVO_APP_H_ */
