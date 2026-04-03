/*
 * motor_app.c
 *
 *  Created on: 2025年11月12日
 *      Author: suiyungui
 *  Modified: 改为无刷FOC驱动接口
 */

#include "motor_app.h"

// 初始化
void motor_init(void)
{
    small_driver_uart_init();
}

// 设置占空比
void motor_set(int32_t duty)
{
    // 限幅 duty最大为-10000 ~ 10000 自行判断限幅
    if(duty > 5000) duty = 5000;
    if(duty < -5000) duty = -5000;

    small_driver_set_duty((int16)duty, (int16)duty);
}

// 获取速度
int16 motor_get_speed(void)
{
    return motor_value.receive_left_speed_data;
}

void motor_test(void)
{
    static int32_t duty = 0;
    static uint8_t duty_dir = 1;
    if(duty_dir)
    {
        duty += 100;
        if(duty >= 2000)
            duty_dir ^= 1;
    }
    else
    {
        duty -= 100;
        if(duty <= -2000)
            duty_dir ^= 1;
    }
    motor_set(duty);
//    printf("%d\r\n",duty);
}
