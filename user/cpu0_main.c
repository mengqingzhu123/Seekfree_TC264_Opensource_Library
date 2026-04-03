/*********************************************************************************************************************
* TC264 Opensourec Library
* Copyright (c) 2022 SEEKFREE 逐飞科技
********************************************************************************************************************/
#include "zf_common_headfile.h"
#pragma section all "cpu0_dsram"

int core0_main(void)
{
    clock_init();
    debug_init();

    pwm_init(ATOM1_CH1_P33_9, 50, mid);

    imu_all_init();
    balance_pid_init();
    motor_init();
    motor_pid_init();
    scheduler_init();
    wireless_uart_init();
    /* 电机在 servo_pid.c 校准完成后自动启动 */

    pit_ms_init(CCU60_CH0, 1);
    pit_ms_init(CCU60_CH1, 5);
    pit_ms_init(CCU61_CH0, 20);

    cpu_wait_event_ready();

    while (TRUE)
    {
        /* 等待中断驱动：servo_test() 在 CCU60_CH1(5ms) 中运行 */
    }
}

#pragma section all restore
