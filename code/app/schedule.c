/*
 * schedule.c
 *
 *  Created on: 2025年11月11日
 *      Author: suiyungui
 */

#include "scheduler.h"

uint8_t  task_num;
uint32_t uwtick = 0;

typedef struct {
    void (*task_func)(void);
    uint32_t rate_ms;
    uint32_t last_run;
} task_t;

/* 任务数组：当前无调度任务，控制逻辑全部在定时中断中执行 */
/* 如需添加任务，取消注释并在此处填入：{函数名, 周期ms, 0} */
#define MAX_TASKS 8
static task_t scheduler_task[MAX_TASKS];

void scheduler_init(void)
{
    task_num = 0;   /* 当前无注册任务 */
}
void scheduler_run(void)
{
    uint32_t now_time;
    uint8_t  i;
    for (i = 0; i < task_num; i++)
    {
        now_time = uwtick;
        if (now_time >= scheduler_task[i].rate_ms + scheduler_task[i].last_run)
        {
            scheduler_task[i].last_run = now_time;
            if (scheduler_task[i].task_func != 0)
                scheduler_task[i].task_func();
        }
    }
}
