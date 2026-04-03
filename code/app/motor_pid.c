/*
 * motor_pid.c
 *
 * 电机速度PID闭环控制（适配 UART 无刷FOC 驱动）
 *
 * 速度反馈来源：motor_get_speed() → FOC 驱动返回的 RPM
 * 控制输出：motor_set(duty) → duty 范围 ±5000
 * 调用周期：20ms 定时中断
 *
 * 调参建议：
 *   先调 Kp（从1.0开始）→ 再加 Ki（从0.1开始）→ 最后调 Kd
 */

#include "motor_pid.h"

// ==================== PID 参数 ====================
#define MOTOR_KP        3.0f
#define MOTOR_KI        0.8f
#define MOTOR_KD        0.2f
#define MOTOR_LIMIT     4000.0f     // 输出限幅（±4000 对应 motor_set 范围）

// ==================== 全局变量 ====================
PID_T   motor_pid;
float   target_speed = 0.0f;        // 目标速度（RPM）
static int32_t open_loop_duty = 0;  // 开环占空比（±5000）
static uint8_t open_loop_mode = 0;  // 1=开环直驱, 0=PID闭环

// ==================== 初始化 ====================
void motor_pid_init(void)
{
    pid_init(&motor_pid, MOTOR_KP, MOTOR_KI, MOTOR_KD, 0.0f, MOTOR_LIMIT);
    target_speed = 0.0f;
}

// ==================== 速度控制（20ms 中断调用）====================
void motor_control(void)
{
    if (open_loop_mode)
    {
        // 开环模式：直接输出固定占空比（用于调试初期）
        motor_set(open_loop_duty);
        return;
    }

    // 1. 请求 FOC 驱动更新速度反馈
    small_driver_get_speed();

    // 2. 读取当前速度（RPM，由 UART 回调自动更新）
    float current_speed = (float)motor_get_speed();

    // 3. 更新目标值并计算增量式 PID
    pid_set_target(&motor_pid, target_speed);
    float pid_output = pid_calculate_incremental(&motor_pid, current_speed);

    // 4. 输出到电机（自动限幅 ±5000）
    motor_set((int32_t)pid_output);
}

// ==================== 接口函数 ====================
void motor_set_speed(float speed)
{
    target_speed = speed;
}

void motor_set_params(float kp, float ki, float kd)
{
    pid_set_params(&motor_pid, kp, ki, kd);
}

void motor_pid_reset(void)
{
    pid_reset(&motor_pid);
}

// 开环模式：duty = 600 → 12% (600/5000=12%)
void motor_set_open_loop(int32_t duty)
{
    open_loop_duty = duty;
    open_loop_mode = 1;
}
