/*
 * servo_pid.c
 *
 * 鑷杞﹁浆鍚戝钩琛℃帶鍒� 鈥斺�� 閲嶇偣瀹炵幇瑙掗�熷害鐜�
 *
 * D 椤圭洿鎺ヤ娇鐢ㄩ檧轰华瑙掗�熷害锛堣閫熷害鍐呯幆锛夛細
 *   鍊惧�掕秺蹇� 鈫� 鎵撹埖瓒婃�� 鈫� 绂诲績鍔涙洿澶� 鈫� 绾犳鏇村己
 *
 * Kp < 0锛孠d > 0锛堜笌鍊掔鎽嗙浉鍙嶏級
 */

#include "servo_pid.h"
#include "imu_app.h"    /* gyro_y_rate */
#include "ekf.h"        /* imu_data: acc_x/y/z, gyro_y */
#include "motor_pid.h"  /* motor_set_open_loop */
#include <math.h>
#include <stdio.h>
#include "zf_device_wireless_uart.h"
#include "justfloat.h"  /* JustFloat_Test_four: vofa+ 波形输出 */

/* ==================== 鍏ㄥ眬鍙橀噺 ==================== */
PID_T balance_pid;
float expect_angle = 0.0f;

/* ==================== PID 鍙傛暟 ==================== */
/* 串级 PID 参数 - 保守稳定版 */
#define BALANCE_KP       6.0f    /* P 项：大幅降低（从 7.5→6.0），减少过冲响应 */
#define BALANCE_KI       0.0f   /* I 项：暂时关闭 */
#define BALANCE_KD       1.0f    /* D 项：大幅减小（从 1.0→0.5），彻底抑制 D 项爆炸 */
#define BALANCE_LIMIT   280.0f  /* 输出限幅大幅减小，保护舵机 */
#define INTEGRAL_LIMIT   80.0f  /* 限幅小一点，积分不要过饱和 */

/* ==================== 鍒濆鍖� ==================== */
void balance_pid_init(void)
{
    pid_init(&balance_pid, BALANCE_KP, 0.0f, BALANCE_KD, 0.0f, BALANCE_LIMIT);
    pid_app_limit_integral(&balance_pid, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
    expect_angle = 3.2f;    /* 根据实测数据微调：3.2°为最佳平衡点（之前 5.5°偏大） */
}

/* ==================== 鏍稿績骞宠　鎺у埗锛�5ms 涓柇璋冪敤锛�==================== */
void balance_control(void)
{
    float current_angle;
    float current_gyro;
    float angle_error;
    float p_out, i_out, d_out;
    float pid_output;
    float servo_pwm;

    /* 闄�轰华涓夎酱锛跺eg/s锛� */
    float gx_dps = imu_data.gyro_x * 57.3f;
    float gy_dps = imu_data.gyro_y * 57.3f;
    float gz_dps = imu_data.gyro_z * 57.3f;

    /* gx 闆跺亸鏍″噯锛氫笂鐢靛墠 200 娆★紙1s锛夐潤姝㈤噰鏍锋眰鍧囧�� */
    static float gx_bias  = 0.0f;
    static int   bias_cnt = 0;
    if (bias_cnt < 200)
    {
        gx_bias = (gx_bias * bias_cnt + gx_dps) / (bias_cnt + 1);
        bias_cnt++;
        servo_set((uint32_t)mid);
        return;
    }
    if (bias_cnt == 200)
    {
        /* 校准完成，先算一次 lean_angle 用于判断是否直立 */
        /* 等待逻辑在下方，电机启动延后到接近平衡点时 */
        bias_cnt = 201;
    }
    if (bias_cnt >= 201 && bias_cnt < 9999)
    {
        /* 等待小车直立（误差 < 5°）再启动电机，最多等 10s */
        float gx_tmp = gx_dps - gx_bias;
        static float lean_pre = 0.0f;
        static uint8_t pre_inited = 0;
        float acc_pre = atan2f(-imu_data.acc_y, imu_data.acc_z) * 57.295f;
        if (!pre_inited) { lean_pre = acc_pre; pre_inited = 1; }
        lean_pre = 0.98f * (lean_pre + gx_tmp * 0.005f) + 0.02f * acc_pre;
    
        if (fabsf(lean_pre - expect_angle) < 5.0f)
        {
            /* 降低车速，匹配保守 PID 参数 */
            motor_set_open_loop(-1000);  // 从 -1200 降到 -1000，更稳定
            bias_cnt = 9999;  /* 启动完成，不再检查 */
        }
        else
        {
            bias_cnt++;       /* 超时（2000 次=10s）仍未直立则强制启动 */
            if (bias_cnt >= 2200) 
            { 
                motor_set_open_loop(-1000);  // 两处都统一改为 -1000
                bias_cnt = 9999; 
            }
            servo_set((uint32_t)mid);
            return;
        }
    }
    float gx_corrected = gx_dps - gx_bias;
    current_gyro = gx_corrected;

    /* 1. 绾姞閫熷害璁′綆閫氭护娉紙鏃犻檧轰华绉バー锛岄伩鍏� bias 婕傜Щ锛�*/
    static float lean_angle = 0.0f;
    static uint8_t lean_inited = 0;
    /* 平衡点原始值 ≈ -178.6°（紧贴±180°边界，互补滤波会翻转）
     * 重映射：atan2(-acc_y, acc_z) 将平衡点移至 ≈ +1.4°，远离边界 */
    float acc_lean = atan2f(-imu_data.acc_y, imu_data.acc_z) * 57.295f;
    if (!lean_inited) { lean_angle = acc_lean; lean_inited = 1; }  /* 首帧用加速度计初始化，避免初始阶跃 */
    lean_angle = 0.98f * (lean_angle + gx_corrected * 0.005f) + 0.02f * acc_lean;
    current_angle = lean_angle;

    /* 2. 瑙掑害璇樊 */
    angle_error = expect_angle - current_angle;

    /* 3. 浣嶇疆寮� PID锛孌 椤圭敤瑙掗�熷害锛堣閫熷害鍐呯幆锛� */
    /* 单环PID：P项角度纠偏，D项gx前馈阻尼（非反馈，不放大噪声）*/
    static float gx_smooth = 0.0f;
    gx_smooth = 0.85f * gx_smooth + 0.85f * gx_corrected;  /* 强滤波：τ≈17ms，优先抑制噪声 */

    static float integral = 0.0f;
    integral += angle_error;
    if (integral >  INTEGRAL_LIMIT) integral =  INTEGRAL_LIMIT;
    if (integral < -INTEGRAL_LIMIT) integral = -INTEGRAL_LIMIT;

    p_out = BALANCE_KP * angle_error;
    i_out = BALANCE_KI * integral;
    d_out = BALANCE_KD * gx_smooth;
    pid_output = p_out + i_out + d_out;  /* 瑙掗�熷害鐜細Kd>0锛岃拷韪姞閫� */

    balance_pid.error = angle_error;

    /* 4. 杈撳嚭闄愬箙 */
    if (pid_output >  BALANCE_LIMIT) pid_output =  BALANCE_LIMIT;
    if (pid_output < -BALANCE_LIMIT) pid_output = -BALANCE_LIMIT;
    balance_pid.out = pid_output;

    /* 5. 鏄犲皠鍒拌埖鏈� PWM */
    servo_pwm = (float)mid + pid_output;
    if (servo_pwm < (float)l_max) servo_pwm = (float)l_max;
    if (servo_pwm > (float)r_max) servo_pwm = (float)r_max;

    /* 6. 串口调试：每20ms输出一次，避免堵塞 */
    static uint8_t print_cnt = 0;
    if (++print_cnt >= 4)
    {
        print_cnt = 0;
        char buf[64];
        sprintf(buf, "L:%.1f E:%.1f P:%.1f D:%.1f O:%.1f\r\n",
                lean_angle, angle_error, p_out, d_out, pid_output);
        wireless_uart_send_string(buf);
    }

    /* 7. 杈撳嚭鍒拌埖鏈� */
    servo_set((uint32_t)servo_pwm);
}

/* ==================== 鎺ュ彛鍑芥暟 ==================== */
void balance_set_expect_angle(float angle)
{
    expect_angle = angle;
}

void balance_set_params(float kp, float ki, float kd)
{
    pid_set_params(&balance_pid, kp, ki, kd);
}

/* ==================== 机械零点测试 ==================== */
/*
 * 用法：把调用 balance_control() 的地方临时换成 balance_zero_test()
 *
 * 流程（全程通过无线串口看输出）：
 *   0~1s  [CALIB]  小车放平静止，等陀螺零偏校准
 *   1~2s  [SETTLE] 滤波器稳定，继续别动
 *   2~7s  [ZERO]   手扶小车到直立平衡位，保持不动
 *   7s后  [RESULT] 打印 avg 值 → 填入 expect_angle
 *
 * 注意：range > 1.0 说明抖动太大，重新上电再测
 */
void balance_zero_test(void)
{
    float gx_dps = imu_data.gyro_x * 57.3f;

    /* --- 阶段1：陀螺零偏校准（1秒，必须静止）--- */
    static float gx_bias_z  = 0.0f;
    static int   bias_cnt_z = 0;
    if (bias_cnt_z < 200)
    {
        gx_bias_z = (gx_bias_z * bias_cnt_z + gx_dps) / (bias_cnt_z + 1);
        bias_cnt_z++;
        if (bias_cnt_z % 50 == 0)
        {
            char buf[60];
            sprintf(buf, "[CALIB] %d/200  gx_bias=%.3f\r\n", bias_cnt_z, gx_bias_z);
            printf(buf);
        }
        servo_set((uint32_t)mid);
        motor_set_open_loop(0);
        return;
    }
    float gx_corrected_z = gx_dps - gx_bias_z;

    /* --- 阶段2：互补滤波（与 balance_control 完全一致）--- */
    static float lean_z   = 0.0f;
    static uint8_t init_z = 0;
    float acc_lean_z = atan2f(imu_data.acc_y, -imu_data.acc_z) * 57.295f;
    if (!init_z) { lean_z = acc_lean_z; init_z = 1; }
    lean_z = 0.98f * (lean_z + gx_corrected_z * 0.005f) + 0.02f * acc_lean_z;

    /* --- 阶段3：等待滤波稳定（1秒）--- */
    static int settle_z = 0;
    if (settle_z < 200)
    {
        settle_z++;
        if (settle_z % 50 == 0)
        {
            char buf[50];
            sprintf(buf, "[SETTLE] angle=%.3f\r\n", lean_z);
            printf(buf);
        }
        servo_set((uint32_t)mid);
        motor_set_open_loop(0);
        return;
    }

    /* --- 阶段4：采样统计（5秒，手扶到平衡位）--- */
    static int   cnt_z = 0;
    static float sum_z = 0.0f;
    static float min_z =  999.0f;
    static float max_z = -999.0f;

    if (cnt_z < 1000)
    {
        sum_z += lean_z;
        if (lean_z < min_z) min_z = lean_z;
        if (lean_z > max_z) max_z = lean_z;
        cnt_z++;

        if (cnt_z % 100 == 0)   /* 每500ms打印一次 */
        {
            char buf[80];
            sprintf(buf, "[ZERO] now=%.3f  avg=%.3f  (%d/1000)\r\n",
                    lean_z, sum_z / cnt_z, cnt_z);
            printf(buf);
        }
    }
    else if (cnt_z == 1000)
    {
        char buf[120];
        sprintf(buf,
                "\r\n=== ZERO POINT RESULT ===\r\n"
                "avg   = %.3f  <-- 填入 expect_angle\r\n"
                "min   = %.3f\r\n"
                "max   = %.3f\r\n"
                "range = %.3f  (>1.0 请重测)\r\n"
                "=========================\r\n",
                sum_z / 1000.0f, min_z, max_z, max_z - min_z);
        printf(buf);
        cnt_z = 1001;
    }

    servo_set((uint32_t)mid);
    motor_set_open_loop(0);
}
