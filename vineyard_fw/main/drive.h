#ifndef DRIVE_H
#define DRIVE_H

#include "motor.h"
#include "esp_err.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 轮速闭环 (PI, 100Hz): 目标转速用"归一化编码器坐标系"表示,
 * 即 小车前进(up) = 四轮目标均为 +rps, 后退 = 全为 -rps。
 * 原点右转 = 左轮+ / 右轮-, 左转 = 左轮- / 右轮+。
 *
 * 与开环 /cmd 的关系:
 *   - 收到 /vel (drive_set_velocity) 后进入闭环, 控制任务按 rps 误差调 PWM;
 *   - 收到 /cmd 或 stop (drive_stop) 退出闭环并停车, 恢复开环直通。
 */

/** 启动 100Hz 控制任务 (需先 encoder_init) */
esp_err_t drive_init(void);

/** 设置四轮目标转速 (rps) 并进入闭环 */
void drive_set_velocity(const float rps[MOTOR_COUNT]);

/** 退出闭环并停车 */
void drive_stop(void);

/** 是否处于闭环状态 */
bool drive_active(void);

/** 读取当前各轮输出占空比 (闭环调参用) */
void drive_get_duty(int16_t duty[MOTOR_COUNT]);

/** 运行时调 PID 增益与速度前馈 (kp: duty/rps, ki: duty/(rps*s), ff: duty/rps) */
void drive_set_pid(float kp, float ki, float ff);

/** 读取当前增益与速度前馈 */
void drive_get_pid(float *kp, float *ki, float *ff);

/** 控制任务心跳计数 (诊断用) */
uint32_t drive_get_ticks(void);

#ifdef __cplusplus
}
#endif

#endif // DRIVE_H
