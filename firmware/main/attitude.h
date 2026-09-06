#ifndef ATTITUDE_H
#define ATTITUDE_H

#include "esp_err.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 姿态估计: 后台任务以固定频率读 MPU-6050 (校准后车体系数据),
 * 喂给 Mahony 互补滤波, 维护最新 roll/pitch/yaw (弧度)。
 *
 * 需要先调用 mpu6050_init() (IMU 未就绪时任务自动跳过, 不影响其它功能)。
 */

/** 启动姿态任务 (默认 kp=1.0, ki=0, 采样约 100Hz) */
esp_err_t attitude_init(void);

/** 读取最新欧拉角 (弧度); 返回 false 表示尚无有效输出 */
bool attitude_get(float *roll, float *pitch, float *yaw);

/** 运行时调整滤波增益 (调参用, 立即生效) */
void attitude_set_gains(float kp, float ki);

#ifdef __cplusplus
}
#endif

#endif // ATTITUDE_H
