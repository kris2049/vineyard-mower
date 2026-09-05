#ifndef MPU6050_H
#define MPU6050_H

#include "esp_err.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** IMU 校准任务状态 (供页面查询) */
typedef enum {
    IMU_CALIB_IDLE = 0,  // 尚未校准 / 已复位
    IMU_CALIB_BUSY,      // 校准采集中
    IMU_CALIB_OK,        // 校准成功 (已存 NVS)
    IMU_CALIB_FAIL,      // 最近一次校准失败
} imu_calib_state_t;

/**
 * MPU-6050 六轴数据 (原始 LSB 值 + 温度)
 *
 * 量程: 加速度 ±2g (16384 LSB/g), 陀螺仪 ±250dps (131 LSB/dps)
 */
typedef struct {
    int16_t accel_x;   // 加速度 X (LSB)
    int16_t accel_y;   // 加速度 Y (LSB)
    int16_t accel_z;   // 加速度 Z (LSB)
    int16_t gyro_x;    // 角速度 X (LSB)
    int16_t gyro_y;    // 角速度 Y (LSB)
    int16_t gyro_z;    // 角速度 Z (LSB)
    float temp_c;      // 芯片温度 (℃)
} mpu6050_data_t;

/** 初始化 I2C 总线 + MPU-6050 (唤醒 + 配置量程), 返回 ESP_OK 表示成功 */
esp_err_t mpu6050_init(void);

/** 读取一组六轴数据, 需先 init */
esp_err_t mpu6050_read(mpu6050_data_t *out);

/**
 * 读取并补偿到车体系的数据 (车体坐标 x前 y左 z上, 单位同 mpu6050_data_t LSB)。
 *
 * 若已做过静态校准: 陀螺自动减去零偏, 加速度/陀螺按安装倾角旋转修正;
 * 静止水平放置时输出应约为 ax=0, ay=0, az=+1g, gx=gy=gz=0。
 */
esp_err_t mpu6050_read_body(mpu6050_data_t *out);

/** 查询校准任务状态 */
imu_calib_state_t mpu6050_calib_state(void);

/** 读取最近一次校准结果说明 (成功/失败原因), 未校准返回 "未校准" */
void mpu6050_calib_msg(char *buf, size_t len);

/**
 * 启动静态校准 (异步, 约 1.5s 采样): 小车需放在水平地面并保持完全静止。
 * 成功写入 NVS (掉电不丢); 失败返回错误原因供页面提示。
 * 正在校准时重复调用返回 ESP_ERR_INVALID_STATE (调用前可先用 mpu6050_calib_state 判断)。
 */
esp_err_t mpu6050_calib_start(void);

/** 清除已保存的校准 (回到原始数据) */
void mpu6050_calib_clear(void);

/**
 * 传感器坐标 → 车体坐标转换 (安装方向修正)
 *
 * 实测安装方向: IMU 模块旋转 90° 安装
 *   车头 = 传感器 +Y, 左侧 = 传感器 -X, 上方 = +Z
 * 转换矩阵: x_车=+Y_s, y_车=-X_s, z_车=+Z_s (右手系, 叉积验证通过)
 */
mpu6050_data_t mpu6050_to_body(const mpu6050_data_t *sensor);

#ifdef __cplusplus
}
#endif

#endif // MPU6050_H
