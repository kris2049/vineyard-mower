#ifndef MPU6050_H
#define MPU6050_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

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
