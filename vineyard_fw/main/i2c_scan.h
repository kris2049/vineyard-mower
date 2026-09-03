#ifndef I2C_SCAN_H
#define I2C_SCAN_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 扫描 I2C 总线, 自动检测 MPU-6050 (地址 0x68/0x69)
 *
 * 遍历多组常见 SDA/SCL 引脚组合, 找到 IMU 实际接线并打印结果。
 * 结果同时存入 g_imu_addr 全局变量, 供 /status 接口查询。
 * 在 app_main 启动时调用一次即可。
 */
esp_err_t i2c_scan_run(void);

/** 检测到的 MPU-6050 I2C 地址 (0x68/0x69), 0 表示未找到 */
extern int g_imu_addr;
/** 检测到的 SDA/SCL 引脚号, 未找到时为 -1 */
extern int g_imu_sda;
extern int g_imu_scl;

#ifdef __cplusplus
}
#endif

#endif // I2C_SCAN_H
