/**
 * vineyard_fw - Web WiFi controller
 * Open browser: http://ESP32_IP
 */
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motor.h"
#include "wifi_ctrl.h"
#include "i2c_scan.h"
#include "mpu6050.h"
#include "encoder.h"
#include "attitude.h"
#include "drive.h"
#include "ota.h"

void app_main(void)
{
    printf("\n");
    printf("  Vineyard Web Controller\n");
    printf("  Open http://<IP> in browser\n\n");

    motor_init();
    wifi_ctrl_init();

    // 启动后扫描 I2C 总线, 检测 MPU-6050 接线
    i2c_scan_run();
    // 初始化 MPU-6050 (唤醒 + 量程配置), 供 /imu 接口实时读取
    mpu6050_init();
    // 姿态互补滤波 (Mahony, 200Hz 后台采样) —— IMU 未就绪时自动跳过
    attitude_init();
    // 初始化四路编码器 (PCNT 正交计数), 供 /encoder 接口实时读取
    encoder_init();
    // 轮速闭环 PI (100Hz, 目标 rps 由 /vel 设置)
    drive_init();
    // OTA 网络烧录后正常启动到这里: 上报 bootloader 当前版本可用 (失败会自动回滚)
    ota_mark_app_valid();

    while (1) vTaskDelay(pdMS_TO_TICKS(1000));
}
