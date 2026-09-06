#include "i2c_scan.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include <stdio.h>

static const char *TAG = "i2c_scan";

// 检测结果全局变量: 0x68/0x69 = 找到, 0 = 未找到
int g_imu_addr = 0;
int g_imu_sda = -1;
int g_imu_scl = -1;

// MPU-6050 的 I2C 地址: AD0=低 0x68, AD0=高 0x69
#define MPU6050_ADDR_0  0x68
#define MPU6050_ADDR_1  0x69

/**
 * 候选 SDA/SCL 引脚组合 (ESP32-S3, 避开已占用的 GPIO4-16 电机和 43/44 串口,
 * 以及 33-37 Octal PSRAM 信号线)。按常见接线顺序排列, 命中即停。
 */
static const gpio_num_t s_candidates[][2] = {
    { GPIO_NUM_17, GPIO_NUM_18 },  // 常见 I2C 排针
    { GPIO_NUM_18, GPIO_NUM_19 },
    { GPIO_NUM_1,  GPIO_NUM_2  },
    { GPIO_NUM_41, GPIO_NUM_42 },  // ESP32-S3 默认 I2C 常用脚
    { GPIO_NUM_40, GPIO_NUM_41 },
    { GPIO_NUM_38, GPIO_NUM_39 },
    { GPIO_NUM_47, GPIO_NUM_48 },
    { GPIO_NUM_19, GPIO_NUM_20 },
    { GPIO_NUM_2,  GPIO_NUM_3  },
    { GPIO_NUM_20, GPIO_NUM_21 },
    { GPIO_NUM_21, GPIO_NUM_47 },
};
#define CAND_NUM  (sizeof(s_candidates) / sizeof(s_candidates[0]))

esp_err_t i2c_scan_run(void)
{
    int found = 0;

    for (int i = 0; i < CAND_NUM; i++) {
        gpio_num_t sda = s_candidates[i][0];
        gpio_num_t scl = s_candidates[i][1];

        // 创建 I2C 主总线 (开内部上拉, 兼容无板载上拉的模块)
        i2c_master_bus_config_t bus_cfg = {
            .i2c_port = I2C_NUM_0,
            .sda_io_num = sda,
            .scl_io_num = scl,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,
        };
        i2c_master_bus_handle_t bus = NULL;
        esp_err_t ret = i2c_new_master_bus(&bus_cfg, &bus);
        if (ret != ESP_OK) {
            ESP_LOGI(TAG, "SDA=%d SCL=%d: bus init failed (%s)", sda, scl,
                     esp_err_to_name(ret));
            continue;
        }

        // 探测 MPU-6050 两个候选地址
        int addrs[2] = { MPU6050_ADDR_0, MPU6050_ADDR_1 };
        for (int a = 0; a < 2; a++) {
            esp_err_t pr = i2c_master_probe(bus, addrs[a], 50);
            if (pr == ESP_OK) {
                ESP_LOGI(TAG, ">>> FOUND device 0x%02X on SDA=%d SCL=%d (MPU-6050, AD0=%d)",
                         addrs[a], sda, scl, a);
                g_imu_addr = addrs[a];
                g_imu_sda = sda;
                g_imu_scl = scl;
                found++;
            }
        }

        i2c_del_master_bus(bus);
    }

    if (found == 0) {
        ESP_LOGW(TAG, "未找到 MPU-6050: 请检查 VCC/GND 供电和 SDA/SCL 接线");
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "扫描完成, 共发现 %d 个 I2C 设备", found);
    return ESP_OK;
}
