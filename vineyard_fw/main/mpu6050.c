#include "mpu6050.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_check.h"
#include <string.h>

static const char *TAG = "mpu6050";

// ---- 硬件配置 (来自 i2c_scan 实测: SDA=17, SCL=18, 地址 0x68) ----
#define MPU6050_I2C_ADDR   0x68
#define MPU6050_SDA        GPIO_NUM_17
#define MPU6050_SCL        GPIO_NUM_18

// ---- 寄存器地址 ----
#define REG_WHO_AM_I       0x75   // 器件 ID, 应为 0x68
#define REG_PWR_MGMT_1     0x6B   // 电源管理: bit6=SLEEP, bit7=DEVICE_RESET
#define REG_ACCEL_CONFIG   0x1C   // 加速度量程: AFS_SEL[4:3], 0=±2g
#define REG_GYRO_CONFIG    0x1B   // 陀螺仪量程: FS_SEL[4:3], 0=±250dps
#define REG_ACCEL_XOUT_H   0x3B   // 加速度 X 高字节 (连续 14 字节 = 6轴+温度)

static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;

/** 写单个寄存器 */
static esp_err_t mpu6050_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), 100);
}

/** 读单个寄存器 */
static esp_err_t mpu6050_read_reg(uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, val, 1, 100);
}

esp_err_t mpu6050_init(void)
{
    // 1. 创建 I2C 主总线 (开内部上拉, 兼容无板载上拉的接线)
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = MPU6050_SDA,
        .scl_io_num = MPU6050_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_bus), TAG, "I2C 总线创建失败");

    // 2. 挂载 MPU-6050 设备 (400kHz 快速模式)
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_I2C_ADDR,
        .scl_speed_hz = 400000,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev),
                        TAG, "设备挂载失败");

    // 3. 验证器件 ID
    uint8_t who = 0;
    ESP_RETURN_ON_ERROR(mpu6050_read_reg(REG_WHO_AM_I, &who), TAG, "WHO_AM_I 读取失败");
    if (who != 0x68) {
        ESP_LOGE(TAG, "WHO_AM_I=0x%02X (期望 0x68), 传感器异常", who);
        return ESP_ERR_NOT_FOUND;
    }

    // 4. 唤醒: 清 SLEEP 位, 使用内部时钟
    ESP_RETURN_ON_ERROR(mpu6050_write_reg(REG_PWR_MGMT_1, 0x00), TAG, "唤醒失败");

    // 5. 配置量程: 加速度 ±2g, 陀螺仪 ±250dps (均为默认值, 显式写入确保一致)
    ESP_RETURN_ON_ERROR(mpu6050_write_reg(REG_ACCEL_CONFIG, 0x00), TAG, "加速度量程配置失败");
    ESP_RETURN_ON_ERROR(mpu6050_write_reg(REG_GYRO_CONFIG, 0x00), TAG, "陀螺仪量程配置失败");

    ESP_LOGI(TAG, "MPU-6050 初始化成功 (0x68, accel ±2g / gyro ±250dps)");
    return ESP_OK;
}

esp_err_t mpu6050_read(mpu6050_data_t *out)
{
    if (!s_dev || !out) return ESP_ERR_INVALID_ARG;

    // 从 ACCEL_XOUT_H 连读 14 字节: AX AY AZ TEMP GX GY GZ
    uint8_t reg = REG_ACCEL_XOUT_H;
    uint8_t raw[14];
    ESP_RETURN_ON_ERROR(i2c_master_transmit_receive(s_dev, &reg, 1, raw, sizeof(raw), 100),
                        TAG, "数据读取失败");

    out->accel_x = (int16_t)((raw[0] << 8) | raw[1]);
    out->accel_y = (int16_t)((raw[2] << 8) | raw[3]);
    out->accel_z = (int16_t)((raw[4] << 8) | raw[5]);
    int16_t temp_raw = (int16_t)((raw[6] << 8) | raw[7]);
    out->gyro_x = (int16_t)((raw[8] << 8) | raw[9]);
    out->gyro_y = (int16_t)((raw[10] << 8) | raw[11]);
    out->gyro_z = (int16_t)((raw[12] << 8) | raw[13]);

    // 温度公式 (手册): Temp = raw/340 + 36.53 ℃
    out->temp_c = temp_raw / 340.0f + 36.53f;

    return ESP_OK;
}

mpu6050_data_t mpu6050_to_body(const mpu6050_data_t *s)
{
    // 安装方向修正: 车头=+Y, 左=-X, 上=+Z (旋转 90°)
    mpu6050_data_t b;
    b.accel_x =  s->accel_y;
    b.accel_y = -s->accel_x;
    b.accel_z =  s->accel_z;
    b.gyro_x  =  s->gyro_y;
    b.gyro_y  = -s->gyro_x;
    b.gyro_z  =  s->gyro_z;
    b.temp_c  =  s->temp_c;
    return b;
}
