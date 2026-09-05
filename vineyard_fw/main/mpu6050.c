#include "mpu6050.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_check.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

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

// ---- 静态校准 (陀螺零偏 + 安装倾角), 存 NVS ----
#define IMU_NVS_NS       "vineyard"
#define IMU_NVS_KEY      "imu_cal"
#define IMU_CAL_MAGIC    0x494D5501u   // "IMU1"

// 校准采样: 阶段1 计算均值 (0.8s) + 阶段2 校验静止性 (0.4s), 每步 10ms
#define IMU_CAL_SAMPLES_A  80
#define IMU_CAL_SAMPLES_B  40
#define IMU_CAL_STEP_MS    10
#define IMU_GYRO_STD_LIMIT_LSB  250.0f  // 静止时陀螺标准差上限 (~1.9dps)
#define IMU_ACC_MAG_MIN_LSB     12500.0f // |A| 需接近 1g: 0.76~1.25g
#define IMU_ACC_MAG_MAX_LSB     20500.0f

typedef struct {
    uint32_t magic;   // 有效标志 IMU_CAL_MAGIC
    float gb[3];      // 车体系陀螺零偏 (LSB)
    float r[9];       // 安装倾角旋转矩阵 (row-major): corrected = R * body
    float scale;      // 加速度模长归一化: 16384 / |A0| (静止时 az 归到 1g)
} imu_cal_t;

static imu_cal_t s_cal;
static volatile bool s_cal_valid = false;
static volatile bool s_calib_busy = false;
static volatile imu_calib_state_t s_calib_state = IMU_CALIB_IDLE;
static char s_calib_msg[96] = "未校准";

static void imu_cal_load(void);
static void imu_cal_save(void);
static void imu_calib_task(void *arg);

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
    imu_cal_load();   // 加载已保存的静态校准 (若有)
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
    /**
     * 传感器 -> 车体坐标换算
     *
     * 实装方向 (已实测 pitch/roll 正确): 芯片自身 +Y 朝车头, +X 朝车右, +Z 朝上。
     * 修正后输出车体坐标系: x=前(+X), y=左(+Y), z=上(+Z), 与前端 imu.html 约定一致。
     * 安装残余小角度倾斜不再靠"解释"带过: 由 mpu6050 静态校准 (/imu/calib)
     * 以旋转矩阵修正, 静止水平时应输出 roll≈0°、pitch≈0°。
     */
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

// ================= 静态校准实现 =================
// 模型: 小车水平静止时采样, 得到:
//   1) 车体系陀螺均值 = 零偏 gb (之后每帧减去);
//   2) 车体系加速度均值 A0 应指向 +Z (=重力反方向, 约 1g):
//      - 把 A0 单位向量旋转到 (0,0,1) 得到安装倾角矩阵 R, 同矩阵修正加速度与陀螺;
//      - 用 scale = 16384/|A0| 把静止加速度模长拉回 1g (修正廉价传感器增益误差)。
// 单点标定无法区分"倾角/零偏/增益", 属实用近似; 完整 6 点标定留给姿态解算阶段。

/** float -> int16 LSB, 饱和截断 */
static int16_t imu_cal_round(float v)
{
    if (v > 32767.0f)  return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

static void imu_cal_save(void)
{
    nvs_handle_t h;
    if (nvs_open(IMU_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, IMU_NVS_KEY, &s_cal, sizeof(s_cal));
        nvs_commit(h);
        nvs_close(h);
    }
}

static void imu_cal_load(void)
{
    nvs_handle_t h;
    s_cal_valid = false;
    memset(&s_cal, 0, sizeof(s_cal));
    if (nvs_open(IMU_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(s_cal);
        if (nvs_get_blob(h, IMU_NVS_KEY, &s_cal, &len) == ESP_OK &&
            len == sizeof(s_cal) && s_cal.magic == IMU_CAL_MAGIC) {
            s_cal_valid = true;
            snprintf(s_calib_msg, sizeof(s_calib_msg), "已校准 (上次开机加载)");
            ESP_LOGI(TAG, "IMU calibration loaded from NVS (gb=[%.1f,%.1f,%.1f])",
                     (double)s_cal.gb[0], (double)s_cal.gb[1], (double)s_cal.gb[2]);
        }
        nvs_close(h);
    }
    if (!s_cal_valid) {
        ESP_LOGI(TAG, "IMU not calibrated (raw data)");
    }
}

/** 应用已保存校准: 陀螺减零偏, 加速度/陀螺乘倾角旋转 */
static void imu_cal_apply(const int16_t a[3], const int16_t g[3],
                          int16_t oa[3], int16_t og[3])
{
    if (!s_cal_valid) {
        for (int i = 0; i < 3; i++) { oa[i] = a[i]; og[i] = g[i]; }
        return;
    }
    float ag[3], gg[3];
    ag[0] = (float)a[0]; ag[1] = (float)a[1]; ag[2] = (float)a[2];
    // 先按静止模长归一化加速度 (修正廉价传感器增益/零偏导致的 |A|≠1g), 再做倾角旋转
    ag[0] *= s_cal.scale; ag[1] *= s_cal.scale; ag[2] *= s_cal.scale;
    gg[0] = (float)g[0] - s_cal.gb[0];
    gg[1] = (float)g[1] - s_cal.gb[1];
    gg[2] = (float)g[2] - s_cal.gb[2];
    const float *R = s_cal.r;   // row-major
    float ca[3] = {
        R[0]*ag[0] + R[1]*ag[1] + R[2]*ag[2],
        R[3]*ag[0] + R[4]*ag[1] + R[5]*ag[2],
        R[6]*ag[0] + R[7]*ag[1] + R[8]*ag[2],
    };
    float cg[3] = {
        R[0]*gg[0] + R[1]*gg[1] + R[2]*gg[2],
        R[3]*gg[0] + R[4]*gg[1] + R[5]*gg[2],
        R[6]*gg[0] + R[7]*gg[1] + R[8]*gg[2],
    };
    oa[0] = imu_cal_round(ca[0]); oa[1] = imu_cal_round(ca[1]); oa[2] = imu_cal_round(ca[2]);
    og[0] = imu_cal_round(cg[0]); og[1] = imu_cal_round(cg[1]); og[2] = imu_cal_round(cg[2]);
}

esp_err_t mpu6050_read_body(mpu6050_data_t *out)
{
    if (!out) return ESP_ERR_INVALID_ARG;
    mpu6050_data_t raw;
    esp_err_t err = mpu6050_read(&raw);
    if (err != ESP_OK) return err;

    mpu6050_data_t b = mpu6050_to_body(&raw);
    const int16_t a[3] = { b.accel_x, b.accel_y, b.accel_z };
    const int16_t g[3] = { b.gyro_x,  b.gyro_y,  b.gyro_z };
    int16_t oa[3], og[3];
    imu_cal_apply(a, g, oa, og);

    out->accel_x = oa[0]; out->accel_y = oa[1]; out->accel_z = oa[2];
    out->gyro_x  = og[0]; out->gyro_y  = og[1]; out->gyro_z  = og[2];
    out->temp_c  = raw.temp_c;
    return ESP_OK;
}

imu_calib_state_t mpu6050_calib_state(void)
{
    return s_calib_state;
}

void mpu6050_calib_msg(char *buf, size_t len)
{
    if (!buf || len == 0) return;
    snprintf(buf, len, "%s", s_calib_msg);
}

/** 校准任务: 异步采样, 结果写 NVS */
static void imu_calib_task(void *arg)
{
    // ---- 阶段1: 均值 ----
    double sax = 0, say = 0, saz = 0, sgx = 0, sgy = 0, sgz = 0;
    double sgx2 = 0, sgy2 = 0, sgz2 = 0;
    int n = 0;
    bool read_fail = false;
    for (int i = 0; i < IMU_CAL_SAMPLES_A; i++) {
        mpu6050_data_t raw;
        if (mpu6050_read(&raw) != ESP_OK) { read_fail = true; break; }
        mpu6050_data_t b = mpu6050_to_body(&raw);
        sax += b.accel_x; say += b.accel_y; saz += b.accel_z;
        sgx += b.gyro_x;  sgy += b.gyro_y;  sgz += b.gyro_z;
        sgx2 += (double)b.gyro_x * b.gyro_x;
        sgy2 += (double)b.gyro_y * b.gyro_y;
        sgz2 += (double)b.gyro_z * b.gyro_z;
        n++;
        vTaskDelay(pdMS_TO_TICKS(IMU_CAL_STEP_MS));
    }

    bool bad = read_fail || n == 0;
    const char *why = "IMU 读取失败, 请检查接线后重试";

    float amx = 0, amy = 0, amz = 0, gmx = 0, gmy = 0, gmz = 0;
    if (!bad) {
        amx = (float)(sax / n); amy = (float)(say / n); amz = (float)(saz / n);
        gmx = (float)(sgx / n); gmy = (float)(sgy / n); gmz = (float)(sgz / n);
        const float mag = sqrtf(amx*amx + amy*amy + amz*amz);
        if (mag < IMU_ACC_MAG_MIN_LSB || mag > IMU_ACC_MAG_MAX_LSB) {
            bad = true; why = "小车不平或倾斜过大: 请放在水平地面且保持静止";
        }
    }

    // ---- 阶段2: 校验静止 (陀螺标准差, 排除采样期间晃动) ----
    if (!bad) {
        double vx2 = 0, vy2 = 0, vz2 = 0;
        int m = 0;
        for (int i = 0; i < IMU_CAL_SAMPLES_B; i++) {
            mpu6050_data_t raw;
            if (mpu6050_read(&raw) != ESP_OK) { read_fail = true; break; }
            mpu6050_data_t b = mpu6050_to_body(&raw);
            const double dx = b.gyro_x - gmx, dy = b.gyro_y - gmy, dz = b.gyro_z - gmz;
            vx2 += dx*dx; vy2 += dy*dy; vz2 += dz*dz;
            m++;
            vTaskDelay(pdMS_TO_TICKS(IMU_CAL_STEP_MS));
        }
        if (read_fail || m == 0) {
            bad = true; why = "IMU 读取失败, 请检查接线后重试";
        } else {
            const float std = sqrtf((float)((vx2 + vy2 + vz2) / m));
            if (std > IMU_GYRO_STD_LIMIT_LSB) {
                bad = true; why = "采样期间小车在动: 请保持完全静止后重试";
            }
        }
    }

    if (bad) {
        snprintf(s_calib_msg, sizeof(s_calib_msg), "%s", why);
        s_calib_state = IMU_CALIB_FAIL;
        s_calib_busy = false;
        vTaskDelete(NULL);
        return;
    }

    // ---- 计算并保存 ----
    const float mag = sqrtf(amx*amx + amy*amy + amz*amz);
    const float ux = amx / mag, uy = amy / mag, uz = amz / mag;  // A0 单位向量
    float R[9];
    if (ux*ux + uy*uy < 1e-8f) {
        // 已水平: 单位阵
        memset(R, 0, sizeof(R));
        R[0] = R[4] = R[8] = 1.0f;
    } else {
        // 轴 k = u × e_z (单位化), 角度 alpha = atan2(|k|, uz); Rodrigues 旋转 u -> e_z
        const float kx = uy, ky = -ux;
        const float kn = sqrtf(kx*kx + ky*ky);
        const float ku_x = kx / kn, ku_y = ky / kn;
        const float alpha = atan2f(kn, uz);
        const float c = cosf(alpha), s = sinf(alpha), t = 1.0f - c;
        R[0] = t*ku_x*ku_x + c;   R[1] = t*ku_x*ku_y;         R[2] = s*ku_y;
        R[3] = t*ku_y*ku_x;       R[4] = t*ku_y*ku_y + c;     R[5] = -s*ku_x;
        R[6] = -s*ku_y;           R[7] = s*ku_x;              R[8] = c;
    }

    memset(&s_cal, 0, sizeof(s_cal));
    s_cal.magic = IMU_CAL_MAGIC;
    s_cal.gb[0] = gmx; s_cal.gb[1] = gmy; s_cal.gb[2] = gmz;
    memcpy(s_cal.r, R, sizeof(R));
    s_cal.scale = 16384.0f / mag;   // 静止时把加速度模长拉回 1g
    imu_cal_save();
    s_cal_valid = true;

    const float roll0 = atan2f(amy, amz) * 180.0f / (float)M_PI;
    const float pitch0 = atan2f(amx, sqrtf(amy*amy + amz*amz)) * 180.0f / (float)M_PI;
    snprintf(s_calib_msg, sizeof(s_calib_msg),
             "校准完成: 修正 roll %.1f° / pitch %.1f° (已保存, 掉电不丢)",
             (double)roll0, (double)pitch0);
    s_calib_state = IMU_CALIB_OK;
    ESP_LOGI(TAG, "IMU calibrated: roll0=%.1f pitch0=%.1f gb=[%.1f,%.1f,%.1f]",
             (double)roll0, (double)pitch0,
             (double)gmx, (double)gmy, (double)gmz);
    s_calib_busy = false;
    vTaskDelete(NULL);
}

esp_err_t mpu6050_calib_start(void)
{
    if (s_calib_busy || s_calib_state == IMU_CALIB_BUSY) return ESP_ERR_INVALID_STATE;
    if (!s_dev) return ESP_ERR_INVALID_STATE;
    s_calib_busy = true;
    s_calib_state = IMU_CALIB_BUSY;
    snprintf(s_calib_msg, sizeof(s_calib_msg), "采集中, 请保持小车水平静止...");
    if (xTaskCreate(imu_calib_task, "imu_calib", 4096, NULL, 2, NULL) != pdPASS) {
        s_calib_busy = false;
        s_calib_state = IMU_CALIB_FAIL;
        snprintf(s_calib_msg, sizeof(s_calib_msg), "创建校准任务失败");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void mpu6050_calib_clear(void)
{
    nvs_handle_t h;
    if (nvs_open(IMU_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_key(h, IMU_NVS_KEY);
        nvs_commit(h);
        nvs_close(h);
    }
    memset(&s_cal, 0, sizeof(s_cal));
    s_cal_valid = false;
    s_calib_state = IMU_CALIB_IDLE;
    snprintf(s_calib_msg, sizeof(s_calib_msg), "未校准");
    ESP_LOGI(TAG, "IMU calibration cleared");
}
