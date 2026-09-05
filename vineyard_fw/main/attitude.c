#include "attitude.h"
#include "mahony.h"
#include "mpu6050.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>

static const char *TAG = "attitude";

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define ATT_SAMPLE_MS   10    // 100Hz (ESP-IDF 默认 tick 10ms, 低于 10ms 会换算成 0 tick 触发断言)
#define ACC_LSB_PER_G   16384.0f
#define GYRO_LSB_PER_DPS 131.0f
#define D2R             ((float)M_PI / 180.0f)

static mahony_t s_f;
static volatile bool s_has_data = false;
static volatile float s_roll = 0.0f, s_pitch = 0.0f, s_yaw = 0.0f;
static volatile bool s_task_running = false;

void attitude_set_gains(float kp, float ki)
{
    s_f.kp = (kp > 0.0f) ? kp : s_f.kp;
    s_f.ki = (ki >= 0.0f) ? ki : s_f.ki;
    ESP_LOGI(TAG, "gains kp=%.2f ki=%.2f", (double)s_f.kp, (double)s_f.ki);
}

bool attitude_get(float *roll, float *pitch, float *yaw)
{
    if (!s_has_data) return false;
    if (roll)  *roll  = s_roll;
    if (pitch) *pitch = s_pitch;
    if (yaw)   *yaw   = s_yaw;
    return true;
}

static void attitude_task(void *arg)
{
    mahony_init(&s_f, 1.0f, 0.0f);
    TickType_t period = pdMS_TO_TICKS(ATT_SAMPLE_MS);
    if (period == 0) period = 1;   // 防御: 采样周期不能为 0
    TickType_t wake = xTaskGetTickCount();
    int64_t t_prev = esp_timer_get_time();

    for (;;) {
        vTaskDelayUntil(&wake, period);

        mpu6050_data_t d;
        if (mpu6050_read_body(&d) != ESP_OK) {
            // IMU 未就绪/瞬时失败: 跳过, 保持上次姿态
            continue;
        }

        const int64_t t_now = esp_timer_get_time();
        const float dt = (float)(t_now - t_prev) * 1e-6f;
        t_prev = t_now;
        if (dt <= 0.0f || dt > 0.1f) continue;   // 丢弃异常间隔

        const float gx = d.gyro_x / GYRO_LSB_PER_DPS * D2R;
        const float gy = d.gyro_y / GYRO_LSB_PER_DPS * D2R;
        const float gz = d.gyro_z / GYRO_LSB_PER_DPS * D2R;
        const float ax = d.accel_x / ACC_LSB_PER_G;
        const float ay = d.accel_y / ACC_LSB_PER_G;
        const float az = d.accel_z / ACC_LSB_PER_G;

        mahony_update_imu(&s_f, gx, gy, gz, ax, ay, az, dt);

        float roll = 0, pitch = 0, yaw = 0;
        mahony_get_euler(&s_f, &roll, &pitch, &yaw);
        s_roll = roll; s_pitch = pitch; s_yaw = yaw;
        s_has_data = true;
    }
}

esp_err_t attitude_init(void)
{
    if (s_task_running) return ESP_OK;
    if (xTaskCreate(attitude_task, "attitude", 4096, NULL, 3, NULL) == pdPASS) {
        s_task_running = true;
        ESP_LOGI(TAG, "attitude task started (100Hz, kp=1.0 ki=0)");
        return ESP_OK;
    }
    ESP_LOGE(TAG, "attitude task create failed");
    return ESP_ERR_NO_MEM;
}
