#include "drive.h"
#include "encoder.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "drive";

#define DRIVE_PERIOD_MS    10     // 100Hz
#define INTEGRAL_CLAMP      300.0f // 积分限幅 (duty), 防饱和
#define DUTY_MAX            MOTOR_PWM_MAX
#define STALL_STOP_TICKS    15     // 编码器心跳停滞 150ms -> 急停防失控

// 默认增益 (首次标定值, 可用 /pid 在线调)
#define DEFAULT_KP          20.0f
#define DEFAULT_KI          20.0f
#define DEFAULT_FF          95.0f     // 速度前馈 duty/rps (架空标定, PI 只做修正)

static volatile bool s_active = false;
static volatile float s_target[MOTOR_COUNT];
static volatile float s_kp = DEFAULT_KP;
static volatile float s_ki = DEFAULT_KI;
static volatile float s_ff = DEFAULT_FF;
static float s_int[MOTOR_COUNT];
static int16_t s_duty[MOTOR_COUNT];
static volatile uint32_t s_ticks = 0;   // 控制任务心跳

void drive_set_pid(float kp, float ki, float ff)
{
    if (kp > 0.0f) s_kp = kp;
    if (ki >= 0.0f) s_ki = ki;
    if (ff >= 0.0f) s_ff = ff;
    ESP_LOGI(TAG, "PID gains kp=%.1f ki=%.2f ff=%.1f",
             (double)s_kp, (double)s_ki, (double)s_ff);
}

void drive_get_pid(float *kp, float *ki, float *ff)
{
    if (kp) *kp = s_kp;
    if (ki) *ki = s_ki;
    if (ff) *ff = s_ff;
}

void drive_set_velocity(const float rps[MOTOR_COUNT])
{
    for (int i = 0; i < MOTOR_COUNT; i++) {
        s_target[i] = rps[i];
        s_int[i] = 0.0f;
    }
    s_active = true;
    ESP_LOGI(TAG, "closed-loop start: FL=%.2f RL=%.2f FR=%.2f RR=%.2f rps",
             (double)rps[MOTOR_FL], (double)rps[MOTOR_RL],
             (double)rps[MOTOR_FR], (double)rps[MOTOR_RR]);
}

void drive_stop(void)
{
    if (s_active) {
        s_active = false;
        for (int i = 0; i < MOTOR_COUNT; i++) { s_int[i] = 0.0f; s_duty[i] = 0; }
        motor_stop();
        ESP_LOGI(TAG, "closed-loop stopped");
    }
}

bool drive_active(void)
{
    return s_active;
}

void drive_get_duty(int16_t duty[MOTOR_COUNT])
{
    for (int i = 0; i < MOTOR_COUNT; i++) duty[i] = s_duty[i];
}

uint32_t drive_get_ticks(void)
{
    return s_ticks;
}

static void drive_task(void *arg)
{
    const TickType_t period = pdMS_TO_TICKS(DRIVE_PERIOD_MS);
    const float dt = DRIVE_PERIOD_MS / 1000.0f;
    float rps[MOTOR_COUNT];
    uint32_t last_samples = 0;
    uint32_t last_rd_err = 0;
    bool have_last = false;
    uint32_t stall = 0;

    for (;;) {
        vTaskDelay(period);
        s_ticks++;
        if (!s_active) {
            stall = 0;
            have_last = false;
            continue;
        }

        // 编码器反馈看门狗: 采样任务心跳停滞 -> 急停, 防止反馈失效时电机失控
        uint32_t samples = 0, rd_err = 0;
        encoder_get_health(&samples, &rd_err);
        if (!have_last) {
            have_last = true;
            last_samples = samples;
            last_rd_err = rd_err;
        } else if (samples == last_samples && rd_err == last_rd_err) {
            if (++stall >= STALL_STOP_TICKS) {
                ESP_LOGW(TAG, "encoder feedback stalled (%lu rd_err=%lu), emergency stop",
                         (unsigned long)samples, (unsigned long)rd_err);
                drive_stop();
                stall = 0;
                have_last = false;
                continue;
            }
        } else {
            stall = 0;
            last_samples = samples;
            last_rd_err = rd_err;
        }

        encoder_get_rps(rps);
        for (int i = 0; i < MOTOR_COUNT; i++) {
            const float err = s_target[i] - rps[i];
            s_int[i] += s_ki * err * dt;
            if (s_int[i] >  INTEGRAL_CLAMP) s_int[i] =  INTEGRAL_CLAMP;
            if (s_int[i] < -INTEGRAL_CLAMP) s_int[i] = -INTEGRAL_CLAMP;
            // 前馈给基础占空比, PI 只消除残差, 避免大增益振荡
            float out = s_ff * s_target[i] + s_kp * err + s_int[i];
            if (out >  DUTY_MAX) out =  DUTY_MAX;
            if (out < -DUTY_MAX) out = -DUTY_MAX;
            s_duty[i] = (int16_t)out;
            motor_set((motor_id_t)i, s_duty[i]);
        }
    }
}

esp_err_t drive_init(void)
{
    static bool started = false;
    if (started) return ESP_OK;
    if (xTaskCreate(drive_task, "drive_pid", 3072, NULL, 4, NULL) == pdPASS) {
        started = true;
        ESP_LOGI(TAG, "drive PID task started (100Hz, kp=%.0f ki=%.1f ff=%.0f)",
                 (double)DEFAULT_KP, (double)DEFAULT_KI, (double)DEFAULT_FF);
        return ESP_OK;
    }
    ESP_LOGE(TAG, "drive task create failed");
    return ESP_ERR_NO_MEM;
}
