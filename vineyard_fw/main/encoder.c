#include "encoder.h"
#include "driver/pulse_cnt.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "encoder";

#define ENC_NVS_NS   "vineyard"
#define ENC_NVS_KEY  "enc_ppr"
#define ENC_HIGH_LIMIT   32767
#define ENC_LOW_LIMIT   (-32767)   // 留 1 余量, 让 16-bit 计数在 ±32767 内干净回绕
#define ENC_GLITCH_NS   1000       // 1us 去抖, 滤掉编码器毛刺
#define ENC_SAMPLE_MS   10         // 100Hz 采样, 用于计算每秒脉冲数
#define ENC_PPR_DEFAULT ENCODER_DEFAULT_PPR
#define ENC_MAX_DELTA   300        // 单次 10ms 增量上限(≈28rps): 超过视为毛刺丢弃,
                                   // 防干扰/接线抖动产生的假尖峰污染 rps 与控制环

// 每个轮子的 A/B GPIO + 显示名 (索引 = motor_id_t: FL,RL,FR,RR)
typedef struct {
    gpio_num_t a;
    gpio_num_t b;
    const char *label;
} enc_channel_t;

// 注意: label 只是"期望"映射, 真实轮子对应关系待手转标定后确认
static const enc_channel_t enc_cfg[MOTOR_COUNT] = {
    [MOTOR_FL] = { .a = ENC_FL_A, .b = ENC_FL_B, .label = "左前FL" },
    [MOTOR_RL] = { .a = ENC_RL_A, .b = ENC_RL_B, .label = "左后RL" },
    [MOTOR_FR] = { .a = ENC_FR_A, .b = ENC_FR_B, .label = "右前FR" },
    [MOTOR_RR] = { .a = ENC_RR_A, .b = ENC_RR_B, .label = "右后RR" },
};

// 每路编码器极性: 把硬件原始计数归一化到 "小车前进(up) = 该轮计数为正"。
// 由实车运动测试标定 (up 时实测 raw 符号: FL=+, RL=-, FR=+, RR=-):
//   +1 = 原样保留, -1 = 取反。修改前必须重新实测四向运动, 勿按左右侧推断。
static const int8_t enc_polarity[MOTOR_COUNT] = {
    [MOTOR_FL] = +1,
    [MOTOR_RL] = -1,
    [MOTOR_FR] = +1,
    [MOTOR_RR] = -1,
};

static pcnt_unit_handle_t s_unit[MOTOR_COUNT];
static float  s_pps[MOTOR_COUNT];       // 每轮每秒脉冲 (平滑)
static volatile int32_t s_total[MOTOR_COUNT];  // 累计脉冲 (软件累加, 安全)
static volatile bool s_ch_ok[MOTOR_COUNT];     // 每路是否初始化成功 (false=该路未就绪)
static volatile bool s_ready = false;
static volatile bool s_reset_pending = false;
static volatile uint32_t s_ppr = ENC_PPR_DEFAULT;
static volatile uint32_t s_samples = 0;   // 采样任务心跳
static volatile uint32_t s_rd_err = 0;    // PCNT 读取失败次数
static volatile int32_t s_raw[MOTOR_COUNT]; // 最近读到的原始硬件计数

// 单个通道配置: 若返回非 ESP_OK 则打印并跳过 (不 abort, 保证系统能启动)
static void encoder_setup_unit(int idx)
{
    s_ch_ok[idx] = false;   // 先置为未就绪, 成功后再置 true

    pcnt_unit_config_t unit_cfg = {
        .clk_src = PCNT_CLK_SRC_DEFAULT,
        .high_limit = ENC_HIGH_LIMIT,
        .low_limit  = ENC_LOW_LIMIT,
    };
    esp_err_t err = pcnt_new_unit(&unit_cfg, &s_unit[idx]);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: pcnt_new_unit failed: %s", enc_cfg[idx].label, esp_err_to_name(err));
        s_unit[idx] = NULL;
        return;
    }

    pcnt_glitch_filter_config_t filter_cfg = {
        .max_glitch_ns = ENC_GLITCH_NS,
    };
    if (pcnt_unit_set_glitch_filter(s_unit[idx], &filter_cfg) != ESP_OK) {
        ESP_LOGW(TAG, "%s: glitch filter skipped", enc_cfg[idx].label);
    }

    // 通道 A: 边沿=A, 电平=B; 通道 B: 边沿=B, 电平=A (标准正交判向)
    pcnt_channel_handle_t ch_a = NULL, ch_b = NULL;
    pcnt_chan_config_t chan_cfg = { 0 };
    chan_cfg.edge_gpio_num  = enc_cfg[idx].a;
    chan_cfg.level_gpio_num = enc_cfg[idx].b;
    if (pcnt_new_channel(s_unit[idx], &chan_cfg, &ch_a) != ESP_OK ||
        pcnt_channel_set_edge_action(ch_a,
            PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE) != ESP_OK ||
        pcnt_channel_set_level_action(ch_a,
            PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE) != ESP_OK) {
        ESP_LOGE(TAG, "%s: channel A setup failed", enc_cfg[idx].label);
        goto fail;
    }

    chan_cfg.edge_gpio_num  = enc_cfg[idx].b;
    chan_cfg.level_gpio_num = enc_cfg[idx].a;
    if (pcnt_new_channel(s_unit[idx], &chan_cfg, &ch_b) != ESP_OK ||
        pcnt_channel_set_edge_action(ch_b,
            PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE) != ESP_OK ||
        pcnt_channel_set_level_action(ch_b,
            PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE) != ESP_OK) {
        ESP_LOGE(TAG, "%s: channel B setup failed", enc_cfg[idx].label);
        goto fail;
    }

    if (pcnt_unit_enable(s_unit[idx]) != ESP_OK ||
        pcnt_unit_clear_count(s_unit[idx]) != ESP_OK ||
        pcnt_unit_start(s_unit[idx]) != ESP_OK) {
        ESP_LOGE(TAG, "%s: unit enable/start failed", enc_cfg[idx].label);
        goto fail;
    }

    s_total[idx] = 0;
    s_ch_ok[idx] = true;
    ESP_LOGI(TAG, "%s: A=%d B=%d unit ok", enc_cfg[idx].label,
              enc_cfg[idx].a, enc_cfg[idx].b);
    return;

fail:
    s_unit[idx] = NULL;
    s_ch_ok[idx] = false;
    ESP_LOGW(TAG, "%s: disabled (keep going)", enc_cfg[idx].label);
}

// 后台采样: 每 10ms 读一次硬件计数, 用 16-bit 增量恢复读数, 软件累加为连续计数
// 这样即使 PCNT 硬件在 ±32767 回绕, 也能得到正确方向与累计值, 无需 ISR/accum_count
static void encoder_sample_task(void *arg)
{
    int32_t last[MOTOR_COUNT] = { 0 };
    const TickType_t period = pdMS_TO_TICKS(ENC_SAMPLE_MS);
    TickType_t wake = xTaskGetTickCount();
    const float inst_scale = 1000.0f / ENC_SAMPLE_MS;   // 脉冲/秒

    for (int i = 0; i < MOTOR_COUNT; i++) {
        int c = 0;
        if (s_unit[i] && pcnt_unit_get_count(s_unit[i], &c) == ESP_OK) last[i] = c;
    }

    for (;;) {
        vTaskDelayUntil(&wake, period);
        s_samples++;

        if (s_reset_pending) {
            for (int i = 0; i < MOTOR_COUNT; i++) {
                if (s_unit[i]) pcnt_unit_clear_count(s_unit[i]);
                last[i] = 0;
                s_total[i] = 0;
                s_pps[i] = 0.0f;
                s_raw[i] = 0;
            }
            s_reset_pending = false;
        }

        for (int i = 0; i < MOTOR_COUNT; i++) {
            if (!s_unit[i]) continue;
            int c = 0;
            if (pcnt_unit_get_count(s_unit[i], &c) != ESP_OK) {
                s_rd_err++;
                continue;
            }
            s_raw[i] = c;
            // 16-bit 有符号增量: 跨过回绕边界时仍能恢复正确符号与幅度
            const int16_t delta = (int16_t)((int32_t)c - last[i]);
            if (delta > ENC_MAX_DELTA || delta < -ENC_MAX_DELTA) {
                // 超出物理上限: 典型毛刺(干扰把硬件计数跳变几百~几千)。
                // 重设基线到当前值并丢弃本拍, 防止 delta 持续超限导致
                // counts/pps 永久锁死 (raw 已变但 last 停留在旧值)。
                last[i] = (int32_t)c;
                continue;
            }
            last[i] = (int32_t)c;
            // 按该路极性归一化: 轮子正转/前进 -> 正计数, 反转/后退 -> 负计数
            const int32_t n = (int32_t)delta * enc_polarity[i];
            s_total[i] += n;
            const float inst = (float)n * inst_scale;
            s_pps[i] = s_pps[i] * 0.8f + inst * 0.2f;  // 指数平滑
        }
    }
}

esp_err_t encoder_init(void)
{
    if (s_ready) return ESP_OK;

    // 载入 NVS 中保存的标定 PPR (覆盖编译期默认值, 掉电不丢)
    nvs_handle_t h;
    if (nvs_open(ENC_NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        uint32_t ppr = 0;
        if (nvs_get_u32(h, ENC_NVS_KEY, &ppr) == ESP_OK && ppr > 0 && ppr <= 100000) {
            s_ppr = ppr;
            ESP_LOGI(TAG, "PPR loaded from NVS: %u", ppr);
        }
        nvs_close(h);
    }

    for (int i = 0; i < MOTOR_COUNT; i++) {
        encoder_setup_unit(i);
    }

    xTaskCreate(encoder_sample_task, "encoder_sampling", 3072, NULL, 4, NULL);

    s_ready = true;
    ESP_LOGI(TAG, "encoder ready: %d channels, PPR=%u", MOTOR_COUNT, s_ppr);
    return ESP_OK;
}

bool encoder_is_ready(void)
{
    return s_ready;
}

bool encoder_channel_ok(motor_id_t motor)
{
    if (motor >= MOTOR_COUNT) return false;
    return s_ch_ok[motor];
}

void encoder_get_health(uint32_t *samples, uint32_t *rd_err)
{
    if (samples) *samples = s_samples;
    if (rd_err)  *rd_err  = s_rd_err;
}

void encoder_get_raw(int32_t raw[MOTOR_COUNT])
{
    if (!raw) return;
    for (int i = 0; i < MOTOR_COUNT; i++) raw[i] = s_raw[i];
}

void encoder_get_counts(int32_t counts[MOTOR_COUNT])
{
    if (!counts) return;
    for (int i = 0; i < MOTOR_COUNT; i++) counts[i] = s_total[i];
}

void encoder_get_pps(float pps[MOTOR_COUNT])
{
    if (!pps) return;
    for (int i = 0; i < MOTOR_COUNT; i++) pps[i] = s_ready ? s_pps[i] : 0.0f;
}

void encoder_get_rps(float rps[MOTOR_COUNT])
{
    if (!rps) return;
    const float ppr = (s_ppr > 0) ? (float)s_ppr : 1.0f;
    for (int i = 0; i < MOTOR_COUNT; i++) rps[i] = (s_ready ? s_pps[i] : 0.0f) / ppr;
}

void encoder_set_ppr(uint32_t ppr)
{
    if (ppr == 0) return;
    s_ppr = (ppr > 0) ? ppr : s_ppr;
    ESP_LOGI(TAG, "PPR set to %u", s_ppr);
    nvs_handle_t h;
    if (nvs_open(ENC_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u32(h, ENC_NVS_KEY, ppr);
        nvs_commit(h);
        nvs_close(h);
        ESP_LOGI(TAG, "PPR saved to NVS");
    }
}

uint32_t encoder_get_ppr(void)
{
    return s_ppr;
}

void encoder_reset(void)
{
    s_reset_pending = true;
}
