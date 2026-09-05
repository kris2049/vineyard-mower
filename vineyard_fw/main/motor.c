#include "motor.h"
#include "esp_log.h"
#include <stdbool.h>

static const char *TAG = "motor";

typedef struct {
    gpio_num_t pwm;
    gpio_num_t in1;
    gpio_num_t in2;
    ledc_channel_t ledc_ch;
    // 每路电机的物理方向修正标志, 由实车运动测试校准得出, 与左右侧无必然关系。
    // true=该路正转指令需翻转 GPIO 方向, 修改前必须重新实测前进/后退/原地左右转。
    bool inverted;
} motor_pin_t;

// FL=通道B, RL=通道A, FR=通道C, RR=通道D
// 实测校准的 inverted: FL=true, RL=false, FR=true, RR=false
static const motor_pin_t motor_pins[MOTOR_COUNT] = {
    [MOTOR_FL] = { .pwm = MOTOR_FL_PWM, .in1 = MOTOR_FL_IN1, .in2 = MOTOR_FL_IN2, .ledc_ch = LEDC_CHANNEL_0, .inverted = true  },
    [MOTOR_RL] = { .pwm = MOTOR_RL_PWM, .in1 = MOTOR_RL_IN1, .in2 = MOTOR_RL_IN2, .ledc_ch = LEDC_CHANNEL_1, .inverted = false },
    [MOTOR_FR] = { .pwm = MOTOR_FR_PWM, .in1 = MOTOR_FR_IN1, .in2 = MOTOR_FR_IN2, .ledc_ch = LEDC_CHANNEL_2, .inverted = true  },
    [MOTOR_RR] = { .pwm = MOTOR_RR_PWM, .in1 = MOTOR_RR_IN1, .in2 = MOTOR_RR_IN2, .ledc_ch = LEDC_CHANNEL_3, .inverted = false },
};

esp_err_t motor_init(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = MOTOR_PWM_RES,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = MOTOR_PWM_FREQ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    for (int i = 0; i < MOTOR_COUNT; i++) {
        ledc_channel_config_t ch_cfg = {
            .gpio_num   = motor_pins[i].pwm,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel    = motor_pins[i].ledc_ch,
            .timer_sel  = LEDC_TIMER_0,
            .duty       = 0,
            .hpoint     = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));

        gpio_config_t io_cfg = {
            .pin_bit_mask = (1ULL << motor_pins[i].in1) | (1ULL << motor_pins[i].in2),
            .mode         = GPIO_MODE_OUTPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        ESP_ERROR_CHECK(gpio_config(&io_cfg));
        gpio_set_level(motor_pins[i].in1, 0);
        gpio_set_level(motor_pins[i].in2, 0);
    }

    gpio_config_t stby_cfg = {
        .pin_bit_mask = (1ULL << MOTOR_STBY),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&stby_cfg));
    gpio_set_level(MOTOR_STBY, 0);

    ESP_LOGI(TAG, "4ch driver ready (PWM %ld Hz), inverted: FL=true RL=false FR=true RR=false", MOTOR_PWM_FREQ);
    return ESP_OK;
}

void motor_set(motor_id_t motor, int16_t duty)
{
    if (motor >= MOTOR_COUNT) return;
    if (duty > MOTOR_PWM_MAX)  duty = MOTOR_PWM_MAX;
    if (duty < -MOTOR_PWM_MAX) duty = -MOTOR_PWM_MAX;

    const motor_pin_t *p = &motor_pins[motor];

    // 按实测校准的 per-channel 标志修正逻辑方向
    if (p->inverted) duty = -duty;

    if (duty > 0) {
        gpio_set_level(p->in1, 1);
        gpio_set_level(p->in2, 0);
    } else if (duty < 0) {
        gpio_set_level(p->in1, 0);
        gpio_set_level(p->in2, 1);
    } else {
        gpio_set_level(p->in1, 0);
        gpio_set_level(p->in2, 0);
    }

    ledc_set_duty(LEDC_LOW_SPEED_MODE, p->ledc_ch, (uint32_t)(duty < 0 ? -duty : duty));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, p->ledc_ch);
}

void motor_set_all(int16_t fl, int16_t rl, int16_t fr, int16_t rr)
{
    motor_set(MOTOR_FL, fl);
    motor_set(MOTOR_RL, rl);
    motor_set(MOTOR_FR, fr);
    motor_set(MOTOR_RR, rr);
}

void motor_stop(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) motor_set((motor_id_t)i, 0);
}

void motor_enable(void)
{
    gpio_set_level(MOTOR_STBY, 1);
    ESP_LOGI(TAG, "STBY=HIGH");
}

void motor_disable(void)
{
    gpio_set_level(MOTOR_STBY, 0);
    ESP_LOGI(TAG, "STBY=LOW");
}
