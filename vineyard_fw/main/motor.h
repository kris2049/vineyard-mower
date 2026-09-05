#ifndef MOTOR_H
#define MOTOR_H

#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================
// GPIO 引脚定义 (四路驱动板, 单板四通道 A/B/C/D)
// ============================================================
// --- 通道 A: 左后轮 ---
#define MOTOR_RL_PWM       GPIO_NUM_7
#define MOTOR_RL_IN1       GPIO_NUM_5
#define MOTOR_RL_IN2       GPIO_NUM_6

// --- 通道 B: 左前轮 ---
#define MOTOR_FL_PWM       GPIO_NUM_10
#define MOTOR_FL_IN1       GPIO_NUM_8
#define MOTOR_FL_IN2       GPIO_NUM_9

// --- 通道 C: 右前轮 ---
#define MOTOR_FR_PWM       GPIO_NUM_13
#define MOTOR_FR_IN1       GPIO_NUM_11
#define MOTOR_FR_IN2       GPIO_NUM_12

// --- 通道 D: 右后轮 ---
#define MOTOR_RR_PWM       GPIO_NUM_16
#define MOTOR_RR_IN1       GPIO_NUM_14
#define MOTOR_RR_IN2       GPIO_NUM_15

// --- 共用使能 ---
#define MOTOR_STBY         GPIO_NUM_4

// ============================================================
// PWM 配置
// ============================================================
#define MOTOR_PWM_FREQ     20000
#define MOTOR_PWM_RES      LEDC_TIMER_10_BIT
#define MOTOR_PWM_MAX      1023

// ============================================================
// 电机编号
// ============================================================
typedef enum {
    MOTOR_FL = 0,   // 左前 (通道B)
    MOTOR_RL = 1,   // 左后 (通道A)
    MOTOR_FR = 2,   // 右前 (通道C)
    MOTOR_RR = 3,   // 右后 (通道D)
    MOTOR_COUNT
} motor_id_t;

esp_err_t motor_init(void);
void motor_set(motor_id_t motor, int16_t duty);
void motor_set_all(int16_t fl, int16_t rl, int16_t fr, int16_t rr);
void motor_stop(void);
void motor_enable(void);
void motor_disable(void);

#ifdef __cplusplus
}
#endif

#endif // MOTOR_H
