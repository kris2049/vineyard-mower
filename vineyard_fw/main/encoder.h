#ifndef ENCODER_H
#define ENCODER_H

#include "motor.h"
#include "esp_err.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================
// 编码器 GPIO 定义 (正交 A/B, 接四路驱动板 E# 排针)
// ============================================================
// 注意: 这里是"期望"的 轮子->GPIO 映射, 与 motor_id_t 顺序一致。
// 驱动板 E1~E4 插口 与 物理轮子 的对应关系尚未实测确认,
// 需通过"手转某个轮子看哪个 count 在动"标定后, 再修正下面宏。
// ---- 左前 FL ----
#define ENC_FL_A       GPIO_NUM_1
#define ENC_FL_B       GPIO_NUM_2
// ---- 左后 RL ----
#define ENC_RL_A       GPIO_NUM_3
#define ENC_RL_B       GPIO_NUM_38
// ---- 右前 FR ----
// ⚠️ ESP32-S3 的 OPI(Octal) flash 占用 GPIO 26~37, 这些引脚不能做编码器输入。
//    - 右前 FR 原接 35/36 → flash 失联, 启动 ~1.2s 后 TG1WDT_SYS_RST 并 OTA 回滚,
//      已改接空闲 GPIO 41/42 (需同步改物理走线)。
//    - 左后 RL 原 A 相接 37 (同为 flash 引脚) → 始终读不到脉冲, 已改接 GPIO 3。
//    - 38/39/40 实测可用, 41/42 空闲可用。
#define ENC_FR_A       GPIO_NUM_41
#define ENC_FR_B       GPIO_NUM_42
// ---- 右后 RR ----
#define ENC_RR_A       GPIO_NUM_39
#define ENC_RR_B       GPIO_NUM_40

// PPR (轮子每转脉冲数) = 编码器分辨率 13 (线) * 减速比 20 = 260
// 源自电机规格: 13线霍尔编码器 + 减速比 1:20
#define ENCODER_DEFAULT_PPR   260

esp_err_t encoder_init(void);

// 仅在 encoder_init() 成功执行并创建采样任务后返回 true
bool encoder_is_ready(void);

// 单个通道是否成功初始化 (true=正常, false=该路初始化失败)
// 常见失败原因: 引脚被 OPI(Octal) flash 占用(26~37 不可用)、接线错误、跳线未插。
// 前端据此把该路标成"未就绪", 而不是被误读成静止 count=0。
bool encoder_channel_ok(motor_id_t motor);

/** 健康统计: samples=采样任务累计执行次数, rd_err=读取失败次数 (诊断冻结用) */
void encoder_get_health(uint32_t *samples, uint32_t *rd_err);

/** 每路最近一次读到的原始 PCNT 计数 (诊断: 轮子在转但 s_total 不动时用) */
void encoder_get_raw(int32_t raw[MOTOR_COUNT]);

// counts[i] 按 motor_id_t 顺序: FL, RL, FR, RR
// 返回自启动/上次 reset 以来的累计正交脉冲数。
// 已按 enc_polarity 归一化: 小车前进(up)/轮子正转 = 正, 后退/反转 = 负。
void encoder_get_counts(int32_t counts[MOTOR_COUNT]);

// 每轮每秒脉冲数 (由 100Hz 采样平滑得到, 已过滤抖动)
void encoder_get_pps(float pps[MOTOR_COUNT]);

// 每轮每秒转数 = pps / PPR
void encoder_get_rps(float rps[MOTOR_COUNT]);

// 运行时校准 PPR (实时生效并写入 NVS, 掉电不丢; 也可直接改宏后重刷)
void     encoder_set_ppr(uint32_t ppr);
uint32_t encoder_get_ppr(void);

// 将计数归零 (仅用于标定/重置)
void encoder_reset(void);

#ifdef __cplusplus
}
#endif

#endif // ENCODER_H
