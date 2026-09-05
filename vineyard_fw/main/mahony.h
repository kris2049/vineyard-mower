#ifndef MAHONY_H
#define MAHONY_H

/**
 * Mahony 互补滤波 (四元数版), 自包含纯数学模块, 无任何框架依赖。
 *
 * 算法来源: R. Mahony 的非线性互补滤波, 及 S. Madgwick 发布的参考实现
 * (arduino-libraries/MahonyAHRS, MIT)。本文件为独立整理实现。
 *
 * 约定:
 *   - 输入为"车体系 (x前 y左 z上)"校准后的数据;
 *   - 陀螺角速度单位 rad/s, 加速度单位 g (静止水平时 az≈+1);
 *   - 输出单位四元数 q=[w,x,y,z] 与欧拉角 (弧度, 绕 x/y/z 的 roll/pitch/yaw)。
 *
 * 典型增益: kp=0.5~2.0 (收敛速度), ki=0 (已做静态零偏校准时可置 0,
 * 需要在线估计陀螺零偏时给 0.05~0.2)。
 */

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float q[4];   // 四元数 [w, x, y, z], 初始 [1,0,0,0]
    float kp;     // 比例增益 (1/s)
    float ki;     // 积分增益 (1/s)
    float fb[3];  // 积分反馈状态 (零偏在线估计)
} mahony_t;

/** 初始化滤波器: kp/ki 如上注释; 四元数重置为单位四元数 */
void mahony_init(mahony_t *f, float kp, float ki);

/**
 * 单步更新 (6 轴, 无磁力计)。
 * @param f    滤波器
 * @param gx gy gz  车体系陀螺 (rad/s, 已减零偏)
 * @param ax ay az  车体系加速度 (g, 已校准)
 * @param dt        两次更新间隔 (s), 用真实时间差
 */
void mahony_update_imu(mahony_t *f,
                       float gx, float gy, float gz,
                       float ax, float ay, float az,
                       float dt);

/** 由四元数解算欧拉角 (弧度)。yaw 无磁力计会漂移, 仅作参考 */
void mahony_get_euler(const mahony_t *f,
                      float *roll, float *pitch, float *yaw);

#ifdef __cplusplus
}
#endif

#endif // MAHONY_H
