#include "mahony.h"
#include <math.h>

void mahony_init(mahony_t *f, float kp, float ki)
{
    if (!f) return;
    f->q[0] = 1.0f; f->q[1] = 0.0f; f->q[2] = 0.0f; f->q[3] = 0.0f;
    f->kp = kp;
    f->ki = ki;
    f->fb[0] = f->fb[1] = f->fb[2] = 0.0f;
}

void mahony_update_imu(mahony_t *f,
                       float gx, float gy, float gz,
                       float ax, float ay, float az,
                       float dt)
{
    if (!f || dt <= 0.0f) return;
    const float q0 = f->q[0], q1 = f->q[1], q2 = f->q[2], q3 = f->q[3];

    // 加速度计有效时才做反馈修正 (避免零向量归一化出 NaN)
    if (!(ax == 0.0f && ay == 0.0f && az == 0.0f)) {
        const float an = sqrtf(ax*ax + ay*ay + az*az);
        ax /= an; ay /= an; az /= an;

        // 由当前四元数预估的重力方向 (车体 z 在水平静止时应指向 +1g 反方向)
        const float vx = 2.0f * (q1*q3 - q0*q2);
        const float vy = 2.0f * (q0*q1 + q2*q3);
        const float vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;

        // 测量与预估的叉积误差 (驱动姿态向加速度计参考收敛)
        const float ex = ay*vz - az*vy;
        const float ey = az*vx - ax*vz;
        const float ez = ax*vy - ay*vx;

        if (f->ki > 0.0f) {
            f->fb[0] += f->ki * ex * dt;
            f->fb[1] += f->ki * ey * dt;
            f->fb[2] += f->ki * ez * dt;
        } else {
            f->fb[0] = f->fb[1] = f->fb[2] = 0.0f;   // 防积分饱和
        }
        gx += f->kp * ex + f->fb[0];
        gy += f->kp * ey + f->fb[1];
        gz += f->kp * ez + f->fb[2];
    }

    // 四元数积分 (一阶龙格-库塔)
    gx *= 0.5f * dt;
    gy *= 0.5f * dt;
    gz *= 0.5f * dt;
    f->q[0] = q0 + (-q1*gx - q2*gy - q3*gz);
    f->q[1] = q1 + ( q0*gx + q2*gz - q3*gy);
    f->q[2] = q2 + ( q0*gy - q1*gz + q3*gx);
    f->q[3] = q3 + ( q0*gz + q1*gy - q2*gx);

    // 归一化
    const float qn = sqrtf(f->q[0]*f->q[0] + f->q[1]*f->q[1] +
                           f->q[2]*f->q[2] + f->q[3]*f->q[3]);
    f->q[0] /= qn; f->q[1] /= qn; f->q[2] /= qn; f->q[3] /= qn;
}

void mahony_get_euler(const mahony_t *f,
                      float *roll, float *pitch, float *yaw)
{
    if (!f) return;
    const float q0 = f->q[0], q1 = f->q[1], q2 = f->q[2], q3 = f->q[3];
    if (roll)  *roll  = atan2f(q0*q1 + q2*q3, 0.5f - q1*q1 - q2*q2);
    if (pitch) *pitch = asinf(-2.0f * (q1*q3 - q0*q2));
    if (yaw)   *yaw   = atan2f(q1*q2 + q0*q3, 0.5f - q2*q2 - q3*q3);
}
