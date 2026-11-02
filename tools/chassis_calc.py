#!/usr/bin/env python3
"""
底盘参数核算: 速度、牵引力/扭矩需求、4040/2020 切割清单。

用法示例:
  python3 tools/chassis_calc.py --motor-rpm 80 --torque-nm 12.88 --mass 30
  python3 tools/chassis_calc.py --wheel-d 150 --mass 8 --crr 0.12

说明:
  - 扭矩为每只电机额定输出扭矩(减速箱后), 单位 N·m;
  - Crr 为草地向滚动阻力系数, 0.08~0.15 常用, 割草刀盘阻力另算;
  - 安全系数默认 1.5, 用于加速、坡度与草阻余量。
"""

import argparse
import math


def main() -> None:
    p = argparse.ArgumentParser(description="Vineyard 底盘参数核算")
    p.add_argument("--wheel-d", type=float, default=125.0, help="轮径 mm (默认125)")
    p.add_argument("--mass", type=float, default=30.0, help="整车目标质量 kg (默认30)")
    p.add_argument("--crr", type=float, default=0.12, help="草地向滚动阻力系数 (默认0.12)")
    p.add_argument("--motor-rpm", type=float, default=80.0, help="电机额定输出转速 rpm")
    p.add_argument("--torque-nm", type=float, default=12.88,
                   help="每只电机额定扭矩 N·m (默认 12.88)")
    p.add_argument("--safety", type=float, default=1.5, help="扭矩安全系数 (默认1.5)")
    p.add_argument("--wheelbase", type=float, default=500.0, help="轴距 mm")
    p.add_argument("--track", type=float, default=440.0, help="轮距 mm")
    p.add_argument("--frame-w", type=float, default=380.0, help="主框外形宽 mm")
    p.add_argument("--frame-l", type=float, default=700.0, help="主框外形长 mm")
    a = p.parse_args()

    d_m = a.wheel_d / 1000.0
    r_m = d_m / 2.0
    speed = math.pi * d_m * a.motor_rpm / 60.0

    force = a.mass * 9.80665 * a.crr
    req_total_torque = force * r_m * a.safety
    req_per_wheel = req_total_torque / 4.0
    req_kgfcm = req_per_wheel / 0.0980665

    print(f"轮径 {a.wheel_d:.0f} mm, 电机 {a.motor_rpm:.0f} rpm -> 满速 {speed:.2f} m/s")
    print(f"整车 {a.mass:.1f} kg, Crr {a.crr:.2f} -> 推进力需求 {force:.1f} N")
    print(f"每轮扭矩需求: {req_per_wheel:.3f} N·m = {req_kgfcm:.1f} kgf·cm "
          f"(含 {a.safety:.1f}x 安全系数)")

    if a.torque_nm is not None:
        avail = a.torque_nm
        margin = avail / req_per_wheel if req_per_wheel > 0 else float("inf")
        verdict = "够用" if margin >= 1.0 else "不足"
        print(f"电机额定 {a.torque_nm:.2f} N·m/轮 ({a.torque_nm/0.0980665:.0f} kgf·cm) "
              f"-> 余量 {margin:.2f}x [{verdict}]")
        if margin < 1.0:
            print(f"  至少需要约 {req_per_wheel:.2f} N·m/轮的电机（当前 {a.torque_nm:.2f}）")
        elif margin > 3.0:
            print("  动力远超轮胎附着力: 必须做电流限制/软启动, 防止空转与堵转过流")

    side = a.frame_l
    cross = a.frame_w - 80.0  # 4040 两侧梁各 40mm
    deck_cross = 300.0 - 40.0  # 2020 平台外宽 300, 两纵梁各 20mm
    print("\n切割清单 (v0.2 基线公式):")
    print(f"  4040 侧梁: {side:.0f} mm x 2")
    print(f"  4040 横梁: {cross:.0f} mm x 5  (端梁2 + 轴位2 + 电池托梁1)")
    print(f"  2020 平台纵梁: {side - 80:.0f} mm x 2")
    print(f"  2020 平台横梁: {deck_cross:.0f} mm x 2")
    print("  2020 立柱: 50 mm x 4")
    print(f"  轴距 {a.wheelbase:.0f} mm / 轮距 {a.track:.0f} mm / 主框 {a.frame_w:.0f}x{a.frame_l:.0f} mm")


if __name__ == "__main__":
    main()
