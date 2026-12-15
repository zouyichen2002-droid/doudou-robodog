"""静力学校核: 估算整机重量, 计算站立/小跑/坐姿/握手时每个关节的最大力矩, 和舵机额定值比较.

    python statics.py [gait_cycle.csv]

gait_cycle.csv 由固件单元测试 (firmware/test/test_kinematics.cpp) 导出; 给了就同时做
"固件 C++ 逆解 vs 本文件 Python 逆解" 的一致性对照.
"""
import csv
import math
import sys

from robodog_cad import P, leg_ik

G = 9.81
# 质量清单 (g)
MASS = {
    "DS3218MG x8": 8 * 60, "MG90S x2 + SG90": 2 * 13.4 + 9, "18650 x2 + 支架": 2 * 47 + 15,
    "XIAO Sense + 摄像头": 12, "PCA9685/MPU/降压/LDO/BMS": 70, "OLED+ToF+功放+喇叭+触摸": 25,
    "线材/螺丝/舵盘": 90, "打印件 (robodog_cad 估算)": 300,
}
TOTAL_KG = sum(MASS.values()) / 1000
SERVO_KGCM = 20.0 * 6.0 / 6.8   # DS3218 标称 20 kg·cm@6.8V, 6.0V 供电时按电压线性折算 ≈ 17.6


def torques(foot_x, foot_z, load_n):
    """足端竖直反力 load_n 下, 髋/膝静力矩 (N·m). 只考虑竖直力 (准静态)"""
    t1, t2 = leg_ik(foot_x, foot_z)
    knee_x = P["L1"] * math.sin(t1)
    hip = load_n * abs(foot_x) / 1000          # 髋到足端的水平力臂
    knee = load_n * abs(foot_x - knee_x) / 1000  # 膝到足端的水平力臂
    return hip, knee, math.degrees(t1), math.degrees(t2)


def nm_to_kgcm(t):
    return t / G * 100


def main():
    print(f"整机估重 {TOTAL_KG:.2f} kg")
    for k, v in MASS.items():
        print(f"   {k:28s} {v:6.0f} g")
    W = TOTAL_KG * G
    cases = [
        ("四脚站立 (每脚 1/4 体重)", W / 4, [(0, -105)], 1.0),
        ("对角小跑 (2 脚支撑, 冲击系数 2.0)", W / 2, [(x, -105) for x in range(-30, 31, 5)], 2.0),
        ("坐姿 后腿 (承重 ~35%/腿)", W * 0.35, [(0, -65)], 1.0),
        ("握手 三脚支撑 (最重一条腿 ~45%)", W * 0.45, [(0, -65), (15, -128)], 1.0),
        ("从趴下起立 (4 脚, 加速系数 1.5)", W / 4, [(0, z) for z in range(-60, -106, -5)], 1.5),
    ]
    worst = 0
    print(f"\n舵机能力: DS3218MG @6.0V ≈ {SERVO_KGCM:.1f} kg·cm\n")
    print(f"{'工况':34s} {'髋 kg·cm':>9s} {'膝 kg·cm':>9s} {'安全系数':>8s}")
    for name, load, feet, k in cases:
        h = kn = 0
        for fx, fz in feet:
            th, tk, _, _ = torques(fx, fz, load * k)
            h, kn = max(h, th), max(kn, tk)
        m = max(nm_to_kgcm(h), nm_to_kgcm(kn))
        worst = max(worst, m)
        print(f"{name:34s} {nm_to_kgcm(h):9.2f} {nm_to_kgcm(kn):9.2f} {SERVO_KGCM / m:8.1f}x")
    print(f"\n最坏情况 {worst:.1f} kg·cm, 余量 {SERVO_KGCM / worst:.1f}x (建议 ≥ 1.5x)")
    assert SERVO_KGCM / worst >= 1.5, "舵机余量不足!"

    if len(sys.argv) > 1:
        n = err = 0
        with open(sys.argv[1]) as f:
            for row in csv.DictReader(f):
                t1, t2 = leg_ik(float(row["x"]), float(row["z"]))
                err = max(err, abs(math.degrees(t1) - float(row["hip"])), abs(math.degrees(t2) - float(row["knee"])))
                n += 1
        print(f"\n固件 C++ 逆解 vs Python 逆解: {n} 个采样点, 最大误差 {err:.4f}°")
        assert err < 0.01


if __name__ == "__main__":
    main()
