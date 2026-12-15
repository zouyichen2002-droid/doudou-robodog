"""
豆豆 (DouDou) 机器小狗 —— 参数化机械模型 (CAD-as-code)

坐标系: X 向前, Y 向左, Z 向上, 单位 mm。原点 = 机身中心、髋关节轴所在高度。
运行:  python robodog_cad.py            -> 导出 stl/*.stl (已摆好打印方向) + renders/*.png
      python robodog_cad.py --check    -> 只做腿部扫掠碰撞检查

改尺寸只需要改下面的 P 字典 (尤其是舵机实测尺寸)，重新运行即可。
依赖: pip install manifold3d trimesh numpy matplotlib
"""
import math
import os
import sys

import numpy as np
from manifold3d import Manifold as M

SEG = 48  # 圆的分段数

HERE = os.path.dirname(os.path.abspath(__file__))

# ----------------------------------------------------------------------------
# 参数 (请用卡尺实测你的舵机后修改!)
# ----------------------------------------------------------------------------
P = dict(
    # 腿 (与固件 config.h 中 L1/L2 必须一致)
    L1=70.0,            # 大腿: 髋轴 -> 膝轴
    L2=75.0,            # 小腿: 膝轴 -> 足端球心
    hip_x=75.0,         # 前/后髋轴距机身中心的 X 距离
    # 机身脊梁 (中央窄壳体, 装电池和电路)
    body_len=200.0, spine_half_w=26.0, body_z0=-22.0, body_z1=40.0,
    wall=3.0, floor=3.0, corner_r=8.0,
    # 标准舵机 (DS3218MG / MG996R 外形), "高度"方向 = 输出轴方向
    s_L=40.5, s_W=20.2, s_H=38.0,   # 长 / 宽 / 底面到顶面
    s_tab_z=28.0,                   # 底面 -> 安装耳下表面
    s_tab_len=54.5, s_hole_l=49.5, s_hole_w=10.0,
    s_shaft_off=10.2,               # 输出轴中心距最近端面
    horn_stack=5.0,                 # 舵机顶面 -> 连杆内表面 (铝圆盘舵盘厚度+间隙)
    horn_pcd=16.0, horn_hole=3.2,   # 25T 铝合金圆盘舵盘: 4 x M3 孔所在圆直径
    # 微型舵机 (MG90S / SG90)
    m_L=22.8, m_W=12.2, m_H=22.7, m_tab_z=15.9, m_hole_l=27.8, m_shaft_off=5.9,
    # 连杆板厚
    plate_t=5.0,
    clr=0.3,            # 打印配合间隙
)
P["shoulder_out"] = P["spine_half_w"] + P["s_tab_z"]          # 肩座外表面 y (=舵机安装耳贴合面)
P["thigh_y0"] = P["spine_half_w"] + P["s_H"] + P["horn_stack"]  # 大腿板内表面 y
P["knee_srv_y0"] = P["thigh_y0"] + P["plate_t"] - P["s_tab_z"]  # 膝舵机底面 y
P["shin_y0"] = P["knee_srv_y0"] + P["s_H"] + P["horn_stack"]   # 小腿板内表面 y
P["foot_y"] = P["shin_y0"] + P["plate_t"] / 2


# ----------------------------------------------------------------------------
# 几何小工具
# ----------------------------------------------------------------------------
def sph(r):
    return M.sphere(r, SEG)


def box(x0, x1, y0, y1, z0, z1):
    return M.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl_z(r, z0, z1, x=0.0, y=0.0):
    return M.cylinder(z1 - z0, r, quality=SEG).translate([x, y, z0])


def cyl_y(r, y0, y1, x=0.0, z=0.0):
    return M.cylinder(y1 - y0, r, quality=SEG).rotate([-90, 0, 0]).translate([x, y0, z])


def cyl_x(r, x0, x1, y=0.0, z=0.0):
    return M.cylinder(x1 - x0, r, quality=SEG).rotate([0, 90, 0]).translate([x0, y, z])


def rbox_z(x0, x1, y0, y1, z0, z1, r):
    """XY 圆角矩形, 沿 Z 拉伸"""
    r = min(r, (x1 - x0) / 2 - 1e-3, (y1 - y0) / 2 - 1e-3)
    cs = [cyl_z(r, z0, z1, x, y) for x in (x0 + r, x1 - r) for y in (y0 + r, y1 - r)]
    return M.batch_hull(cs)


def rbox_y(x0, x1, y0, y1, z0, z1, r):
    """XZ 圆角矩形, 沿 Y 拉伸 (用于腿部连杆板)"""
    r = min(r, (x1 - x0) / 2 - 1e-3, (z1 - z0) / 2 - 1e-3)
    cs = [cyl_y(r, y0, y1, x, z) for x in (x0 + r, x1 - r) for z in (z0 + r, z1 - r)]
    return M.batch_hull(cs)


def union(parts):
    parts = [p for p in parts if p is not None]
    return M.batch_boolean(parts, mf_add()) if len(parts) > 1 else parts[0]


def mf_add():
    import manifold3d
    return manifold3d.OpType.Add


def horn_holes(y0, y1, cx=0.0, cz=0.0, center_r=4.2):
    """圆盘舵盘安装孔 (轴线沿 Y): 中心孔 + 4 个 M3"""
    hs = [cyl_y(center_r, y0, y1, cx, cz)]
    rr = P["horn_pcd"] / 2
    for k in range(4):
        a = math.radians(45 + 90 * k)
        hs.append(cyl_y(P["horn_hole"] / 2, y0, y1, cx + rr * math.cos(a), cz + rr * math.sin(a)))
    return union(hs)


# ----------------------------------------------------------------------------
# 舵机占位体 (只用于装配渲染和碰撞检查, 不打印)
# 轴线沿 +Y, 输出轴中心在 (0, 0, 0) 处的 "顶面", 机体长轴沿 dir_axis
# ----------------------------------------------------------------------------
def std_servo_dummy():
    """标准舵机: 长轴沿 +Z (轴在下端), 底面 y=0, 顶面 y=s_H, 轴心 x=0,z=0"""
    L, W, H, off = P["s_L"], P["s_W"], P["s_H"], P["s_shaft_off"]
    body = box(-W / 2, W / 2, 0, H, -off, L - off)
    tz = P["s_tab_z"]
    tab_c = (L - 2 * off) / 2
    tabs = box(-W / 2, W / 2, tz, tz + 2.5, tab_c - P["s_tab_len"] / 2, tab_c + P["s_tab_len"] / 2)
    spline = cyl_y(3.0, H, H + 4)
    horn = cyl_y(11.0, H + 1, H + P["horn_stack"])
    return union([body, tabs, spline, horn])


def micro_servo_dummy():
    L, W, H, off = P["m_L"], P["m_W"], P["m_H"], P["m_shaft_off"]
    body = box(-W / 2, W / 2, 0, H, -off, L - off)
    tz = P["m_tab_z"]
    c = (L - 2 * off) / 2
    tabs = box(-W / 2, W / 2, tz, tz + 2.0, c - 16.2, c + 16.2)
    return union([body, tabs, cyl_y(2.4, H, H + 4)])


# ----------------------------------------------------------------------------
# 1. 机身 (脊梁 + 四个肩座, 一体打印)
# ----------------------------------------------------------------------------
def chassis():
    hw, z0, z1, w = P["spine_half_w"], P["body_z0"], P["body_z1"], P["wall"]
    hl = P["body_len"] / 2
    outer = rbox_z(-hl, hl, -hw, hw, z0, z1, P["corner_r"])
    inner = rbox_z(-hl + w, hl - w, -hw + w, hw - w, z0 + P["floor"], z1 + 1, P["corner_r"] - w)
    shell = outer - inner

    L, W, off, c = P["s_L"], P["s_W"], P["s_shaft_off"], P["clr"]
    so = P["shoulder_out"]
    adds, cuts = [shell], []
    for hx in (P["hip_x"], -P["hip_x"]):
        for s in (1, -1):
            # 肩座: 舵机竖装, 输出轴在下端 (z=0), 机体向上
            blk = rbox_y(hx - 17, hx + 17, 0, 1, -20, z1, 4)
            blk = blk.scale([1, so - hw + 1, 1]).translate([0, hw - 1, 0])
            cav = box(hx - W / 2 - c, hx + W / 2 + c, hw, so + 1, -off - c, L - off + c)
            tab_c = (L - 2 * off) / 2
            holes = [cyl_y(1.3, so - 14, so + 1, hx + dx, tab_c + dz)
                     for dx in (-P["s_hole_w"] / 2, P["s_hole_w"] / 2)
                     for dz in (-P["s_hole_l"] / 2, P["s_hole_l"] / 2)]
            # 舵机线槽: 从舵机末端穿进机身内部
            wire = box(hx - 4, hx + 4, hw - w - 1, hw + 9, L - off - 6, L - off + c + 4)
            if s < 0:
                blk = blk.mirror([0, 1, 0])
                cav = cav.mirror([0, 1, 0])
                holes = [h.mirror([0, 1, 0]) for h in holes]
                wire = wire.mirror([0, 1, 0])
            adds.append(blk)
            cuts += [cav, wire] + holes

    # 盖板螺丝柱 M3 自攻
    bx, by = hl - 11, hw - 9
    for x in (bx, -bx):
        for y in (by, -by):
            adds.append(cyl_z(4.0, z0, z1 - 3.5, x, y))
            cuts.append(cyl_z(1.3, z0 + 4, z1, x, y))
    # 电池魔术贴扎带槽
    for x in (-28, 28):
        cuts.append(box(x - 1.6, x + 1.6, -13, 13, z0 - 1, z0 + P["floor"] + 1))
    # 底部散热孔
    for x in np.arange(-70, 71, 10):
        if abs(abs(x) - 28) < 6:
            continue
        cuts.append(box(x - 1.5, x + 1.5, -8, 8, z0 - 1, z0 + P["floor"] + 1))
    # 后壁: 船型开关 KCD1 (19x13) + 平衡充电线孔
    cuts.append(box(-hl - 1, -hl + w + 1, -9.6, 9.6, 14, 27.2))
    cuts.append(cyl_x(5.0, -hl - 1, -hl + w + 1, 0, -2))
    body = union(adds) - union(cuts)
    return body


# ----------------------------------------------------------------------------
# 2. 顶盖 (带颈部水平舵机、尾巴舵机安装口, 电路板铜柱)
# ----------------------------------------------------------------------------
NECK_X = 86.0   # 颈部水平(pan)舵机轴 X
TAIL_X = -86.0


def micro_cutout(shaft_x, toward, z0, z1):
    """微型舵机竖装开口 + 两个安装孔. toward=+1 表示轴靠近 +X 端"""
    L, W, off, c = P["m_L"], P["m_W"], P["m_shaft_off"], P["clr"]
    if toward > 0:
        xa, xb = shaft_x - (L - off), shaft_x + off
    else:
        xa, xb = shaft_x - off, shaft_x + (L - off)
    cx = (xa + xb) / 2
    cut = box(xa - c, xb + c, -W / 2 - c, W / 2 + c, z0, z1)
    holes = [cyl_z(1.0, z0, z1, cx + d, 0) for d in (-P["m_hole_l"] / 2, P["m_hole_l"] / 2)]
    return union([cut] + holes)


def lid():
    hw, z1, w = P["spine_half_w"], P["body_z1"], P["wall"]
    hl = P["body_len"] / 2
    t = 3.0
    plate = rbox_z(-hl, hl, -hw, hw, z1, z1 + t, P["corner_r"])
    lip_o = rbox_z(-hl + w + 0.3, hl - w - 0.3, -hw + w + 0.3, hw - w - 0.3, z1 - 3, z1, P["corner_r"] - w)
    lip_i = rbox_z(-hl + w + 1.9, hl - w - 1.9, -hw + w + 1.9, hw - w - 1.9, z1 - 4, z1 + 0.01, 3)
    body = plate + (lip_o - lip_i)
    adds = [body]
    # PCA9685 板铜柱 (孔距 56 x 19), MPU6050 (GY-521) 两孔 15.24
    for x in (-28, 28):
        for y in (-9.5, 9.5):
            adds.append(cyl_z(3.0, z1 - 8, z1, x - 15, y))
    for y in (-7.62, 7.62):
        adds.append(cyl_z(3.0, z1 - 6, z1, 40, y))
    body = union(adds)
    cuts = []
    bx, by = hl - 11, hw - 9
    for x in (bx, -bx):
        for y in (by, -by):
            cuts.append(cyl_z(1.7, z1 - 5, z1 + t + 1, x, y))
            cuts.append(cyl_z(3.1, z1 + t - 1.6, z1 + t + 1, x, y))   # 沉头
    for x in (-28, 28):
        for y in (-9.5, 9.5):
            cuts.append(cyl_z(1.1, z1 - 9, z1 - 1, x - 15, y))
    for y in (-7.62, 7.62):
        cuts.append(cyl_z(1.1, z1 - 7, z1 - 1, 40, y))
    cuts.append(micro_cutout(NECK_X, +1, z1 - 5, z1 + t + 1))
    cuts.append(micro_cutout(TAIL_X, -1, z1 - 5, z1 + t + 1))
    cuts.append(cyl_z(5.5, z1 - 5, z1 + t + 1, 58, 0))       # 颈部线缆孔
    return body - union(cuts)


# ----------------------------------------------------------------------------
# 3. 大腿 (局部坐标: 髋轴在原点, 大腿沿 -Z, 板厚 y∈[0,t])
#    膝舵机从外侧插入, 安装耳压在大腿外表面, 输出轴朝外
# ----------------------------------------------------------------------------
def thigh():
    t, L1 = P["plate_t"], P["L1"]
    L, W, off, c = P["s_L"], P["s_W"], P["s_shaft_off"], P["clr"]
    zk = -L1
    za, zb = zk - off, zk + (L - off)            # 舵机机体 z 范围 (轴在下端)
    zc = (za + zb) / 2
    hub = cyl_y(16, 0, t)
    frame = rbox_y(-15, 15, 0, t, zc - 31, zc + 31, 5)
    plate = M.batch_hull([hub, frame])
    rib = box(-4, 4, t, t + 4, zc + 31, -16)        # 外侧加强筋 (轮毂 -> 舵机框)
    cut = box(-W / 2 - c, W / 2 + c, -1, t + 1, za - c, zb + c)
    holes = [cyl_y(1.3, -1, t + 1, dx, zc + dz)
             for dx in (-P["s_hole_w"] / 2, P["s_hole_w"] / 2)
             for dz in (-P["s_hole_l"] / 2, P["s_hole_l"] / 2)]
    light = box(-9, -5, -1, t + 1, zb - 4, -20) + box(5, 9, -1, t + 1, zb - 4, -20)
    return (plate + rib) - union([cut, horn_holes(-1, t + 1)] + holes + [light])


# ----------------------------------------------------------------------------
# 4. 小腿 (局部: 膝轴在原点, 沿 -Z, 板厚 y∈[0,t]), 末端球形足
# ----------------------------------------------------------------------------
def shin():
    t, L2 = P["plate_t"], P["L2"]
    hub = cyl_y(14, 0, t)
    mid = cyl_y(7, 0, t, 0, -L2 + 14)
    link = M.batch_hull([hub, mid])
    foot = sph(9.0).translate([0, t / 2, -L2])
    neck = M.batch_hull([mid, cyl_y(5, -1.5, t + 1.5, 0, -L2 + 4)])
    light = M.batch_hull([cyl_y(3.5, -1, t + 1, 0, -22), cyl_y(2.5, -1, t + 1, 0, -L2 + 22)])
    return union([link, foot, neck]) - union([horn_holes(-1, t + 1), light])


def foot_cap():
    """TPU 95A 打印的防滑脚套, 套在 r=9 球足上"""
    outer = sph(11.5)
    inner = sph(9.15)
    keep = box(-20, 20, -20, 20, -20, 3.0)       # 保留下半球 + 3mm 包覆
    slot = box(-3.2, 3.2, -20, 20, -4, 20)       # 给小腿板留的开口
    return ((outer - inner) ^ keep) - slot


# ----------------------------------------------------------------------------
# 5. 颈部支架 (装在水平舵机舵盘上, 夹持俯仰舵机), 头壳, 尾巴
# ----------------------------------------------------------------------------
NECK_BASE_Z = P["body_z1"] + 3.0 + (P["m_H"] - P["m_tab_z"]) + 2.5   # 水平舵机舵盘上表面
TILT_Z_LOCAL = 3.0 + P["m_L"] - P["m_shaft_off"]                      # 俯仰轴相对支架底面
TILT_UP_Y = 12.0                                                      # 舵机侧立板内表面 y


def neck_bracket():
    base = rbox_z(-14, 14, -16, 16, 0, 3, 3)
    up_s = box(-9, 9, TILT_UP_Y, TILT_UP_Y + 3, 0, TILT_Z_LOCAL + 8)
    up_p = box(-6, 6, -TILT_UP_Y - 3, -TILT_UP_Y, 0, TILT_Z_LOCAL + 6)
    pivot = cyl_y(6, -TILT_UP_Y - 3, -TILT_UP_Y, 0, TILT_Z_LOCAL)
    gus = [box(-9, 9, TILT_UP_Y - 3, TILT_UP_Y, 0, 8), box(-6, 6, -TILT_UP_Y, -TILT_UP_Y + 3, 0, 8)]
    body = union([base, up_s, up_p, pivot] + gus)
    # 俯仰舵机: 长轴竖直, 轴在上端, 安装耳压在立板外表面 (y = TILT_UP_Y+3)
    L, W, off, c = P["m_L"], P["m_W"], P["m_shaft_off"], P["clr"]
    za, zb = TILT_Z_LOCAL - (L - off), TILT_Z_LOCAL + off
    cut = box(-W / 2 - c, W / 2 + c, TILT_UP_Y - 4, TILT_UP_Y + 4, za - c, zb + c)
    zc = (za + zb) / 2
    holes = [cyl_y(1.0, TILT_UP_Y - 1, TILT_UP_Y + 4, 0, zc + d) for d in (-P["m_hole_l"] / 2, P["m_hole_l"] / 2)]
    cuts = [cut, cyl_y(1.6, -TILT_UP_Y - 4, -TILT_UP_Y + 1, 0, TILT_Z_LOCAL),
            cyl_z(1.2, -1, 4), cyl_z(0.9, -1, 4, 7, 0), cyl_z(0.9, -1, 4, -7, 0)]
    return body - union(cuts + holes)


HEAD = dict(x0=-24, x1=46, hw=32, z0=-30, z1=28, wall=2.4)   # 头部局部坐标, 原点 = 俯仰轴


def head_shell():
    h = HEAD
    outer = M.batch_hull([sph(10).translate([x, y, z])
                          for x in (h["x0"] + 10, h["x1"] - 10)
                          for y in (-h["hw"] + 10, h["hw"] - 10)
                          for z in (h["z0"] + 10, h["z1"] - 10)])
    w = h["wall"]
    inner = M.batch_hull([sph(10 - w).translate([x, y, z])
                          for x in (h["x0"] + 10, h["x1"] - 10)
                          for y in (-h["hw"] + 10, h["hw"] - 10)
                          for z in (h["z0"] + 10, h["z1"] - 10)])
    shell = outer - inner
    shell = shell - box(-100, 100, -100, 100, -100, h["z0"] + 6)     # 底部开口 (装底板)
    # 耳朵
    ears = []
    for s in (1, -1):
        e = M.batch_hull([box(-12, 4, s * 18 - 7, s * 18 + 7, h["z1"] - 6, h["z1"] - 4),
                          sph(2.5).translate([-10, s * 22, h["z1"] + 16])])
        ears.append(e)
    shell = union([shell] + ears)
    # 舵盘安装板 (俯仰舵机舵盘在 +Y 侧) + 枢轴座 (-Y 侧, M3)
    yh = TILT_UP_Y + 3 + (P["m_H"] - P["m_tab_z"]) + 3.0
    mount = rbox_y(-9, 9, yh, h["hw"] - 1, -9, 9, 3) + box(-6, 6, yh, h["hw"] - 1, 9, h["z1"] - 3)
    pivot = rbox_y(-8, 8, -h["hw"] + 1, -TILT_UP_Y - 3.5, -8, 8, 3) + box(-5, 5, -h["hw"] + 1, -TILT_UP_Y - 3.5, 8, h["z1"] - 3)
    shell = union([shell, mount, pivot])
    cuts = [cyl_y(1.0, yh - 1, h["hw"], 0, 0), cyl_y(1.0, yh - 1, h["hw"], 0, 7), cyl_y(1.0, yh - 1, h["hw"], 0, -7),
            cyl_y(2.4, yh - 1, h["hw"] + 2, 0, 0),
            cyl_y(1.6, -h["hw"] - 2, -TILT_UP_Y, 0, 0)]
    fx = h["x1"]
    cuts.append(box(fx - 6, fx + 2, -13.5, 13.5, 6, 20))           # OLED 眼睛窗口 (0.96")
    cuts.append(cyl_x(4.5, fx - 6, fx + 2, 0, -3))                 # 摄像头 (鼻子)
    cuts.append(box(fx - 6, fx + 2, -6, 6, -16, -11))              # ToF 测距窗口 (嘴)
    for i in range(-2, 3):                                         # 下巴扬声器格栅
        cuts.append(box(fx - 22, fx - 8, i * 4 - 1, i * 4 + 1, h["z0"] - 1, h["z0"] + 9))
    cuts.append(box(h["x0"] - 2, h["x0"] + 6, -5, 5, -8, -2))      # 后脑 USB-C 口
    cuts.append(box(-13, 13, -TILT_UP_Y - 4, TILT_UP_Y + 4, h["z0"] - 1, -14))  # 支架活动空间
    return shell - union(cuts)


def head_floor():
    h = HEAD
    w = h["wall"] + 0.3
    plate = rbox_z(h["x0"] + w, h["x1"] - w, -h["hw"] + w, h["hw"] - w, 0, 2.5, 6)
    plate = plate - rbox_z(-16, 16, -TILT_UP_Y - 6, TILT_UP_Y + 6, -1, 4, 3)   # 颈部开口
    for x, y in ((30, 18), (30, -18), (-14, 22), (-14, -22)):
        plate = plate - cyl_z(1.1, -1, 4, x, y)
    return plate.translate([0, 0, h["z0"] + 3.5])


def tail():
    pts = [(0, 0, 4), (-8, 0, 10), (-16, 0, 20), (-21, 0, 32), (-23, 0, 44)]
    rs = [6, 5, 4.2, 3.6, 3.2]
    segs = [M.batch_hull([sph(rs[i]).translate(list(pts[i])), sph(rs[i + 1]).translate(list(pts[i + 1]))])
            for i in range(len(pts) - 1)]
    base = cyl_z(7, 0, 3)
    t = union([base] + segs) - box(-50, 50, -50, 50, -10, 0)
    return t - union([cyl_z(1.2, -1, 6), cyl_z(0.9, -1, 6, 6, 0), cyl_z(0.9, -1, 6, -6, 0)])


# ----------------------------------------------------------------------------
# 运动学 (与固件 kinematics.cpp 相同的公式)
# ----------------------------------------------------------------------------
def leg_ik(x, z):
    """足端相对髋轴 (x 前, z 向上为正, 通常为负). 返回 (theta1, theta2) 弧度.
    theta1: 大腿相对竖直向下的角度, 向前为正.  theta2: 膝关节相对角, 0=伸直, 膝盖向后弯为正"""
    L1, L2 = P["L1"], P["L2"]
    d2 = x * x + z * z
    c2 = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if c2 < -1 or c2 > 1:
        raise ValueError(f"unreachable foot target ({x:.1f}, {z:.1f})")
    t2 = math.acos(c2)
    t1 = math.atan2(x, -z) - math.atan2(L2 * math.sin(t2), L1 + L2 * math.cos(t2))
    return t1, t2


def leg_fk(t1, t2):
    L1, L2 = P["L1"], P["L2"]
    kx, kz = L1 * math.sin(t1), -L1 * math.cos(t1)
    return kx + L2 * math.sin(t1 + t2), kz - L2 * math.cos(t1 + t2)


# ----------------------------------------------------------------------------
# 装配
# ----------------------------------------------------------------------------
_cache = {}


def cached(name, fn):
    if name not in _cache:
        _cache[name] = fn()
    return _cache[name]


def leg_parts(hx, side, t1, t2, with_dummies=True):
    """返回某条腿在世界坐标下的零件列表 [(name, manifold)]"""
    d1, d2 = math.degrees(t1), math.degrees(t2)
    ty0 = P["thigh_y0"]
    out = []
    th = cached("thigh", thigh).rotate([0, -d1, 0]).translate([hx, ty0, 0])
    out.append(("thigh", th))
    shin_local_y = P["shin_y0"] - ty0
    sh = cached("shin", shin).rotate([0, -d2, 0]).translate([0, shin_local_y, -P["L1"]]) \
        .rotate([0, -d1, 0]).translate([hx, ty0, 0])
    out.append(("shin", sh))
    cap = cached("foot_cap", foot_cap).translate([0, P["plate_t"] / 2, -P["L2"]]) \
        .rotate([0, -d2, 0]).translate([0, shin_local_y, -P["L1"]]).rotate([0, -d1, 0]).translate([hx, ty0, 0])
    out.append(("foot_cap", cap))
    if with_dummies:
        hip_srv = cached("std_servo", std_servo_dummy).translate([hx, P["spine_half_w"], 0])
        out.append(("servo", hip_srv))
        # 膝舵机: 长轴沿大腿 (+Z 指向髋), 局部 y 从 knee_srv_y0 起
        knee_srv = cached("std_servo", std_servo_dummy) \
            .translate([0, P["knee_srv_y0"] - ty0, -P["L1"]]).rotate([0, -d1, 0]).translate([hx, ty0, 0])
        out.append(("servo", knee_srv))
    if side < 0:
        out = [(n, m.mirror([0, 1, 0])) for n, m in out]
    return out


def head_parts(pan_deg=0.0, tilt_deg=0.0):
    nb = cached("neck_bracket", neck_bracket)
    tz = NECK_BASE_Z + TILT_Z_LOCAL
    # pan 舵机机体 (竖装, 轴朝上, 安装耳压在顶盖上表面)
    L, W, H, off = P["m_L"], P["m_W"], P["m_H"], P["m_shaft_off"]
    zb = P["body_z1"] + 3.0 - P["m_tab_z"]  # 机体底面
    pan_body = box(NECK_X - (L - off), NECK_X + off, -W / 2, W / 2, zb, zb + H)
    parts = [("servo", pan_body)]
    # tilt 舵机机体 (长轴竖直, 轴在上端, 轴线沿 Y)
    za = NECK_BASE_Z + TILT_Z_LOCAL - (L - off)
    y0 = TILT_UP_Y + 3 - P["m_tab_z"]
    tilt_body = box(-W / 2, W / 2, y0, y0 + H, za, za + L).rotate([0, 0, pan_deg]).translate([NECK_X, 0, 0])
    parts.append(("servo", tilt_body))
    nbw = nb.translate([0, 0, NECK_BASE_Z]).rotate([0, 0, pan_deg]).translate([NECK_X, 0, 0])
    parts.append(("neck", nbw))
    hs = cached("head_shell", head_shell) + cached("head_floor", head_floor)
    hsw = hs.rotate([0, -tilt_deg, 0]).translate([0, 0, tz]).rotate([0, 0, pan_deg]).translate([NECK_X, 0, 0])
    parts.append(("head", hsw))
    return parts


def assembly(pose="stand"):
    poses = {
        # 每条腿足端目标 (x, z) 相对髋轴: FL FR RL RR —— 与固件 kinematics.cpp 的 POSES 完全一致
        "stand": [(0, -105)] * 4,
        "sit": [(15, -128), (15, -128), (0, -65), (0, -65)],
        "lie": [(20, -60), (20, -60), (0, -60), (0, -60)],
        "bow": [(25, -65), (25, -65), (0, -118), (0, -118)],
        "shake": [(15, -128), (55, -85), (0, -65), (0, -65)],   # 坐着抬右前爪
    }
    feet = poses[pose]
    parts = [("chassis", cached("chassis", chassis)), ("lid", cached("lid", lid))]
    legs = [(P["hip_x"], 1), (P["hip_x"], -1), (-P["hip_x"], 1), (-P["hip_x"], -1)]
    for (hx, s), (fx, fz) in zip(legs, feet):
        t1, t2 = leg_ik(fx, fz)
        parts += leg_parts(hx, s, t1, t2)
    parts += head_parts(0, -10 if pose == "sit" else 0)
    tl = cached("tail", tail).translate([TAIL_X, 0, P["body_z1"] + 3 + (P["m_H"] - P["m_tab_z"]) + 2])
    parts.append(("tail", tl))
    # 机身俯仰: 让左前脚和左后脚落在同一水平地面上 (真实姿态)
    (fx_f, fz_f), (fx_r, fz_r) = feet[0], feet[2]
    pitch = math.degrees(math.atan2(fz_f - fz_r, (P["hip_x"] + fx_f) - (-P["hip_x"] + fx_r)))
    return [(n, m.rotate([0, pitch, 0])) for n, m in parts]


# ----------------------------------------------------------------------------
# 碰撞检查: 大腿/膝舵机/小腿 vs 机身 & 髋舵机, 全工作空间扫掠
# ----------------------------------------------------------------------------
def collision_check(verbose=True):
    body = cached("chassis", chassis) + cached("std_servo", std_servo_dummy).translate([P["hip_x"], P["spine_half_w"], 0])
    rng1 = range(-75, 76, 5)       # 髋关节允许范围 (度), 与固件 JOINT_MIN/MAX 一致
    rng2 = range(15, 166, 5)       # 膝关节允许范围 (度)
    worst = 0.0
    bad = []
    for d1 in rng1:
        for d2 in rng2:
            moving = [m for n, m in leg_parts(P["hip_x"], 1, math.radians(d1), math.radians(d2))
                      if n in ("thigh", "shin", "foot_cap")]
            ks = leg_parts(P["hip_x"], 1, math.radians(d1), math.radians(d2))[-1][1]   # 膝舵机
            mv = union(moving + [ks])
            v = (mv ^ body).volume()
            # 小腿 vs 大腿/膝舵机 (自碰撞)
            sh = [m for n, m in leg_parts(P["hip_x"], 1, math.radians(d1), math.radians(d2)) if n in ("shin", "foot_cap")]
            th = cached("thigh", thigh).rotate([0, -d1, 0]).translate([P["hip_x"], P["thigh_y0"], 0])
            v2 = (union(sh) ^ (th + ks)).volume()
            # 地面以下 / 足端位置
            fx, fz = leg_fk(math.radians(d1), math.radians(d2))
            if v > 1.0 or v2 > 1.0:
                bad.append((d1, d2, round(v, 1), round(v2, 1), round(fx), round(fz)))
            worst = max(worst, v, v2)
    if verbose:
        print(f"[collision] sweep hip {rng1.start}..{rng1.stop - 1}°, knee {rng2.start}..{rng2.stop - 1}°")
        if bad:
            print(f"[collision] {len(bad)} colliding (hip, knee, vol_body, vol_self, foot_x, foot_z):")
            for b in bad[:40]:
                print("   ", b)
        else:
            print("[collision] no interference found")
    return bad


# ----------------------------------------------------------------------------
# 导出 & 渲染
# ----------------------------------------------------------------------------
def to_trimesh(m):
    import trimesh
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    f = np.asarray(mesh.tri_verts)
    return trimesh.Trimesh(vertices=v, faces=f, process=False)


def print_layout(m, rot):
    """把零件转到打印方向, 放到 z=0 上"""
    m = m.rotate(rot)
    bb = m.bounding_box()
    return m.translate([-(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2, -bb[2]])


PRINT_PARTS = [
    # name, builder, print rotation, qty, material
    ("chassis", chassis, [0, 0, 0], 1, "PETG/PLA+ 4 圈壁 30% 填充"),
    ("lid", lid, [180, 0, 0], 1, "PLA+"),
    ("thigh_L", thigh, [-90, 0, 0], 2, "PETG 5 圈壁 40% 填充"),
    ("thigh_R", lambda: thigh().mirror([0, 1, 0]), [90, 0, 0], 2, "PETG 5 圈壁 40% 填充"),
    ("shin_L", shin, [-90, 0, 0], 2, "PETG 5 圈壁 40% 填充"),
    ("shin_R", lambda: shin().mirror([0, 1, 0]), [90, 0, 0], 2, "PETG 5 圈壁 40% 填充"),
    ("foot_cap", foot_cap, [180, 0, 0], 4, "TPU 95A"),
    ("neck_bracket", neck_bracket, [0, 0, 0], 1, "PETG"),
    ("head_shell", head_shell, [180, 0, 0], 1, "PLA (需支撑)"),
    ("head_floor", head_floor, [0, 0, 0], 1, "PLA"),
    ("tail", tail, [0, 0, 0], 1, "TPU 或 PLA"),
]


def export_all():
    os.makedirs(os.path.join(HERE, "stl"), exist_ok=True)
    rows = []
    total_g = 0.0
    for name, fn, rot, qty, mat in PRINT_PARTS:
        m = fn()
        st = m.status()
        if "NoError" not in str(st) and "No error" not in str(st):
            print("WARN", name, st)
        tm = to_trimesh(print_layout(m, rot))
        path = os.path.join(HERE, "stl", f"{name}.stl")
        tm.export(path)
        bb = tm.bounds
        size = bb[1] - bb[0]
        vol_cm3 = m.volume() / 1000.0
        grams = vol_cm3 * 1.24 * 0.55 * qty    # 有效密度 ≈ 55% (壁+填充)
        total_g += grams
        rows.append((name, qty, f"{size[0]:.0f}×{size[1]:.0f}×{size[2]:.0f}", f"{vol_cm3:.1f}",
                     f"{grams:.0f}", mat, tm.is_watertight))
        print(f"  {name:13s} x{qty}  {size[0]:6.1f} x {size[1]:6.1f} x {size[2]:6.1f} mm  "
              f"vol {vol_cm3:6.1f} cm3  ~{grams:4.0f} g  watertight={tm.is_watertight}")
    print(f"  打印件总重 ≈ {total_g:.0f} g")
    with open(os.path.join(HERE, "stl", "PARTS.md"), "w") as f:
        f.write("| 零件 | 数量 | 打印尺寸 mm | 体积 cm³ | 估重 g(合计) | 材料/参数 | 封闭 |\n|---|---|---|---|---|---|---|\n")
        for r in rows:
            f.write("| " + " | ".join(str(x) for x in r) + " |\n")
        f.write(f"\n打印件总重 ≈ {total_g:.0f} g\n")
    return total_g


COLORS = {"chassis": "#e9e4d8", "lid": "#f4efe3", "thigh": "#f0a33a", "shin": "#f0a33a",
          "foot_cap": "#333333", "servo": "#2a2a2a", "neck": "#f0a33a", "head": "#f4efe3", "tail": "#f0a33a"}


def _raster(tris, cols, el, az, W=900, H=700):
    """简易 z-buffer 软件光栅化 (正交投影), 返回 HxWx3 图像"""
    e, a = math.radians(el), math.radians(az)
    # 相机: 方位角 az 绕 Z, 仰角 el
    fwd = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])  # 指向相机
    right = np.array([-math.sin(a), math.cos(a), 0.0])
    up = np.cross(fwd, right)
    V = tris.reshape(-1, 3)
    u, v, d = (V * right).sum(1), (V * up).sum(1), (V * fwd).sum(1)
    lo_u, hi_u, lo_v, hi_v = u.min(), u.max(), v.min(), v.max()
    sc = 0.92 * min(W / (hi_u - lo_u), H / (hi_v - lo_v))
    px = ((u - (lo_u + hi_u) / 2) * sc + W / 2).reshape(-1, 3)
    py = (H / 2 - (v - (lo_v + hi_v) / 2) * sc).reshape(-1, 3)
    pd = d.reshape(-1, 3)
    img = np.ones((H, W, 3))
    zb = np.full((H, W), -np.inf)
    for t in range(len(px)):
        x0, x1 = int(max(px[t].min(), 0)), int(min(px[t].max() + 1, W - 1))
        y0, y1 = int(max(py[t].min(), 0)), int(min(py[t].max() + 1, H - 1))
        if x1 < x0 or y1 < y0:
            continue
        xs, ys = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
        (ax_, bx_, cx_), (ay_, by_, cy_) = px[t], py[t]
        den = (by_ - cy_) * (ax_ - cx_) + (cx_ - bx_) * (ay_ - cy_)
        if abs(den) < 1e-9:
            continue
        w0 = ((by_ - cy_) * (xs - cx_) + (cx_ - bx_) * (ys - cy_)) / den
        w1 = ((cy_ - ay_) * (xs - cx_) + (ax_ - cx_) * (ys - cy_)) / den
        w2 = 1 - w0 - w1
        m = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
        if not m.any():
            continue
        z = w0 * pd[t, 0] + w1 * pd[t, 1] + w2 * pd[t, 2]
        sub = zb[y0:y1 + 1, x0:x1 + 1]
        upd = m & (z > sub)
        sub[upd] = z[upd]
        img[y0:y1 + 1, x0:x1 + 1][upd] = cols[t]
    return img


def render(parts, path, views=((20, -60), (8, -90), (89, -90)), title=""):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    light = np.array([0.35, -0.55, 0.75])
    light /= np.linalg.norm(light)
    T, C = [], []
    for name, m in parts:
        tm = to_trimesh(m)
        tris = tm.vertices[tm.faces]
        n = tm.face_normals
        shade = 0.38 + 0.62 * np.abs((n * light).sum(1))
        base = np.array(matplotlib.colors.to_rgb(COLORS.get(name, "#cccccc")))
        T.append(tris)
        C.append(np.clip(base[None, :] * shade[:, None], 0, 1))
    tris, cols = np.concatenate(T), np.concatenate(C)
    names = ["透视", "侧视", "俯视"]
    fig = plt.figure(figsize=(6.5 * len(views), 5.2), dpi=110)
    for i, (el, az) in enumerate(views):
        ax = fig.add_subplot(1, len(views), i + 1)
        ax.imshow(_raster(tris, cols, el, az))
        ax.set_axis_off()
    if title:
        fig.suptitle(title, fontsize=14)
    plt.tight_layout()
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    print("派生尺寸:", {k: round(P[k], 1) for k in ("shoulder_out", "thigh_y0", "knee_srv_y0", "shin_y0", "foot_y")})
    for (x, z) in [(0, -105), (30, -100), (-30, -100), (0, -130), (0, -60)]:
        t1, t2 = leg_ik(x, z)
        fx, fz = leg_fk(t1, t2)
        assert abs(fx - x) < 1e-6 and abs(fz - z) < 1e-6
    print("IK/FK 自检通过")
    collision_check()
    if "--check" in sys.argv:
        sys.exit(0)
    print("导出 STL ...")
    export_all()
    os.makedirs(os.path.join(HERE, "renders"), exist_ok=True)
    for pose in ("stand", "sit", "shake", "bow"):
        print("渲染", pose)
        render(assembly(pose), os.path.join(HERE, "renders", f"assembly_{pose}.png"))
    print("完成")
