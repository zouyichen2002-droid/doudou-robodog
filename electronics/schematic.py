"""
豆豆机器小狗 —— 电路原理图 (单一数据源)

本文件里的 MODULES 表就是"网表": 每个模块的每个引脚连到哪个网络。
运行后生成:
  schematic_power.svg/png   电源链路 (电池 -> BMS -> 保险丝 -> 开关 -> 两路降压)
  schematic_signal.svg/png  信号连接 (网络标签式原理图)
  netlist.csv               网表 (网络, 模块, 引脚, 位置)
  pinmap.md                 控制器引脚分配表
并做电气规则检查 (ERC): 每个网络至少两个连接点、无电压域冲突、I2C 地址不冲突。

依赖: pip install schemdraw matplotlib
"""
import csv
import os
from collections import defaultdict

import schemdraw
import schemdraw.elements as elm

HERE = os.path.dirname(os.path.abspath(__file__))
import matplotlib
matplotlib.rcParams["font.sans-serif"] = ["Arial Unicode MS", "Hiragino Sans GB", "Heiti TC", "DejaVu Sans"]
schemdraw.config(fontsize=11, lw=1.3, font="Arial Unicode MS")

# ---------------------------------------------------------------------------
# 网络的电压域 (用于 ERC)
# ---------------------------------------------------------------------------
NET_DOMAIN = {
    "VBAT_RAW": "8.4V", "VBAT_FUSED": "8.4V", "VBAT": "8.4V",
    "+6V_SERVO": "6V", "+5V": "5V", "+5V_XIAO": "5V", "+3V3": "3V3", "+3V3_HEAD": "3V3",
    "VBAT_SENSE": "3V3", "GND": "GND",
}
for n in ("SDA", "SCL", "SERVO_OE", "TOUCH", "AMP_SD", "I2S_BCLK", "I2S_LRC", "I2S_DIN"):
    NET_DOMAIN[n] = "3V3"
for i in range(16):
    NET_DOMAIN[f"PWM{i}"] = "3V3"   # PCA9685 输出 3.3V 逻辑, 舵机信号接受 >=3V
NET_DOMAIN.update({"SPK+": "audio", "SPK-": "audio", "BAL_MID": "4.2V"})

SERVO_MAP = [
    # PCA9685 通道, 关节, 舵机型号
    (0, "FL_hip  左前髋", "DS3218MG"), (1, "FL_knee 左前膝", "DS3218MG"),
    (2, "FR_hip  右前髋", "DS3218MG"), (3, "FR_knee 右前膝", "DS3218MG"),
    (4, "RL_hip  左后髋", "DS3218MG"), (5, "RL_knee 左后膝", "DS3218MG"),
    (6, "RR_hip  右后髋", "DS3218MG"), (7, "RR_knee 右后膝", "DS3218MG"),
    (8, "NECK_PAN 颈水平", "MG90S"), (9, "NECK_TILT 颈俯仰", "MG90S"), (10, "TAIL 尾巴", "SG90"),
]

# ---------------------------------------------------------------------------
# 模块与引脚 -> 网络.  (pin, side, net)   side: L/R/T/B
# loc: 安装位置 (head 头部 / body 机身)
# ---------------------------------------------------------------------------
MODULES = {
    "U1 XIAO ESP32S3 Sense": dict(loc="head", domain_supply="5V", pins=[
        ("5V", "L", "+5V_XIAO"), ("GND", "L", "GND"), ("3V3", "L", "+3V3_HEAD"),
        ("D0/GPIO1 (ADC)", "R", "VBAT_SENSE"), ("D1/GPIO2", "R", "TOUCH"),
        ("D2/GPIO3", "R", "SERVO_OE"), ("D3/GPIO4", "R", "AMP_SD"),
        ("D4/GPIO5 SDA", "R", "SDA"), ("D5/GPIO6 SCL", "R", "SCL"),
        ("D8/GPIO7", "R", "I2S_BCLK"), ("D9/GPIO8", "R", "I2S_LRC"), ("D10/GPIO9", "R", "I2S_DIN"),
    ]),
    "U2 MAX98357A I2S功放": dict(loc="head", pins=[
        ("VIN", "L", "+5V"), ("GND", "L", "GND"), ("SD", "L", "AMP_SD"),
        ("BCLK", "L", "I2S_BCLK"), ("LRC", "L", "I2S_LRC"), ("DIN", "L", "I2S_DIN"),
        ("OUT+", "R", "SPK+"), ("OUT-", "R", "SPK-"),
    ]),
    "LS1 扬声器 8Ω 2W Φ28": dict(loc="head", pins=[("+", "L", "SPK+"), ("-", "L", "SPK-")]),
    "U3 SSD1306 OLED 0.96\" (眼睛)": dict(loc="head", i2c=0x3C, pins=[
        ("VCC", "L", "+3V3_HEAD"), ("GND", "L", "GND"), ("SCL", "L", "SCL"), ("SDA", "L", "SDA")]),
    "U4 VL53L0X ToF 测距 (嘴)": dict(loc="head", i2c=0x29, pins=[
        ("VIN", "L", "+3V3_HEAD"), ("GND", "L", "GND"), ("SCL", "L", "SCL"), ("SDA", "L", "SDA")]),
    "U5 TTP223 触摸 (头顶)": dict(loc="head", pins=[
        ("VCC", "L", "+3V3_HEAD"), ("GND", "L", "GND"), ("I/O", "L", "TOUCH")]),
    "J1H 颈部线束 (头侧) JST-GH 8P": dict(loc="head", pins=[
        ("1", "L", "+5V"), ("2", "L", "GND"), ("3", "L", "GND"), ("4", "L", "SDA"),
        ("5", "L", "SCL"), ("6", "L", "SERVO_OE"), ("7", "L", "VBAT_SENSE")]),
    "J1B 颈部线束 (机身侧) JST-GH 8P": dict(loc="body", pins=[
        ("1", "R", "+5V"), ("2", "R", "GND"), ("3", "R", "GND"), ("4", "R", "SDA"),
        ("5", "R", "SCL"), ("6", "R", "SERVO_OE"), ("7", "R", "VBAT_SENSE")]),
    "U6 PCA9685 16路PWM": dict(loc="body", i2c=0x40, pins=[
        ("VCC", "L", "+3V3"), ("GND", "L", "GND"), ("SDA", "L", "SDA"), ("SCL", "L", "SCL"),
        ("OE (低有效)", "L", "SERVO_OE"),
        ("V+ (NC)", "L", None),
    ] + [(f"PWM{i}", "R", f"PWM{i}") for i in range(11)]),
    "U7 MPU6050 (GY-521) IMU": dict(loc="body", i2c=0x68, pins=[
        ("VCC", "L", "+5V"), ("GND", "L", "GND"), ("SCL", "L", "SCL"), ("SDA", "L", "SDA")]),
    "U8 AMS1117-3.3 LDO": dict(loc="body", pins=[
        ("VIN", "L", "+5V"), ("GND", "B", "GND"), ("VOUT", "R", "+3V3")]),
    "D1 SS34 肖特基": dict(loc="head", pins=[("A", "L", "+5V"), ("K", "R", "+5V_XIAO")]),
    "R1 10k 上拉 (OE 默认关断舵机)": dict(loc="body", pins=[("1", "L", "+3V3"), ("2", "R", "SERVO_OE")]),
    "R2 100k / R3 33k 分压": dict(loc="body", pins=[("TOP", "L", "VBAT"), ("MID", "R", "VBAT_SENSE"), ("BOT", "L", "GND")]),
    "C3 100nF (ADC 滤波)": dict(loc="body", pins=[("1", "L", "VBAT_SENSE"), ("2", "R", "GND")]),
    "U9 DC-DC 降压 20A (6.0V 舵机)": dict(loc="body", pins=[
        ("IN+", "L", "VBAT"), ("IN-", "L", "GND"), ("OUT+", "R", "+6V_SERVO"), ("OUT-", "R", "GND")]),
    "U10 MP1584 降压 3A (5.0V 逻辑)": dict(loc="body", pins=[
        ("IN+", "L", "VBAT"), ("IN-", "L", "GND"), ("OUT+", "R", "+5V"), ("OUT-", "R", "GND")]),
    "C1,C2 1000uF/16V 低ESR x2": dict(loc="body", pins=[("+", "L", "+6V_SERVO"), ("-", "L", "GND")]),
    "BT1 2S 18650 (7.4V 3000mAh 15A+)": dict(loc="body", pins=[
        ("B+", "R", "BAT+"), ("BM", "R", "BAL_MID"), ("B-", "R", "BAT-")]),
    "U11 2S BMS 20A": dict(loc="body", pins=[
        ("B+", "L", "BAT+"), ("BM", "L", "BAL_MID"), ("B-", "L", "BAT-"),
        ("P+", "R", "VBAT_RAW"), ("P-", "R", "GND")]),
    "F1 15A 刀片保险丝": dict(loc="body", pins=[("1", "L", "VBAT_RAW"), ("2", "R", "VBAT_FUSED")]),
    "SW1 船型开关 KCD1 (20A)": dict(loc="body", pins=[("1", "L", "VBAT_FUSED"), ("2", "R", "VBAT")]),
    "J2 2S 平衡充电口 JST-XH 3P": dict(loc="body", pins=[
        ("1", "L", "BAT-"), ("2", "L", "BAL_MID"), ("3", "L", "BAT+")]),
}
NET_DOMAIN.update({"BAT+": "8.4V", "BAT-": "GND_BAT"})
# 舵机 3P 排针: GND / +6V / PWM
for ch, joint, model in SERVO_MAP:
    MODULES[f"M{ch} {joint} ({model})"] = dict(loc="body", servo=True, pins=[
        ("GND(棕)", "L", "GND"), ("+6V(红)", "L", "+6V_SERVO"), ("SIG(橙)", "L", f"PWM{ch}")])

# 颈部线束上同名网络在头/身两侧是同一网络 (通过 J1H/J1B 直连)
SUPPLY_OF = {"+3V3_HEAD": "XIAO 板载 LDO (≤ 200mA 余量)", "+3V3": "U8 AMS1117", "+5V": "U10 MP1584",
             "+6V_SERVO": "U9 20A buck", "+5V_XIAO": "D1 自 +5V"}


# ---------------------------------------------------------------------------
# ERC
# ---------------------------------------------------------------------------
def erc():
    nets = defaultdict(list)
    for mod, d in MODULES.items():
        for pin, side, net in d["pins"]:
            if net:
                nets[net].append((mod, pin))
    errors, warns = [], []
    for net, conns in nets.items():
        if len(conns) < 2:
            errors.append(f"网络 {net} 只有一个连接: {conns}")
        if net not in NET_DOMAIN:
            errors.append(f"网络 {net} 未定义电压域")
    # 3.3V 逻辑网络不得连到 5V/6V/电池网络 (这里网络名唯一, 检查的是模块引脚是否写错到别的域)
    i2c = defaultdict(list)
    for mod, d in MODULES.items():
        if "i2c" in d:
            i2c[d["i2c"]].append(mod)
    for addr, mods in i2c.items():
        if len(mods) > 1:
            errors.append(f"I2C 地址冲突 0x{addr:02X}: {mods}")
    # ESP32-S3 不耐 5V: XIAO 的 GPIO 必须都在 3V3 域
    for pin, side, net in MODULES["U1 XIAO ESP32S3 Sense"]["pins"]:
        if pin.startswith("D") and NET_DOMAIN.get(net) != "3V3":
            errors.append(f"XIAO {pin} 接到了非 3.3V 网络 {net}")
    # 分压检查
    vmax = 8.4 * 33 / (100 + 33)
    if vmax > 3.1:
        errors.append(f"VBAT_SENSE 最大 {vmax:.2f}V 超过 ADC 量程")
    # I2C 上拉: SSD1306/VL53L0X/PCA9685/GY-521 模块都自带上拉, 并联后估算
    pullups_k = [4.7, 10, 10, 4.7, 10]
    req = 1 / sum(1 / r for r in pullups_k)
    sink_ma = 3.3 / req
    if sink_ma > 3.0:
        warns.append(f"I2C 上拉并联 ≈ {req:.2f}kΩ, 拉低电流 {sink_ma:.1f}mA (>3mA 规范). "
                     f"建议去掉 OLED 或 GY-521 模块上的上拉电阻")
    return nets, i2c, errors, warns


# ---------------------------------------------------------------------------
# 绘图
# ---------------------------------------------------------------------------
def draw_power(path):
    with schemdraw.Drawing(show=False) as d:
        d.config(unit=2.2)
        bat = d.add(elm.BatteryDouble().up().label("BT1\n2S 18650\n7.4V", loc="top"))
        d.add(elm.Line().right(1.2).at(bat.end))
        d.add(elm.Ic(pins=[elm.IcPin(name="B-", side="left", anchorname="bn"),
                           elm.IcPin(name="B+", side="left", anchorname="bp"),
                           elm.IcPin(name="P+", side="right", anchorname="pp"),
                           elm.IcPin(name="P-", side="right", anchorname="pn")],
                     size=(2.4, 2.0), label="U11 2S BMS 20A", lblloc="top").theta(0).anchor("bp"))
        bms = d.elements[-1]
        d.add(elm.Wire("-|").at(bat.start).to(bms.bn))
        d.add(elm.Line().at(bms.pn).right(0.5))
        d.add(elm.Ground())
        d.add(elm.Line().at(bms.pp).right(0.6))
        d.add(elm.Fuse().right().label("F1 15A"))
        d.add(elm.Switch().right().label("SW1"))
        d.add(elm.Line().right(0.8))
        d.add(elm.Dot().label("VBAT 6.0–8.4V", loc="top"))
        vb = d.here
        d.add(elm.Line().right(1.2))
        d.add(elm.Dot())
        tap1 = d.here
        d.add(elm.Line().right(1.5))
        buck = d.add(elm.Ic(pins=[elm.IcPin(name="IN+", side="left", anchorname="ip"),
                                  elm.IcPin(name="IN-", side="left", anchorname="in_"),
                                  elm.IcPin(name="OUT+", side="right", anchorname="op"),
                                  elm.IcPin(name="OUT-", side="right", anchorname="on")],
                            size=(3.2, 2.0), label="U9 DC-DC 20A, 设定 6.0V", lblloc="top").theta(0).anchor("ip"))
        d.add(elm.Line().at(buck.op).right(1.0))
        d.add(elm.Dot())
        sv = d.here
        d.add(elm.Line().right(2.2))
        d.add(elm.Dot(open=True))
        d.add(elm.Label().at((d.here[0] + 0.3, d.here[1])).label("+6V_SERVO → 11 路舵机排针", halign="left"))
        d.add(elm.Capacitor(polar=True).at(sv).down().label("C1,C2\n2×1000uF", loc="bottom"))
        d.add(elm.Ground())
        d.add(elm.Line().at(buck.on).right(0.5))
        d.add(elm.Ground())
        d.add(elm.Line().at(buck.in_).left(0.5))
        d.add(elm.Ground())
        # 5V 支路
        d.add(elm.Line().at(tap1).down(5.0))
        d.add(elm.Line().right(1.5))
        mp = d.add(elm.Ic(pins=[elm.IcPin(name="IN+", side="left", anchorname="ip"),
                                elm.IcPin(name="IN-", side="left", anchorname="in_"),
                                elm.IcPin(name="OUT+", side="right", anchorname="op"),
                                elm.IcPin(name="OUT-", side="right", anchorname="on")],
                          size=(3.2, 2.0), label="U10 MP1584, 设定 5.0V", lblloc="top").theta(0).anchor("ip"))
        d.add(elm.Line().at(mp.in_).left(0.5))
        d.add(elm.Ground())
        d.add(elm.Line().at(mp.on).right(0.5))
        d.add(elm.Ground())
        d.add(elm.Line().at(mp.op).right(1.0))
        d.add(elm.Dot())
        v5 = d.here
        d.add(elm.Line().right(2.6))
        ldo = d.add(elm.Ic(pins=[elm.IcPin(name="VIN", side="left", anchorname="vi"),
                                 elm.IcPin(name="VOUT", side="right", anchorname="vo"),
                                 elm.IcPin(name="GND", side="bottom", anchorname="g")],
                           size=(3.0, 1.6), label="U8 AMS1117-3.3", lblloc="top").theta(0).anchor("vi"))
        d.add(elm.Line().at(ldo.g).down(0.4))
        d.add(elm.Ground())
        d.add(elm.Line().at(ldo.vo).right(0.8))
        d.add(elm.Dot(open=True))
        d.add(elm.Label().at((d.here[0] + 0.3, d.here[1])).label("+3V3 (PCA9685 VCC, OE 上拉)", halign="left"))
        d.add(elm.Line().at(v5).down(1.6))
        d.add(elm.Line().right(1.0))
        d.add(elm.Dot(open=True))
        d.add(elm.Label().at((d.here[0] + 0.3, d.here[1])).label("+5V → 颈部线束 / GY-521 / 功放", halign="left"))
        # 电池电压采样
        d.add(elm.Line().at(vb).down(1.2))
        d.add(elm.Resistor().down().label("R2 100k", loc="bottom"))
        d.add(elm.Dot())
        mid = d.here
        d.add(elm.Resistor().down().label("R3 33k", loc="bottom"))
        d.add(elm.Ground())
        d.add(elm.Line().at(mid).left(2.0))
        d.add(elm.Dot())
        m2 = d.here
        d.add(elm.Capacitor().down().label("C3 100nF", loc="top"))
        d.add(elm.Ground())
        d.add(elm.Line().at(m2).left(1.6))
        d.add(elm.Dot(open=True))
        d.add(elm.Label().at((d.here[0] - 0.3, d.here[1])).label("VBAT_SENSE → XIAO D0\n(最大 8.4×33/133 = 2.08 V)", halign="right"))
        d.add(elm.Label().at((bat.center[0] - 0.5, bat.center[1] - 9.0)).label(
            "J2 平衡口 (JST-XH 3P): B- / BM / B+ → 外部 2S 平衡充电器\n"
            "C1,C2 尽量靠近舵机母排; 舵机电源线 ≥ 18AWG", fontsize=10, halign="left"))
        d.save(path + ".svg")
        d.save(path + ".png", dpi=150)


def draw_signal(path):
    """网络标签式: 每个模块一个框, 引脚伸出短线并标注网络名"""
    order_head = ["U1 XIAO ESP32S3 Sense", "U2 MAX98357A I2S功放", "U3 SSD1306 OLED 0.96\" (眼睛)",
                  "U4 VL53L0X ToF 测距 (嘴)", "U5 TTP223 触摸 (头顶)", "D1 SS34 肖特基", "J1H 颈部线束 (头侧) JST-GH 8P"]
    order_body = ["J1B 颈部线束 (机身侧) JST-GH 8P", "U6 PCA9685 16路PWM", "U7 MPU6050 (GY-521) IMU",
                  "R1 10k 上拉 (OE 默认关断舵机)", "U8 AMS1117-3.3 LDO"]
    colx = [0, 15, 30]
    with schemdraw.Drawing(show=False) as d:
        d.config(fontsize=10)
        placements = [(order_head[:3], colx[0]), (order_head[3:], colx[1]), (order_body, colx[2])]
        for mods, x in placements:
            y = 0.0
            for name in mods:
                pins = MODULES[name]["pins"]
                left = [p for p in pins if p[1] in ("L", "B")]
                right = [p for p in pins if p[1] in ("R", "T")]
                ic_pins = [elm.IcPin(name=p[0], side="left", anchorname=f"a{i}") for i, p in enumerate(left)]
                ic_pins += [elm.IcPin(name=p[0], side="right", anchorname=f"b{i}") for i, p in enumerate(right)]
                h = max(len(left), len(right)) * 0.6 + 0.6
                wbox = 4.6 if name.startswith("U1") or name.startswith("U6") else 3.4
                ic = d.add(elm.Ic(pins=ic_pins, size=(wbox, h), pinspacing=0.6, label=name, lblsize=10,
                                  lblloc="top").theta(0).at((x, y)).anchor("center"))
                for i, p in enumerate(left):
                    a = getattr(ic, f"a{i}")
                    if p[2]:
                        d.add(elm.Line().at(a).left(0.8))
                        d.add(elm.Tag().left().label(p[2], fontsize=9))
                    else:
                        d.add(elm.NoConnect().at(a))
                for i, p in enumerate(right):
                    a = getattr(ic, f"b{i}")
                    d.add(elm.Line().at(a).right(0.8))
                    d.add(elm.Tag().right().label(p[2], fontsize=9))
                y -= h + 2.6
        d.add(elm.Label().at((colx[0] + 6, 3.5)).label("头部 (head)", fontsize=14))
        d.add(elm.Label().at((colx[2], 3.5)).label("机身 (body)", fontsize=14))
        d.save(path + ".svg")
        d.save(path + ".png", dpi=130)


def write_tables(nets):
    with open(os.path.join(HERE, "netlist.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["net", "domain", "module", "pin", "location"])
        for net in sorted(nets):
            for mod, pin in nets[net]:
                w.writerow([net, NET_DOMAIN.get(net, "?"), mod, pin, MODULES[mod]["loc"]])
    with open(os.path.join(HERE, "pinmap.md"), "w") as f:
        f.write("## XIAO ESP32S3 Sense 引脚分配\n\n| 引脚 | 网络 | 连接到 | 说明 |\n|---|---|---|---|\n")
        notes = {
            "VBAT_SENSE": "ADC1_CH0, 分压 100k/33k, 读数×4.03 = 电池电压",
            "TOUCH": "TTP223 输出, 高电平 = 被摸头",
            "SERVO_OE": "PCA9685 OE, 低电平才输出 PWM. 10k 上拉 -> 上电/复位时所有舵机无力 (安全)",
            "AMP_SD": "功放使能, 低 = 关断省电/消除底噪",
            "SDA": "I2C 400kHz, 经颈部线束到机身", "SCL": "I2C 400kHz",
            "I2S_BCLK": "I2S1 TX (扬声器)", "I2S_LRC": "I2S1 TX", "I2S_DIN": "I2S1 TX 数据",
            "+5V_XIAO": "经 SS34 供电, 防止插 USB 时倒灌整机", "GND": "", "+3V3_HEAD": "头部 3.3V 小负载 (<100mA)",
        }
        for pin, side, net in MODULES["U1 XIAO ESP32S3 Sense"]["pins"]:
            others = list(dict.fromkeys(m.split(" ")[0] for m, p in nets.get(net, []) if not m.startswith("U1")))
            if net == "GND":
                others = ["公共地 (全部模块)"]
            f.write(f"| {pin} | {net} | {', '.join(others)} | {notes.get(net, '')} |\n")
        f.write("| GPIO42/41 (板载) | PDM 麦克风 | XIAO Sense 扩展板 | I2S0 PDM RX, 16 kHz |\n")
        f.write("| 摄像头 (板载) | OV2640/OV3660 | XIAO Sense 扩展板 | DVP, 板内走线 |\n")
        f.write("| D6/D7 GPIO43/44 | 未用 | - | 预留 UART 调试 |\n")
        f.write("\n> 注意: D8/D9/D10 与 Sense 扩展板 SD 卡槽共用 SPI, 本设计不用 SD 卡。\n")
        f.write("\n## PCA9685 舵机通道\n\n| 通道 | 关节 | 舵机 |\n|---|---|---|\n")
        for ch, joint, model in SERVO_MAP:
            f.write(f"| {ch} | {joint} | {model} |\n")
        f.write("\n## 颈部线束 J1 (JST-GH 8P, 长约 150 mm, 留足水平转动余量)\n\n| 脚 | 网络 |\n|---|---|\n")
        for pin, side, net in MODULES["J1B 颈部线束 (机身侧) JST-GH 8P"]["pins"]:
            f.write(f"| {pin} | {net} |\n")
        f.write("| 8 | 空 |\n\n颈部两个舵机 (CH8/CH9) 的 3P 线另外从机身穿过顶盖线孔。\n")


if __name__ == "__main__":
    nets, i2c, errors, warns = erc()
    print(f"[ERC] {len(MODULES)} 个模块, {len(nets)} 个网络, I2C: " +
          ", ".join(f"0x{a:02X}={m[0].split(' ')[0]}" for a, m in sorted(i2c.items())))
    for w in warns:
        print("[ERC][警告]", w)
    for e in errors:
        print("[ERC][错误]", e)
    if errors:
        raise SystemExit(1)
    print("[ERC] 通过")
    write_tables(nets)
    draw_power(os.path.join(HERE, "schematic_power"))
    draw_signal(os.path.join(HERE, "schematic_signal"))
    print("已生成 schematic_power/signal .svg/.png, netlist.csv, pinmap.md")
