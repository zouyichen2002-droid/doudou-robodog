## XIAO ESP32S3 Sense 引脚分配

| 引脚 | 网络 | 连接到 | 说明 |
|---|---|---|---|
| 5V | +5V_XIAO | D1 | 经 SS34 供电, 防止插 USB 时倒灌整机 |
| GND | GND | 公共地 (全部模块) |  |
| 3V3 | +3V3_HEAD | U3, U4, U5 | 头部 3.3V 小负载 (<100mA) |
| D0/GPIO1 (ADC) | VBAT_SENSE | J1H, J1B, R2, C3 | ADC1_CH0, 分压 100k/33k, 读数×4.03 = 电池电压 |
| D1/GPIO2 | TOUCH | U5 | TTP223 输出, 高电平 = 被摸头 |
| D2/GPIO3 | SERVO_OE | J1H, J1B, U6, R1 | PCA9685 OE, 低电平才输出 PWM. 10k 上拉 -> 上电/复位时所有舵机无力 (安全) |
| D3/GPIO4 | AMP_SD | U2 | 功放使能, 低 = 关断省电/消除底噪 |
| D4/GPIO5 SDA | SDA | U3, U4, J1H, J1B, U6, U7 | I2C 400kHz, 经颈部线束到机身 |
| D5/GPIO6 SCL | SCL | U3, U4, J1H, J1B, U6, U7 | I2C 400kHz |
| D8/GPIO7 | I2S_BCLK | U2 | I2S1 TX (扬声器) |
| D9/GPIO8 | I2S_LRC | U2 | I2S1 TX |
| D10/GPIO9 | I2S_DIN | U2 | I2S1 TX 数据 |
| GPIO42/41 (板载) | PDM 麦克风 | XIAO Sense 扩展板 | I2S0 PDM RX, 16 kHz |
| 摄像头 (板载) | OV2640/OV3660 | XIAO Sense 扩展板 | DVP, 板内走线 |
| D6/D7 GPIO43/44 | 未用 | - | 预留 UART 调试 |

> 注意: D8/D9/D10 与 Sense 扩展板 SD 卡槽共用 SPI, 本设计不用 SD 卡。

## PCA9685 舵机通道

| 通道 | 关节 | 舵机 |
|---|---|---|
| 0 | FL_hip  左前髋 | DS3218MG |
| 1 | FL_knee 左前膝 | DS3218MG |
| 2 | FR_hip  右前髋 | DS3218MG |
| 3 | FR_knee 右前膝 | DS3218MG |
| 4 | RL_hip  左后髋 | DS3218MG |
| 5 | RL_knee 左后膝 | DS3218MG |
| 6 | RR_hip  右后髋 | DS3218MG |
| 7 | RR_knee 右后膝 | DS3218MG |
| 8 | NECK_PAN 颈水平 | MG90S |
| 9 | NECK_TILT 颈俯仰 | MG90S |
| 10 | TAIL 尾巴 | SG90 |

## 颈部线束 J1 (JST-GH 8P, 长约 150 mm, 留足水平转动余量)

| 脚 | 网络 |
|---|---|
| 1 | +5V |
| 2 | GND |
| 3 | GND |
| 4 | SDA |
| 5 | SCL |
| 6 | SERVO_OE |
| 7 | VBAT_SENSE |
| 8 | 空 |

颈部两个舵机 (CH8/CH9) 的 3P 线另外从机身穿过顶盖线孔。
