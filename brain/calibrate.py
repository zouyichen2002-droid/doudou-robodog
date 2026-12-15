"""舵机校准工具 (组装时用)

    python calibrate.py

步骤:
 1. 装舵盘之前, 输入 n  -> 所有舵机转到 90° (中位)
 2. 在中位装上舵盘: 大腿竖直向下, 小腿与大腿成直角(膝盖朝后), 头朝正前, 尾巴居中
 3. 逐个微调:  c 3   选第 3 通道;  + / -  每次 1°;  ] / [  每次 0.25°
 4. 输入 d 0  检查方向 (舵机角 +20°): 左侧腿髋关节应让脚往前摆、右侧相反. 不对就改 firmware/src/config.h 的 SERVO_DIR
 5. 输入 s 保存到小狗 (掉电不丢);  q 退出
"""
import asyncio
import sys

from dog_link import DogLink

JOINTS = ["FL_hip 左前髋", "FL_knee 左前膝", "FR_hip 右前髋", "FR_knee 右前膝", "RL_hip 左后髋", "RL_knee 左后膝",
          "RR_hip 右后髋", "RR_knee 右后膝", "NECK_PAN 颈水平", "NECK_TILT 颈俯仰", "TAIL 尾巴"]


async def main():
    dog = DogLink()
    await dog.start()
    print("等待小狗连接 ...")
    await dog.wait_connected()
    offs = [0.0] * len(JOINTS)
    ch = 0
    loop = asyncio.get_running_loop()
    print(__doc__)
    while True:
        print(f"[通道 {ch} {JOINTS[ch]}  偏置 {offs[ch]:+.2f}°] > ", end="", flush=True)
        line = (await loop.run_in_executor(None, sys.stdin.readline)).strip()
        if not line:
            continue
        cmd, *rest = line.split()
        if cmd == "q":
            break
        elif cmd == "n":
            for j in range(len(JOINTS)):
                await dog.raw({"cmd": "servo_raw", "ch": j, "deg": 90})
            print("全部到中位 90°")
        elif cmd == "c" and rest:
            ch = max(0, min(len(JOINTS) - 1, int(rest[0])))
        elif cmd in ("+", "-", "[", "]"):
            offs[ch] += {"+": 1, "-": -1, "]": 0.25, "[": -0.25}[cmd]
            await dog.raw({"cmd": "calib", "ch": ch, "offset": offs[ch]})
            await dog.raw({"cmd": "servo_raw", "ch": ch, "deg": 90 + offs[ch]})
        elif cmd == "d" and rest:
            j = int(rest[0])
            print(f"{JOINTS[j]}: 舵机角 90 -> 110. 左侧腿: 髋应让脚向前 / 膝应弯得更多; 右侧腿正好相反;\n"
                  "  颈水平应向左转, 颈俯仰应抬头, 尾巴应向左. 不符合就把 config.h 里该通道的 SERVO_DIR 取反")
            await dog.raw({"cmd": "servo_raw", "ch": j, "deg": 90 + offs[j]})
            await asyncio.sleep(0.8)
            await dog.raw({"cmd": "servo_raw", "ch": j, "deg": 90 + offs[j] + 20})
            await asyncio.sleep(1.2)
            await dog.raw({"cmd": "servo_raw", "ch": j, "deg": 90 + offs[j]})
        elif cmd == "s":
            await dog.raw({"cmd": "calib_save"})
            print("已保存:", ", ".join(f"{i}:{o:+.2f}" for i, o in enumerate(offs)))
        elif cmd == "p" and rest:
            print(await dog.act("pose", name=rest[0]))
        else:
            print("命令: n | c <通道> | + - [ ] | d <通道> | p stand/sit/lie | s | q")
    await dog.raw({"cmd": "torque", "on": False})


if __name__ == "__main__":
    asyncio.run(main())
