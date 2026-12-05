"""三轮小车 · 视觉（OpenMV 4.x 固件）

流程：
    阶段1 扫码  ->  解出数字  ->  查出目标颜色
    阶段2 找物块 ->  找该颜色的最大色块  ->  串口发坐标

串口输出格式（发给电控）：
    RED,160,120,30       颜色,x,y,半径
    NONE,0,0,0           没找到

⚠️ LAB 阈值必须现场用 IDE 取，下面的只是示例值：
   工具 -> 机器视觉 -> 阈值编辑器
   鼠标点画面里的目标，拖滑块，直到只有目标变白
   复制下面的元组，替换 THRESHOLDS 里的数字
"""

import sensor
import time
from machine import UART

# ==================== 配置 ====================

UART_ID = 3          # H7: UART3 = P4(TX) / P5(RX)
BAUD = 115200

# 调试用：填 "RED"/"GREEN"/... 就跳过扫码直接找该颜色
TARGET_OVERRIDE = "RED"

# LAB 阈值：(L_min, L_max, A_min, A_max, B_min, B_max)
THRESHOLDS = [
    ("RED",   (5, 80, 14, 127, -40, 60)),
    ("GREEN", (30, 70, -60, -20, 5, 40)),
    ("BLUE",  (20, 60, -20, 20, -60, -20)),
]

# 二维码数字 -> 颜色（跟队友确认）
QR_MAP = {
    "1": "RED",
    "2": "GREEN",
    "3": "BLUE",
}

MIN_PIXELS = 200      # 小于这么多像素当噪点
AREA_THRESHOLD = 200  # 外接矩形面积下限
SEND_EVERY_MS = 50    # 最快多久发一次

# ============================================


def init_camera():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.skip_frames(time=2000)     # 等摄像头稳定

    # 关掉自动增益/白平衡，不然颜色会飘
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)


def main():
    init_camera()
    uart = UART(UART_ID, BAUD)

    names = [t[0] for t in THRESHOLDS]
    thrs = [t[1] for t in THRESHOLDS]

    target = TARGET_OVERRIDE
    stage = "FIND" if target else "SCAN"

    print("start, stage =", stage)
    print("names =", names)

    clock = time.clock()
    last_send = time.ticks_ms()

    while True:
        clock.tick()
        img = sensor.snapshot()

        # ---------- 阶段1：扫码 ----------
        if stage == "SCAN":
            codes = img.find_qrcodes()
            if codes:
                payload = codes[0].payload()
                img.draw_rectangle(codes[0].rect(), color=(255, 0, 255))
                if payload in QR_MAP:
                    target = QR_MAP[payload]
                    stage = "FIND"
                    print("QR:", payload, "->", target)
                else:
                    print("QR unknown:", payload)

            print("SCAN fps=%.1f" % clock.fps())
            continue

        # ---------- 阶段2：找色块 ----------
        if target not in names:
            print("target not in THRESHOLDS:", target)
            stage = "SCAN"
            target = None
            continue

        idx = names.index(target)

        blobs = img.find_blobs(
            [thrs[idx]],
            pixels_threshold=MIN_PIXELS,
            area_threshold=AREA_THRESHOLD,
            merge=True,
        )

        line = "NONE,0,0,0\n"

        if blobs:
            b = max(blobs, key=lambda x: x.pixels())
            img.draw_rectangle(b.rect(), color=(255, 0, 0))
            img.draw_cross(b.cx(), b.cy(), color=(0, 255, 0))

            r = max(b.w(), b.h()) // 2
            line = "%s,%d,%d,%d\n" % (target, b.cx(), b.cy(), r)

        now = time.ticks_ms()
        if time.ticks_diff(now, last_send) >= SEND_EVERY_MS:
            last_send = now
            try:
                uart.write(line)
            except Exception:
                pass
            print(line.strip(), "fps=%.1f" % clock.fps())


main()
