import sensor          # 摄像头
import time            # 计时、帧率
from machine import UART   # 串口，跟电控通信


# ==========================================================
#  配 置 区
#  这里的所有数字都是"可调参数"，改这里不用动下面的代码
# ==========================================================

# ---------- 串口【电控协议：115200 8-N-1】 ----------
# UART3 在 H7 上对应 P4(TX) 和 P5(RX)
# 接线：板子 P4 -> 电控的 RX，板子 P5 -> 电控的 TX，GND 对 GND
UART_ID = 3
BAUD = 115200
# 协议固定：8数据位，1停止位，无校验
UART_BITS = 8
UART_PARITY = None
UART_STOP = 1

# ---------- 调试开关 ----------
# None      = 正常流程（先扫码，再识别）
# ("1","3","2") = 跳过扫码，直接按这个组合识别
#               （三个字符分别是 排爆物A / 救援目标B / 安置区C 的编号）
TASK_OVERRIDE = None


# ---------- 二维码编号 -> 颜色名 ----------
# 这里改了，扫码后的对应关系就变了
# 具体哪个数字对应哪个颜色，要和负责扫码的同学确认

BOMB_MAP = {          # A：排爆物
    "1": "BLUE",
    "2": "GREEN",
    "3": "RED",
}

RESCUE_MAP = {        # B：救援目标（转盘上的圆台）
    "1": "RED",
    "2": "YELLOW",
    "3": "GREEN",
    "4": "LIGHT_BLUE",    # 天蓝 / 浅蓝
    "5": "DEEP_BLUE",     # 深蓝 / 海军蓝
    "6": "BLACK",
}

AREA_MAP = {          # C：安置区
    "1": "RED",
    "2": "BLUE",
    "3": "BLACK",
}


# ---------- LAB 阈值 ----------
# 格式：(L_min, L_max, A_min, A_max, B_min, B_max)
# ⚠️ 修复：YELLOW原来A通道min>max的错误！其余全部是参考值，必须现场重测！
THRESHOLDS = {
    "RED":        (2, 39, 1, 50, -111, 24),
    "GREEN":      (5, 46, -45, -16, 11, 50),
    "BLUE":       (20, 60, -20, 20, -60, -20),
    "YELLOW":     (30, 69, -25, 16, 30, 124), # 修复A通道顺序错误
    "LIGHT_BLUE": (5, 62, -51, 43, -44, -12),
    "DEEP_BLUE":  (6,  30, -40, 26, -106, -31),
    "BLACK":      (0, 17, -20, -1, -5, 15),
}


# ---------- 色块过滤参数 ----------
MIN_PIXELS = 200
AREA_THRESHOLD = 200


# ---------- 发送频率 ----------
# 50ms = 20Hz，每秒20次，电控够用
SEND_EVERY_MS = 50


# ---------- 救援目标追踪参数 ----------
ROI_MARGIN = 60
STATIC_DIST = 6
STATIC_FRAMES = 10
LOST_FRAMES = 10


# ==========================================================
#  对外接口（函数）
# ==========================================================
def init_camera():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)  # 320*240
    sensor.skip_frames(time=2000)
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)


def find_color(img, color, roi=None):
    thr = THRESHOLDS.get(color)
    if thr is None:
        return None

    kwargs = {
        "pixels_threshold": MIN_PIXELS,
        "area_threshold": AREA_THRESHOLD,
        "merge": True,
    }
    if roi is not None:
        kwargs["roi"] = roi

    blobs = img.find_blobs([thr], **kwargs)
    if not blobs:
        return None

    b = max(blobs, key=lambda x: x.pixels())
    img.draw_rectangle(b.rect(), color=(0, 255, 0))
    img.draw_cross(b.cx(), b.cy(), color=(255, 0, 0))
    r = max(b.w(), b.h()) // 2
    return (b.cx(), b.cy(), r)


def parse_qr(payload):
    payload = payload.strip()
    if "+" in payload:
        parts = payload.split("+")
    elif len(payload) == 3:
        parts = list(payload)
    else:
        return None

    if len(parts) != 3:
        return None
    parts = [p.strip() for p in parts]
    a, b, c = parts

    if a not in BOMB_MAP or b not in RESCUE_MAP or c not in AREA_MAP:
        return None
    return (BOMB_MAP[a], RESCUE_MAP[b], AREA_MAP[c])


# ==========================================================
#  救援目标追踪
# ==========================================================
track = {
    "active": False,
    "locked": False,
    "cx": 0,
    "cy": 0,
    "r": 0,
    "static_cnt": 0,
    "lost_cnt": 0,
}


def reset_track():
    track["active"] = False
    track["locked"] = False
    track["static_cnt"] = 0
    track["lost_cnt"] = 0


def track_rescue(img, color):
    if track["locked"]:
        x = max(0, track["cx"] - ROI_MARGIN)
        y = max(0, track["cy"] - ROI_MARGIN)
        w = min(img.width() - x, ROI_MARGIN * 2)
        h = min(img.height() - y, ROI_MARGIN * 2)
        hit = find_color(img, color, roi=(x, y, w, h))

        if hit is None:
            track["lost_cnt"] += 1
            if track["lost_cnt"] >= LOST_FRAMES:
                reset_track()
                return None
            # 沿用旧坐标返回
            return (track["cx"], track["cy"], track["r"])
        track["lost_cnt"] = 0
        track["cx"], track["cy"], track["r"] = hit
        return hit

    if track["active"]:
        x = max(0, track["cx"] - ROI_MARGIN)
        y = max(0, track["cy"] - ROI_MARGIN)
        w = min(img.width() - x, ROI_MARGIN * 2)
        h = min(img.height() - y, ROI_MARGIN * 2)
        hit = find_color(img, color, roi=(x, y, w, h))
        if hit is None:
            hit = find_color(img, color)
    else:
        hit = find_color(img, color)

    if hit is None:
        track["lost_cnt"] += 1
        if track["lost_cnt"] >= LOST_FRAMES:
            track["active"] = False
            track["static_cnt"] = 0
        return None

    track["lost_cnt"] = 0
    cx, cy, r = hit
    if track["active"]:
        moved = abs(cx - track["cx"]) + abs(cy - track["cy"])
        if moved < STATIC_DIST:
            track["static_cnt"] += 1
            if track["static_cnt"] >= STATIC_FRAMES:
                track["locked"] = True
                print("[DBG] RESCUE 静止锁定")
        else:
            track["static_cnt"] = 0

    track["cx"], track["cy"], track["r"] = cx, cy, r
    track["active"] = True
    return hit


# ==========================================================
#  主程序
# ==========================================================
def main():
    init_camera()
    # 【电控协议：显式指定 8N1】
    uart = UART(UART_ID, baudrate=BAUD, bits=UART_BITS, parity=UART_PARITY, stop=UART_STOP)

    if TASK_OVERRIDE is not None:
        a, b, c = TASK_OVERRIDE
        bomb = BOMB_MAP.get(a)
        rescue = RESCUE_MAP.get(b)
        area = AREA_MAP.get(c)
        stage = "FIND"
        print("[DBG] DEBUG模式：排爆物=%s 救援=%s 安置区=%s" % (bomb, rescue, area))
    else:
        bomb = rescue = area = None
        stage = "SCAN"
        print("[DBG] 阶段1：等待扫码")

    clock = time.clock()
    last_send = time.ticks_ms()

    while True:
        clock.tick()
        img = sensor.snapshot()

        if stage == "SCAN":
            codes = img.find_qrcodes()
            if codes:
                payload = codes[0].payload()
                img.draw_rectangle(codes[0].rect(), color=(255, 0, 255))
                print("[DBG] 读到二维码：", payload)
                res = parse_qr(payload)
                if res is None:
                    print("[DBG] 二维码格式错误")
                else:
                    bomb, rescue, area = res
                    reset_track()
                    stage = "FIND"
                    print("[DBG] 解析成功：")
                    print("[DBG]   排爆物 =", bomb)
                    print("[DBG]   救援目标 =", rescue)
                    print("[DBG]   安置区 =", area)
            print("[DBG] SCAN fps=%.1f" % clock.fps())
            continue

        # 限速发送，不超过设定频率
        now = time.ticks_ms()
        if time.ticks_diff(now, last_send) < SEND_EVERY_MS:
            continue
        last_send = now

        # 【电控协议：每行严格 角色,颜色,cx,cy,r\n 】
        for role, color in (("BOMB", bomb), ("RESCUE", rescue), ("AREA", area)):
            if role == "RESCUE":
                hit = track_rescue(img, color)
            else:
                hit = find_color(img, color)

            if hit is None:
                line = "%s,%s,0,0,0\n" % (role, color)
            else:
                cx, cy, r = hit
                line = "%s,%s,%d,%d,%d\n" % (role, color, cx, cy, r)
            # 串口发送，保证带换行结束符
            uart.write(line)
            print("[DBG] TX:", line.strip())

        print("[DBG] FIND fps=%.1f" % clock.fps())


if __name__ == "__main__":
    main()
