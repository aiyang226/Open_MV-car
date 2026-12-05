# ==========================================================
#  OpenMV 视觉 <-> 电控 串口通信协议（3行版，小球颜色识别，不发BALL）
#  硬件：UART3，115200，8N1，每条消息 \n 结尾
#  发送时机：扫码成功进入 FIND 阶段后，每 50ms 发一帧，共 3 行
#
#  每行格式： 角色名,颜色名,cx,cy,r\n
#    角色名：  BOMB / RESCUE / AREA
#    颜色名：  BLUE / GREEN / RED / YELLOW / LIGHT_BLUE / DEEP_BLUE / BLACK
#    cx,cy：   目标中心像素坐标，QVGA 320x240，画面中心是 (160,120)
#    r：       外接矩形长边一半，粗略表示距离
#    未检测到： cx,cy,r 全部填 0,0,0
# ==========================================================

import sensor
import time
from machine import UART

# ==========================================================
#  配 置 区
# ==========================================================
UART_ID = 3
BAUD = 115200
UART_BITS = 8
UART_PARITY = None
UART_STOP = 1

TASK_OVERRIDE = None

BOMB_MAP = {
    "1": "BLUE",
    "2": "GREEN",
    "3": "RED",
}

RESCUE_MAP = {
    "1": "RED",
    "2": "YELLOW",
    "3": "GREEN",
    "4": "LIGHT_BLUE",
    "5": "DEEP_BLUE",
    "6": "BLACK",
}

AREA_MAP = {
    "1": "RED",
    "2": "BLUE",
    "3": "BLACK",
}

THRESHOLDS = {
    "RED":        (2, 39, 1, 50, -111, 24),
    "GREEN":      (5, 46, -45, -16, 11, 50),
    "BLUE":       (20, 60, -20, 20, -60, -20),
    "YELLOW":     (30, 69, -25, 16, 30, 124),
    "LIGHT_BLUE": (5, 62, -51, 43, -44, -12),
    "DEEP_BLUE":  (6,  30, -40, 26, -106, -31),
    "BLACK":      (0, 17, -20, -1, -5, 15),
}

# ========== 小球颜色阈值（你自己改成场上小球实际颜色） ==========
BALL_COLOR = "YELLOW"
BALL_MIN_PIXELS = 60
BALL_AREA_THRESHOLD = 60

MIN_PIXELS = 200
AREA_THRESHOLD = 200
SEND_EVERY_MS = 50          # 20Hz 发送频率

ROI_MARGIN = 60
STATIC_DIST = 6
STATIC_FRAMES = 10
LOST_FRAMES = 10

# 是否只在安置区色块范围内搜索小球
BALL_SEARCH_IN_AREA_ROI = True
# 如果安置区没找到，是否全局兜底搜小球
BALL_SEARCH_FALLBACK = False

# ==========================================================
#  对外接口
# ==========================================================
def init_camera():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)    # 320 x 240
    sensor.skip_frames(time=2000)
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)

def find_color(img, color, roi=None, min_pixels=None, area_thr=None):
    thr = THRESHOLDS.get(color)
    if thr is None:
        return None

    if min_pixels is None:
        min_pixels = MIN_PIXELS
    if area_thr is None:
        area_thr = AREA_THRESHOLD

    kwargs = {
        "pixels_threshold": min_pixels,
        "area_threshold": area_thr,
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
    # 返回 (cx, cy, r, rect)
    return (b.cx(), b.cy(), r, b.rect())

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

# -------------------------- 小球颜色识别（替代霍夫圆） --------------------------
def find_ball_color(img, area_rect=None):
    roi = None
    if BALL_SEARCH_IN_AREA_ROI and area_rect is not None:
        roi = area_rect
    if roi is None and BALL_SEARCH_IN_AREA_ROI and not BALL_SEARCH_FALLBACK:
        return None

    hit = find_color(img, BALL_COLOR, roi=roi, min_pixels=BALL_MIN_PIXELS, area_thr=BALL_AREA_THRESHOLD)
    if hit is not None:
        cx, cy, r, _ = hit
        img.draw_rectangle((cx-8, cy-8, 16, 16), color=(255,255,0))
        return (cx, cy, r)
    return None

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
            return (track["cx"], track["cy"], track["r"], None)
        track["lost_cnt"] = 0
        cx, cy, r, _ = hit
        track["cx"], track["cy"], track["r"] = cx, cy, r
        return (cx, cy, r, None)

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
    cx, cy, r, _ = hit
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
    return (cx, cy, r, None)

# ==========================================================
#  串口发送封装
# ==========================================================
def send_line(uart, role, color, cx, cy, r):
    """统一发送一行： 角色名,颜色名,cx,cy,r\\n"""
    line = f"{role},{color},{cx},{cy},{r}\n"
    uart.write(line)
    print("[DBG] TX:", line.strip())

# ==========================================================
#  主程序
# ==========================================================
def main():
    init_camera()
    uart = UART(UART_ID, baudrate=BAUD, bits=UART_BITS,
                parity=UART_PARITY, stop=UART_STOP)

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

        # ---------------- 扫码阶段 ----------------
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

        # ---------------- 识别阶段：限频发送 ----------------
        now = time.ticks_ms()
        if time.ticks_diff(now, last_send) < SEND_EVERY_MS:
            continue
        last_send = now

        area_rect = None
        ball_info = None

        # 1) BOMB
        hit_bomb = find_color(img, bomb)
        if hit_bomb is not None:
            cx, cy, r, _ = hit_bomb
            send_line(uart, "BOMB", bomb, cx, cy, r)
        else:
            send_line(uart, "BOMB", bomb, 0, 0, 0)

        # 2) RESCUE（带追踪锁定）
        hit_rescue = track_rescue(img, rescue)
        if hit_rescue is not None:
            cx, cy, r, _ = hit_rescue
            send_line(uart, "RESCUE", rescue, cx, cy, r)
        else:
            send_line(uart, "RESCUE", rescue, 0, 0, 0)

        # 3) AREA（拿到 rect 给小球颜色识别）
        hit_area = find_color(img, area)
        if hit_area is not None:
            cx, cy, r, area_rect = hit_area
            send_line(uart, "AREA", area, cx, cy, r)
        else:
            send_line(uart, "AREA", area, 0, 0, 0)

        # 小球颜色识别（只内部识别绘图，不发送给电控）
        ball_info = find_ball_color(img, area_rect)
        if ball_info is not None:
            bx, by, br = ball_info
            print("[DBG] 安置区内小球：", bx, by, br)

        print("[DBG] FIND fps=%.1f" % clock.fps())

if __name__ == "__main__":
    main()
