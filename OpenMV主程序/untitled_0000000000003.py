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

MIN_PIXELS = 200
AREA_THRESHOLD = 200
SEND_EVERY_MS = 50

ROI_MARGIN = 60
STATIC_DIST = 6
STATIC_FRAMES = 10
LOST_FRAMES = 10

# -------------------------- 【新增：小球霍夫圆检测参数】 --------------------------
# 小球圆形检测，只在安置区附近找，减少误检、提速
BALL_CIRCLE_R_MIN = 8    # 小球最小半径（像素）
BALL_CIRCLE_R_MAX = 40   # 小球最大半径（像素）
BALL_CIRCLE_THRESHOLD = 200 # 霍夫阈值，越大越不容易误检，但容易漏检
# 是否只在安置区色块范围内搜索小球（强烈建议True，大幅减少背景干扰）
BALL_SEARCH_IN_AREA_ROI = True
# 如果安置区没找到，是否全局搜小球
BALL_SEARCH_FALLBACK = False

# -------------------------- 排爆桶参数 --------------------------
BARREL_COLOR = "BLACK"       # 桶是黑色的
BARREL_MIN_PIXELS = 800      # 太小的黑色块（胶带碎段）不要
BARREL_MAX_PIXELS = 20000    # 太大的（黑坡道、大片暗区）不要
BARREL_MAX_W = 200           # 再大就不是桶了
BARREL_MAX_H = 180
BARREL_MAX_RATIO = 1.6       # 长宽比上限：太扁的是黑胶带

# ==========================================================
#  对外接口
# ==========================================================
def init_camera():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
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
    return (b.cx(), b.cy(), r, b.rect()) # 额外返回rect，给小球搜索用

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

# -------------------------- 【新增：寻找小球圆形】 --------------------------
def find_ball_circle(img, area_rect=None):
    """
    霍夫圆检测小球
    :param area_rect: 安置区的矩形 (x,y,w,h)，优先在这个roi里搜圆
    :return (cx, cy, r) 或者 None
    """
    roi = None
    if BALL_SEARCH_IN_AREA_ROI and area_rect is not None:
        roi = area_rect
    elif not BALL_SEARCH_FALLBACK:
        return None

    # find_circles 霍夫圆检测
    circles = img.find_circles(
        roi=roi,
        threshold=BALL_CIRCLE_THRESHOLD,
        x_margin=10,
        y_margin=10,
        r_margin=10,
        r_min=BALL_CIRCLE_R_MIN,
        r_max=BALL_CIRCLE_R_MAX
    )
    if not circles:
        return None
    # 取半径最大的圆（最靠前的小球）
    circle = max(circles, key=lambda c: c.r())
    # 画圆调试
    img.draw_circle(circle.x(), circle.y(), circle.r(), color=(255, 255, 0))
    img.draw_cross(circle.x(), circle.y(), color=(255, 255, 0))
    return (circle.x(), circle.y(), circle.r())

# ==========================================================
#  排爆桶识别
# ==========================================================
def find_barrel(img):
    """
    找排爆桶（黑色圆柱）。

    为什么不能直接用 find_color("BLACK")：
        场地上还有黑胶带、黑色坡道，都是黑色。
        所以这里加了尺寸上限 + 长宽比过滤，把"过大的"和"过扁的"排除掉。

    返回 (cx, cy, r)；找不到返回 None。
    """
    thr = THRESHOLDS.get(BARREL_COLOR)
    if thr is None:
        return None

    blobs = img.find_blobs(
        [thr],
        pixels_threshold=BARREL_MIN_PIXELS,
        area_threshold=BARREL_MIN_PIXELS,
        merge=True,
    )
    if not blobs:
        return None

    # 从大到小试，取第一个通过尺寸/形状检查的
    blobs.sort(key=lambda x: x.pixels(), reverse=True)

    for b in blobs:
        w = b.w()
        h = b.h()
        if w == 0 or h == 0:
            continue

        # 太大 -> 是黑坡道或大片黑色背景，不是桶
        if w > BARREL_MAX_W or h > BARREL_MAX_H:
            continue
        if b.pixels() > BARREL_MAX_PIXELS:
            continue

        # 桶是近似圆形的俯视轮廓，太扁的（黑胶带）排除
        ratio = max(w, h) / float(min(w, h))
        if ratio > BARREL_MAX_RATIO:
            continue

        img.draw_rectangle(b.rect(), color=(255, 255, 0))
        img.draw_cross(b.cx(), b.cy(), color=(0, 255, 255))
        return (b.cx(), b.cy(), max(w, h) // 2)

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
#  主程序
# ==========================================================
def main():
    init_camera()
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

        now = time.ticks_ms()
        if time.ticks_diff(now, last_send) < SEND_EVERY_MS:
            continue
        last_send = now

        # 存安置区的rect，给小球搜索用
        area_rect = None
        send_lines = []

        # 1. BOMB
        hit_bomb = find_color(img, bomb)
        if hit_bomb is not None:
            cx, cy, r, _ = hit_bomb
            line = f"BOMB,{bomb},{cx},{cy},{r}\n"
        else:
            line = f"BOMB,{bomb},0,0,0\n"
        send_lines.append(line)

        # 2. BARREL 排爆桶（黑色圆柱）
        hit_barrel = find_barrel(img)
        if hit_barrel is not None:
            bx, by, br = hit_barrel
            line = f"BARREL,{BARREL_COLOR},{bx},{by},{br}\n"
        else:
            line = f"BARREL,{BARREL_COLOR},0,0,0\n"
        send_lines.append(line)

        # 3. RESCUE
        hit_rescue = track_rescue(img, rescue)
        if hit_rescue is not None:
            cx, cy, r, _ = hit_rescue
            line = f"RESCUE,{rescue},{cx},{cy},{r}\n"
        else:
            line = f"RESCUE,{rescue},0,0,0\n"
        send_lines.append(line)

        # 3. AREA 安置区，拿到rect传给小球检测
        hit_area = find_color(img, area)
        if hit_area is not None:
            cx, cy, r, area_rect = hit_area
            line = f"AREA,{area},{cx},{cy},{r}\n"
        else:
            line = f"AREA,{area},0,0,0\n"
        send_lines.append(line)

        # 4. 【新增】小球圆 BALL
        hit_ball = find_ball_circle(img, area_rect)
        if hit_ball is not None:
            cx, cy, r = hit_ball
            line = f"BALL,NONE,{cx},{cy},{r}\n"
        else:
            line = f"BALL,NONE,0,0,0\n"
        send_lines.append(line)

        # 一次性全部发串口
        for l in send_lines:
            uart.write(l)
            print("[DBG] TX:", l.strip())

        print("[DBG] FIND fps=%.1f" % clock.fps())

if __name__ == "__main__":
    main()
