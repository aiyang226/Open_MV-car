"""
weixin4.py  ——  在 weixin3.py 基础上，只改了「静止判定」

相对 weixin3.py 的改动：
    1. 参数区：STATIC_DIST 换成 STILL_MOVE
    2. track 字典：static_cnt 换成 hist（历史队列）
    3. reset_track：同步改
    4. 静止判定：从「单帧位移 < 6」改成「过去 10 帧累积位移 < 12」
    5. 三个 return：多返回一个 still 状态
    6. send_line：多一个 still 参数（第 6 个字段）
    7. detect_and_send：RESCUE 带上 still，其余默认 0

为什么改：
    旧方法比「上一帧」，转盘 10 秒一圈时目标每帧只动约 3 像素，
    3 < 6，会被误判成「静止」-> 电控在转盘还在转时伸爪 -> 抓空。

    新方法比「10 帧前」：
        转盘在转：10 帧累积约 30 像素 > 12 -> 正确识别为「在动」
        转盘真停：10 帧累积 0~10 像素 < 12 -> 正确识别为「静止」

串口输出变成 6 个字段：
    BOMB,BLUE,160,120,35,0
    RESCUE,YELLOW,200,100,40,1      <- 最后一位 1 = 已静止，可以抓
    AREA,RED,80,180,25,0

⚠️ 已知问题（本次未改，仍与 weixin3.py 相同）：
    · RED / GREEN 的 B 范围是 B_min > B_max（空区间），这两个颜色匹配不到
    · 圆台的形状过滤只有上限没有下限，球也会通过
    · BALL_COLOR = "YELLOW"，但安置区没有黄色球，这段是死代码
"""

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
    "5": "BLUE",
    "6": "BLACK",
}

AREA_MAP = {
    "1": "RED",
    "2": "LIGHT_BLUE",
    "3": "BLACK",
}

THRESHOLDS = {
    # 注意：RED/GREEN 的 B 范围目前是 B_min > B_max，
    # 这里按你原值保留，建议先用 OpenMV IDE 确认。
    "RED":        (5, 47, 20, 89, 51, 10),
    "GREEN":      (15, 67, -56, -24, 61, 14),
    "BLUE":       (7, 23, -5, 96, -61, -10),
    "YELLOW":     (30, 69, -25, 16, 30, 124),
    "LIGHT_BLUE": (22, 88, -60, 70, -69, -16),
    "BLACK":      (0, 17, -20, -1, -5, 15),
}

# ========== 小球颜色阈值 ==========
BALL_COLOR = "YELLOW"
BALL_MIN_PIXELS = 60
BALL_AREA_THRESHOLD = 60

MIN_PIXELS = 200
AREA_THRESHOLD = 200
SEND_EVERY_MS = 50

ROI_MARGIN = 60

# ---------------- 静止判定参数（本次改动） ----------------
STATIC_FRAMES = 10       # 看过去多少帧
STILL_MOVE = 12          # 这 10 帧的累积位移小于这个值 = 静止
                         # 经验：静止抖动 0~10 像素，慢速转动 25~40 像素

LOST_FRAMES = 10

BALL_SEARCH_IN_AREA_ROI = True
BALL_SEARCH_FALLBACK = False

# ---------------- 形状过滤参数 ----------------
BALL_SHAPE_RATIO_MAX = 1.15
CYLINDER_SHAPE_RATIO_MAX = 1.6

# ---------------- 尺寸上限：只保留小目标 ----------------
BALL_MAX_W = 80
BALL_MAX_H = 80
BALL_MAX_PIXELS = 4000
BALL_MAX_R = 40

CYLINDER_MAX_W = 160
CYLINDER_MAX_H = 120
CYLINDER_MAX_PIXELS = 12000
CYLINDER_MAX_R = 80

DEBUG_SIZE = False

# ---------------- 双向通信 ----------------
RX_BUF_SIZE = 64
rx_buf = bytearray(RX_BUF_SIZE)
rx_idx = 0
rx_overflow = False

DEBUG = True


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
    sensor.set_auto_exposure(False)


def find_color_with_shape(img, color, roi=None, min_pixels=None,
                          area_thr=None, shape_type="ball"):
    thr = THRESHOLDS.get(color)
    if thr is None:
        return None

    if min_pixels is None:
        min_pixels = MIN_PIXELS
    if area_thr is None:
        area_thr = AREA_THRESHOLD

    if shape_type == "ball":
        max_w = BALL_MAX_W
        max_h = BALL_MAX_H
        max_pixels = BALL_MAX_PIXELS
        max_r = BALL_MAX_R
        ratio_limit = BALL_SHAPE_RATIO_MAX
    else:
        max_w = CYLINDER_MAX_W
        max_h = CYLINDER_MAX_H
        max_pixels = CYLINDER_MAX_PIXELS
        max_r = CYLINDER_MAX_R
        ratio_limit = CYLINDER_SHAPE_RATIO_MAX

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

    blobs.sort(key=lambda x: x.pixels(), reverse=True)

    for b in blobs:
        w = b.w()
        h = b.h()
        px = b.pixels()

        if w == 0 or h == 0:
            continue

        if w > max_w or h > max_h:
            if DEBUG_SIZE:
                print("[DBG] reject big wh:", b.rect(), "px=", px)
            continue

        if px > max_pixels:
            if DEBUG_SIZE:
                print("[DBG] reject big pixels:", b.rect(), "px=", px)
            continue

        r = max(w, h) // 2
        if r > max_r:
            if DEBUG_SIZE:
                print("[DBG] reject big r:", b.rect(), "r=", r)
            continue

        ratio = max(w, h) / min(w, h)
        if ratio <= ratio_limit:
            img.draw_rectangle(b.rect(), color=(0, 255, 0))
            img.draw_cross(b.cx(), b.cy(), color=(255, 0, 0))
            return (b.cx(), b.cy(), r, b.rect())

    return None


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


def find_ball_color(img, area_rect=None):
    roi = None
    if BALL_SEARCH_IN_AREA_ROI and area_rect is not None:
        roi = area_rect

    if roi is None and BALL_SEARCH_IN_AREA_ROI and not BALL_SEARCH_FALLBACK:
        return None

    hit = find_color_with_shape(
        img,
        BALL_COLOR,
        roi=roi,
        min_pixels=BALL_MIN_PIXELS,
        area_thr=BALL_AREA_THRESHOLD,
        shape_type="ball",
    )

    if hit is not None:
        cx, cy, r, _ = hit
        img.draw_rectangle((cx - 8, cy - 8, 16, 16), color=(255, 255, 0))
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
    "hist": [],          # 最近 STATIC_FRAMES 帧的 (cx, cy)
    "lost_cnt": 0,
}


def reset_track():
    track["active"] = False
    track["locked"] = False
    track["hist"] = []
    track["lost_cnt"] = 0


def update_still(cx, cy):
    """
    把当前位置推进历史队列，判断是否静止。

    返回 True  = 静止（过去 N 帧几乎没动）
         False = 还在动，或者数据还不够
    """
    track["hist"].append((cx, cy))
    while len(track["hist"]) > STATIC_FRAMES:
        track["hist"].pop(0)

    if len(track["hist"]) < STATIC_FRAMES:
        return False

    old_cx, old_cy = track["hist"][0]
    moved = abs(cx - old_cx) + abs(cy - old_cy)
    return moved < STILL_MOVE


def track_rescue(img, color):
    if track["locked"]:
        x = max(0, track["cx"] - ROI_MARGIN)
        y = max(0, track["cy"] - ROI_MARGIN)
        w = min(img.width() - x, ROI_MARGIN * 2)
        h = min(img.height() - y, ROI_MARGIN * 2)

        hit = find_color_with_shape(
            img, color, roi=(x, y, w, h), shape_type="cylinder"
        )

        if hit is None:
            track["lost_cnt"] += 1
            if track["lost_cnt"] >= LOST_FRAMES:
                reset_track()
                return None
            return (track["cx"], track["cy"], track["r"], None,
                    track["locked"])

        track["lost_cnt"] = 0
        cx, cy, r, _ = hit
        track["cx"], track["cy"], track["r"] = cx, cy, r
        return (cx, cy, r, None, track["locked"])

    if track["active"]:
        x = max(0, track["cx"] - ROI_MARGIN)
        y = max(0, track["cy"] - ROI_MARGIN)
        w = min(img.width() - x, ROI_MARGIN * 2)
        h = min(img.height() - y, ROI_MARGIN * 2)

        hit = find_color_with_shape(
            img, color, roi=(x, y, w, h), shape_type="cylinder"
        )
        if hit is None:
            hit = find_color_with_shape(
                img, color, shape_type="cylinder"
            )
    else:
        hit = find_color_with_shape(img, color, shape_type="cylinder")

    if hit is None:
        track["lost_cnt"] += 1
        if track["lost_cnt"] >= LOST_FRAMES:
            track["active"] = False
            track["hist"] = []
        return None

    track["lost_cnt"] = 0
    cx, cy, r, _ = hit

    # ---------- 静止判定（累积位移法） ----------
    if track["active"]:
        was_locked = track["locked"]
        still = update_still(cx, cy)

        if still and not was_locked:
            print("[DBG] RESCUE 静止锁定")
        elif (not still) and was_locked:
            print("[DBG] RESCUE 又开始动了，解除锁定")

        track["locked"] = still

    track["cx"], track["cy"], track["r"] = cx, cy, r
    track["active"] = True
    return (cx, cy, r, None, track["locked"])


# ==========================================================
#  串口发送
# ==========================================================
def send_line(uart, role, color, cx, cy, r, still=0):
    line = f"{role},{color},{cx},{cy},{r},{still}\n"
    uart.write(line.encode("ascii"))
    if DEBUG:
        print("[DBG] TX:", line.strip())


def send_zero(uart, bomb, rescue, area):
    if bomb is None or rescue is None or area is None:
        return

    send_line(uart, "BOMB", bomb, 0, 0, 0, 0)
    send_line(uart, "RESCUE", rescue, 0, 0, 0, 0)
    send_line(uart, "AREA", area, 0, 0, 0, 0)


def detect_and_send(uart, img, bomb, rescue, area):
    if bomb is None or rescue is None or area is None:
        return

    area_rect = None

    hit_bomb = find_color_with_shape(img, bomb, shape_type="ball")
    if hit_bomb is not None:
        cx, cy, r, _ = hit_bomb
        send_line(uart, "BOMB", bomb, cx, cy, r, 0)
    else:
        send_line(uart, "BOMB", bomb, 0, 0, 0, 0)

    hit_rescue = track_rescue(img, rescue)
    if hit_rescue is not None:
        cx, cy, r, _, still = hit_rescue
        send_line(uart, "RESCUE", rescue, cx, cy, r, 1 if still else 0)
    else:
        send_line(uart, "RESCUE", rescue, 0, 0, 0, 0)

    hit_area = find_color_with_shape(img, area, shape_type="ball")
    if hit_area is not None:
        cx, cy, r, area_rect = hit_area
        send_line(uart, "AREA", area, cx, cy, r, 0)
    else:
        send_line(uart, "AREA", area, 0, 0, 0, 0)

    ball_info = find_ball_color(img, area_rect)
    if ball_info is not None:
        bx, by, br = ball_info
        print("[DBG] 安置区内小球：", bx, by, br)


# ==========================================================
#  串口接收指令
# ==========================================================
def uart_get_cmd(uart):
    global rx_idx, rx_overflow

    while uart.any():
        c = uart.read(1)
        if not c:
            break

        ch = c[0]

        if ch == 10:  # '\n'
            if rx_overflow:
                rx_idx = 0
                rx_overflow = False
                return ""

            try:
                cmd = bytes(rx_buf[:rx_idx]).decode("ascii")
                cmd = cmd.strip().upper()
            except Exception:
                cmd = ""

            rx_idx = 0
            return cmd

        elif ch == 13:  # '\r'
            continue

        else:
            if rx_idx < RX_BUF_SIZE - 1:
                rx_buf[rx_idx] = ch
                rx_idx += 1
            else:
                rx_overflow = True

    return None


# ==========================================================
#  主程序
# ==========================================================
def main():
    init_camera()

    uart = UART(
        UART_ID,
        baudrate=BAUD,
        bits=UART_BITS,
        parity=UART_PARITY,
        stop=UART_STOP,
    )

    if TASK_OVERRIDE is not None:
        a, b, c = TASK_OVERRIDE
        bomb = BOMB_MAP.get(a)
        rescue = RESCUE_MAP.get(b)
        area = AREA_MAP.get(c)
        stage = "FIND"
        print("[DBG] DEBUG模式：排爆物=%s 救援=%s 安置区=%s"
              % (bomb, rescue, area))
    else:
        bomb = rescue = area = None
        stage = "SCAN"
        print("[DBG] 阶段1：等待扫码")

    clock = time.clock()
    last_send = time.ticks_ms()

    # START / STOP 控制是否周期上报
    enable_send = True

    while True:
        clock.tick()
        img = sensor.snapshot()

        # ---------------- 处理 STM32 指令 ----------------
        while True:
            cmd = uart_get_cmd(uart)
            if cmd is None:
                break

            if not cmd:
                continue

            print("[DBG] RX FROM STM32:", cmd)

            if cmd == "START":
                enable_send = True
                last_send = time.ticks_ms() - SEND_EVERY_MS
                print("[DBG] CMD START")

            elif cmd == "STOP":
                enable_send = False
                print("[DBG] CMD STOP")

            elif cmd == "RESET":
                reset_track()
                enable_send = True
                if stage == "FIND":
                    send_zero(uart, bomb, rescue, area)
                last_send = time.ticks_ms() - SEND_EVERY_MS
                print("[DBG] CMD RESET")

            elif cmd == "GET":
                if stage == "FIND" and bomb is not None:
                    detect_and_send(uart, img, bomb, rescue, area)
                    last_send = time.ticks_ms()
                    print("[DBG] CMD GET -> one frame")
                else:
                    print("[DBG] CMD GET ignored: not ready")

            else:
                print("[DBG] unknown cmd:", cmd)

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

        # ---------------- 识别阶段 ----------------
        if not enable_send:
            continue

        now = time.ticks_ms()
        if time.ticks_diff(now, last_send) < SEND_EVERY_MS:
            continue

        last_send = now

        detect_and_send(uart, img, bomb, rescue, area)

        print("[DBG] FIND fps=%.1f" % clock.fps())


if __name__ == "__main__":
    main()
