"""视觉主程序 · 指令驱动版

==========================================================
设计思路
==========================================================
电控经过途经点的横胶带时，发一条指令告诉视觉"现在做哪个任务"。
视觉只负责"在当前任务下找当前该找的东西"，不自己判断阶段推进。

    ┌──────────┐
    │  上电     │
    └────┬─────┘
         ↓
    ┌──────────┐   扫到码 → 输出 "QR,3+2+1"
    │ SCAN 阶段 │   （三色存在内存里，等电控发 TASK）
    └────┬─────┘
         ↓ 电控发 TASK,xxx
    ┌──────────┐   按指令切换阈值库
    │ TRACK 阶段│   只找当前任务的目标
    └──────────┘   输出一行 "阶段,颜色,形状,cx,cy,r,静止"


==========================================================
串口协议
==========================================================
【下行】电控 → 视觉

    TASK,1A     切到库 1A：找排爆物（球）
    TASK,1B     切到库 1B：找排爆桶（黑色圆柱）
    TASK,2      切到库 2 ：找救援目标（圆台，带追踪）
    TASK,3      切到库 3 ：找安置区（球）
    STOP        停止上报
    RESET       清空追踪状态、回到 SCAN 阶段

【上行】视觉 → 电控

    扫码成功：  QR,<二维码原文>
    任务识别：  <阶段>,<颜色>,<形状>,<cx>,<cy>,<r>,<静止>

        阶段   ：1A / 1B / 2 / 3
        颜色   ：RED / GRN / BLU / YEL / LBL / DBL / BLK
        形状   ：CIR（圆）/ CYL（高大于宽的柱形）/ NON（没找到）
        cx,cy  ：画面像素坐标，320x240，中心是 (160,120)
        r      ：外接矩形长边的一半，粗略反映距离
        静止   ：1 = 已静止可以抓（只对任务 2 有意义），0 = 还在动

        没找到时：  1A,BLU,NON,0,0,0,0

==========================================================
标定说明
==========================================================
COLORS 是颜色阈值，七个颜色共用一套（颜色只跟光有关，不跟位置有关）。
LIB   是每个任务的尺寸和形状参数，**必须分别标定**（不同任务点距离角度不同）。

现场标定顺序：
    1. 先用 IDE 阈值编辑器把 COLORS 的七色测准
    2. 把目标放到各任务点的实际位置，看 IDE 上显示的 w / h / 像素数
    3. 按实测值调整 LIB 里对应任务的 max_w / max_h / max_px
"""

import sensor
import time
from machine import UART

# ==========================================================
#  串口配置
# ==========================================================
UART_ID = 3
BAUD = 115200
UART_BITS = 8
UART_PARITY = None
UART_STOP = 1

SEND_EVERY_MS = 50          # 上报频率 20Hz

DEBUG = True

# ==========================================================
#  颜色阈值（LAB）
# ==========================================================
# 格式：(L最小, L最大, A最小, A最大, B最小, B最大)
# ⚠️ 必须用 OpenMV IDE 的阈值编辑器现场采集，下面只是初始值

COLORS = {
    "RED":        (2, 39, 1, 50, -111, 24),
    "GREEN":      (5, 46, -45, -16, 11, 50),
    "BLUE":       (20, 60, -20, 20, -60, -20),
    "YELLOW":     (30, 69, -25, 16, 30, 124),
    "LIGHT_BLUE": (5, 62, -51, 43, -44, -12),
    "DEEP_BLUE":  (6, 30, -40, 26, -106, -31),
    "BLACK":      (0, 17, -20, -1, -5, 15),
}

# 输出用的三字母缩写（省带宽，也避免和形状字段混淆）
ABBR = {
    "RED":        "RED",
    "GREEN":      "GRN",
    "BLUE":       "BLU",
    "YELLOW":     "YEL",
    "LIGHT_BLUE": "LBL",
    "DEEP_BLUE":  "DBL",
    "BLACK":      "BLK",
}

# ==========================================================
#  二维码编码 -> 颜色名（跟规则一致）
# ==========================================================
BOMB_MAP = {"1": "BLUE", "2": "GREEN", "3": "RED"}

RESCUE_MAP = {
    "1": "RED",
    "2": "YELLOW",
    "3": "GREEN",
    "4": "LIGHT_BLUE",
    "5": "DEEP_BLUE",
    "6": "BLACK",
}

AREA_MAP = {"1": "RED", "2": "BLUE", "3": "BLACK"}

# ==========================================================
#  每个任务的阈值库
# ==========================================================
# color_src：
#     "bomb"   -> 用二维码解出来的排爆物颜色
#     "rescue" -> 用二维码解出来的救援目标颜色
#     "area"   -> 用二维码解出来的安置区颜色
#     其他字符串 -> 直接用这个颜色名（比如 "BLACK"）
#
# 尺寸参数含义：
#     min_px    ：色块至少多少像素
#     max_w/h   ：外接矩形宽/高上限，超过就认为不是目标
#     max_px    ：像素数上限
#     ratio_max ：长宽比上限（max(w,h)/min(w,h)），太扁的排除
#     out_shape ：输出给电控的形状名
#     track     ：是否启用 ROI 追踪（只有任务 2 用）

LIB = {
    "1A": {
        "color_src": "bomb",
        "min_px": 200,
        "max_w": 80,
        "max_h": 80,
        "max_px": 4000,
        "ratio_max": 1.20,
        "out_shape": "CIR",
        "track": False,
    },
    "1B": {
        "color_src": "BLACK",
        "min_px": 800,
        "max_w": 200,
        "max_h": 180,
        "max_px": 20000,
        "ratio_max": 1.60,
        "out_shape": "CIR",
        "track": False,
    },
    "2": {
        "color_src": "rescue",
        "min_px": 200,
        "max_w": 160,
        "max_h": 120,
        "max_px": 12000,
        "ratio_max": 1.80,
        "out_shape": "CYL",
        "track": True,
    },
    "3": {
        "color_src": "area",
        "min_px": 100,
        "max_w": 80,
        "max_h": 80,
        "max_px": 4000,
        "ratio_max": 1.20,
        "out_shape": "CIR",
        "track": False,
    },
}

# ==========================================================
#  追踪 / 静止判定参数
# ==========================================================
ROI_MARGIN = 60         # 追踪窗口半径（像素）
STATIC_FRAMES = 10      # 看过去多少帧
STILL_MOVE = 12         # 这 10 帧的累积位移小于它 = 静止
LOST_FRAMES = 10        # 连续多少帧丢失 = 放弃追踪

# ==========================================================
#  全局状态
# ==========================================================
mode = "SCAN"           # "SCAN" / "TRACK"
cur_task = None         # "1A" / "1B" / "2" / "3"
bomb_color = None
rescue_color = None
area_color = None

# 追踪状态
track = {
    "active": False,
    "locked": False,
    "cx": 0,
    "cy": 0,
    "r": 0,
    "hist": [],
    "lost_cnt": 0,
}

# 串口接收缓冲
RX_BUF_SIZE = 64
rx_buf = bytearray(RX_BUF_SIZE)
rx_idx = 0
rx_overflow = False


# ==========================================================
#  摄像头
# ==========================================================
def init_camera():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.skip_frames(time=2000)
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)
    sensor.set_auto_exposure(False)


# ==========================================================
#  二维码
# ==========================================================
def parse_qr(payload):
    """
    解析二维码内容，支持 "A+B+C" 和三位数字两种写法。
    返回 (bomb, rescue, area) 三个颜色名；格式不对返回 None。
    """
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
#  取色块
# ==========================================================
def find_color(img, color, cfg, roi=None):
    """
    在画面里找指定颜色、符合 cfg 尺寸/形状要求的最大色块。

    返回 (cx, cy, r) 或 None。
    """
    thr = COLORS.get(color)
    if thr is None:
        return None

    kwargs = {
        "pixels_threshold": cfg["min_px"],
        "area_threshold": cfg["min_px"],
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
        if w == 0 or h == 0:
            continue

        if w > cfg["max_w"] or h > cfg["max_h"]:
            continue
        if b.pixels() > cfg["max_px"]:
            continue

        ratio = max(w, h) / float(min(w, h))
        if ratio > cfg["ratio_max"]:
            continue

        img.draw_rectangle(b.rect(), color=(0, 255, 0))
        img.draw_cross(b.cx(), b.cy(), color=(255, 0, 0))
        return (b.cx(), b.cy(), max(w, h) // 2)

    return None


# ==========================================================
#  追踪（只有任务 2 用）
# ==========================================================
def reset_track():
    track["active"] = False
    track["locked"] = False
    track["hist"] = []
    track["lost_cnt"] = 0


def update_still(cx, cy):
    """累积位移判定：过去 N 帧的总位移小于阈值 = 静止"""
    track["hist"].append((cx, cy))
    while len(track["hist"]) > STATIC_FRAMES:
        track["hist"].pop(0)

    if len(track["hist"]) < STATIC_FRAMES:
        return False

    old_cx, old_cy = track["hist"][0]
    moved = abs(cx - old_cx) + abs(cy - old_cy)
    return moved < STILL_MOVE


def track_rescue(img, color, cfg):
    """
    ROI 追踪 + 静止判定。
    返回 (cx, cy, r, still) 或 None。
    """

    # ---------- 已锁定：只在锁定点附近确认还在 ----------
    if track["locked"]:
        x = max(0, track["cx"] - ROI_MARGIN)
        y = max(0, track["cy"] - ROI_MARGIN)
        w = min(img.width() - x, ROI_MARGIN * 2)
        h = min(img.height() - y, ROI_MARGIN * 2)

        hit = find_color(img, color, cfg, roi=(x, y, w, h))

        if hit is None:
            track["lost_cnt"] += 1
            if track["lost_cnt"] >= LOST_FRAMES:
                reset_track()
                return None
            return (track["cx"], track["cy"], track["r"], True)

        track["lost_cnt"] = 0
        cx, cy, r = hit
        track["cx"], track["cy"], track["r"] = cx, cy, r
        return (cx, cy, r, True)

    # ---------- 未锁定：全图搜 或 ROI 追踪 ----------
    if track["active"]:
        x = max(0, track["cx"] - ROI_MARGIN)
        y = max(0, track["cy"] - ROI_MARGIN)
        w = min(img.width() - x, ROI_MARGIN * 2)
        h = min(img.height() - y, ROI_MARGIN * 2)

        hit = find_color(img, color, cfg, roi=(x, y, w, h))
        if hit is None:
            hit = find_color(img, color, cfg)
    else:
        hit = find_color(img, color, cfg)

    if hit is None:
        track["lost_cnt"] += 1
        if track["lost_cnt"] >= LOST_FRAMES:
            track["active"] = False
            track["hist"] = []
        return None

    track["lost_cnt"] = 0
    cx, cy, r = hit

    still = False
    if track["active"]:
        still = update_still(cx, cy)
        if still and not track["locked"]:
            print("[DBG] 目标静止，可以抓")
        elif (not still) and track["locked"]:
            print("[DBG] 目标又动了")

    track["locked"] = still
    track["cx"], track["cy"], track["r"] = cx, cy, r
    track["active"] = True

    return (cx, cy, r, still)


# ==========================================================
#  串口
# ==========================================================
def send_raw(uart, text):
    uart.write((text + "\n").encode("ascii"))
    if DEBUG:
        print("[TX]", text)


def uart_get_cmd(uart):
    """
    逐字节接收，遇换行返回一条指令（已转大写）。
    返回 None = 还没攒够；"" = 收到但有误；"XXX" = 完整指令
    """
    global rx_idx, rx_overflow

    while uart.any():
        c = uart.read(1)
        if not c:
            break

        ch = c[0]

        if ch == 10:                       # '\n'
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

        elif ch == 13:                     # '\r'
            continue

        else:
            if rx_idx < RX_BUF_SIZE - 1:
                rx_buf[rx_idx] = ch
                rx_idx += 1
            else:
                rx_overflow = True

    return None


# ==========================================================
#  任务分发
# ==========================================================
def resolve_color(src):
    """把 LIB 里的 color_src 翻译成实际颜色名"""
    if src == "bomb":
        return bomb_color
    if src == "rescue":
        return rescue_color
    if src == "area":
        return area_color
    return src


def detect(img, task):
    """
    按任务号检测目标。
    返回 (color, shape, cx, cy, r, still) 或 None
    """
    cfg = LIB[task]
    color = resolve_color(cfg["color_src"])

    if color is None:
        return None

    if cfg["track"]:
        hit = track_rescue(img, color, cfg)
        if hit is None:
            return None
        cx, cy, r, still = hit
        return (color, cfg["out_shape"], cx, cy, r, 1 if still else 0)

    hit = find_color(img, color, cfg)
    if hit is None:
        return None

    cx, cy, r = hit
    return (color, cfg["out_shape"], cx, cy, r, 0)


# ==========================================================
#  主程序
# ==========================================================
def main():
    global mode, cur_task, bomb_color, rescue_color, area_color

    init_camera()

    uart = UART(
        UART_ID,
        baudrate=BAUD,
        bits=UART_BITS,
        parity=UART_PARITY,
        stop=UART_STOP,
    )

    clock = time.clock()
    last_send = time.ticks_ms()

    print("[DBG] 等待扫码")

    while True:
        clock.tick()
        img = sensor.snapshot()

        # ---------------- 处理下行指令 ----------------
        while True:
            cmd = uart_get_cmd(uart)
            if cmd is None:
                break
            if not cmd:
                continue

            print("[RX]", cmd)

            if cmd.startswith("TASK,"):
                task = cmd[5:].strip()

                if task not in LIB:
                    send_raw(uart, "ERR,BAD_TASK")
                    continue

                if bomb_color is None:
                    send_raw(uart, "ERR,NO_QR")
                    continue

                cur_task = task
                mode = "TRACK"
                reset_track()
                last_send = time.ticks_ms() - SEND_EVERY_MS
                print("[DBG] 切到任务", task)

            elif cmd == "STOP":
                mode = "SCAN"
                cur_task = None
                reset_track()
                print("[DBG] 停止上报，回到扫码")

            elif cmd == "RESET":
                reset_track()
                mode = "SCAN"
                cur_task = None
                bomb_color = None
                rescue_color = None
                area_color = None
                print("[DBG] 复位")

            else:
                print("[DBG] 未知指令")

        # ---------------- SCAN：扫码 ----------------
        if mode == "SCAN":
            codes = img.find_qrcodes()
            if codes:
                payload = codes[0].payload()
                img.draw_rectangle(codes[0].rect(), color=(255, 0, 255))

                res = parse_qr(payload)
                if res is None:
                    print("[DBG] 二维码格式错误:", payload)
                else:
                    bomb_color, rescue_color, area_color = res
                    send_raw(uart, "QR," + payload)
                    print("[DBG] 扫码成功:", payload)
                    print("[DBG]   排爆物 =", bomb_color)
                    print("[DBG]   救援目标 =", rescue_color)
                    print("[DBG]   安置区 =", area_color)

            print("[DBG] SCAN fps=%.1f" % clock.fps())
            continue

        # ---------------- TRACK：识别当前任务 ----------------
        if cur_task is None:
            continue

        now = time.ticks_ms()
        if time.ticks_diff(now, last_send) < SEND_EVERY_MS:
            continue
        last_send = now

        result = detect(img, cur_task)

        if result is None:
            color = resolve_color(LIB[cur_task]["color_src"])
            if color is None:
                color = "NON"
            send_raw(uart, "%s,%s,NON,0,0,0,0"
                     % (cur_task, ABBR.get(color, "NON")))
        else:
            color, shape, cx, cy, r, still = result
            send_raw(uart, "%s,%s,%s,%d,%d,%d,%d"
                     % (cur_task, ABBR.get(color, "NON"), shape,
                        cx, cy, r, still))

        print("[DBG] TRACK fps=%.1f | task=%s" % (clock.fps(), cur_task))


if __name__ == "__main__":
    main()
