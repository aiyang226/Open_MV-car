"""：
1. 扫码
2. 颜色识别
3. 追踪救援目标
串口输出：
COLORNAME,x,y,r
找不到：COLORNAME,0,0,0
"""

import csi
import time
from machine import UART
import math

# ==================== 配置 ====================
UART_ID = 3          # H7: UART3 = P4(TX)/P5(RX)
BAUD = 115200
TASK_OVERRIDE = None
# A 排爆物编码 -> 颜色名
BOMB_COLOR_MAP = {
    "1": "BLUE",
    "2": "GREEN",
    "3": "RED",
}
# B 救援目标编码 -> 颜色名（圆台）
TARGET_COLOR_MAP = {
    "1": "RED",
    "2": "YELLOW",
    "3": "GREEN",
    "4": "LIGHT_BLUE",
    "5": "DEEP_BLUE",
    "6": "BLACK",
}
# C 安置区编号 -> 颜色名
AREA_COLOR_MAP = {
    "1": "RED",
    "2": "BLUE",
    "3": "BLACK",
}

# LAB阈值 (L_min, L_max, A_min, A_max, B_min, B_max)
# 现场务必用IDE阈值编辑器重新采集！下面只是参考
THRESHOLDS = [
    ("RED",        (30, 70, 20, 60, 10, 50)),
    ("GREEN",      (30, 70, -60, -20, 5, 40)),
    ("BLUE",       (20, 60, -20, 20, -60, -20)),
    ("YELLOW",     (40, 80, -10, 20, 20, 60)),
    ("LIGHT_BLUE", (30, 70, -20, 10, -40, -10)),
    ("DEEP_BLUE",  (15, 50, -20, 20, -60, -25)),
    ("BLACK",      (0, 25, 0, 0, 0, 0)),
]

MIN_PIXELS = 200
AREA_THRESHOLD = 200
SEND_EVERY_MS = 50

# 圆台识别参数
ELLIPSE_DIST_MAX = 50      # 两个椭圆横向最大距离
ELLIPSE_MAJOR_DIFF_MIN = 20# 两个椭圆长轴差至少这么多才判定圆台
ROI_MARGIN = 40            # 追踪时ROI向外扩展像素
STATIC_THRESHOLD = 2       # 静止判定像素阈值
STATIC_FRAME_CNT = 8       # 连续多少帧不动判定停下
# =============================================

def init_camera():
    csi0 = csi.CSI()
    csi0.reset()
    csi0.pixformat(csi.RGB565)
    csi0.framesize(csi.QVGA)
    csi0.snapshot(time=2000)
    try:
        csi0.set_auto_gain(False)
        csi0.set_auto_whitebal(False)
    except Exception:
        pass
    return csi0

# 普通色块识别（排爆物、安置区用）
def find_blob(img, color_name, names, thrs):
    if color_name not in names:
        return None
    idx = names.index(color_name)
    blobs = img.find_blobs(
        [thrs[idx]],
        pixels_threshold=MIN_PIXELS,
        area_threshold=AREA_THRESHOLD,
        merge=True,
    )
    if not blobs:
        return None
    b = max(blobs, key=lambda x: x.pixels())
    cx = b.cx()
    cy = b.cy()
    r = max(b.w(), b.h()) // 2
    img.draw_rectangle(b.rect(), color=(255,0,0))
    img.draw_cross(cx, cy, color=(0,255,0))
    return (cx, cy, r)

# 圆台识别：全图搜索双椭圆配对
def find_cf_full(img, color_name, names, thrs):
    if color_name not in names:
        return None
    idx = names.index(color_name)
    blobs = img.find_blobs(
        [thrs[idx]],
        pixels_threshold=MIN_PIXELS,
        area_threshold=AREA_THRESHOLD,
        merge=False,
    )
    ellipse_list = []
    for b in blobs:
        e = b.ellipse()
        if e is not None:
            cx, cy, major, minor, angle = e
            ellipse_list.append([cx, cy, major, minor])
            img.draw_ellipse((cx, cy, major, minor, angle), color=(0,255,0))

    # 椭圆配对
    for i in range(len(ellipse_list)):
        x1, y1, ma1, mi1 = ellipse_list[i]
        for j in range(i+1, len(ellipse_list)):
            x2, y2, ma2, mi2 = ellipse_list[j]
            if abs(x1 - x2) < ELLIPSE_DIST_MAX and abs(ma1 - ma2) > ELLIPSE_MAJOR_DIFF_MIN:
                cx = (x1 + x2) // 2
                cy = (y1 + y2) // 2
                w = abs(x1 - x2) + max(ma1, ma2)
                r = w // 2
                img.draw_line((int(x1),int(y1), int(x2),int(y2)), color=(255,255,0))
                img.draw_cross(cx, cy, color=(255,0,255))
                return (cx, cy, r, x1, y1, x2, y2)
    return None

# 圆台局部ROI搜索（追踪阶段）
def find_cf_roi(img, color_name, names, thrs, roi):
    if color_name not in names:
        return None
    idx = names.index(color_name)
    blobs = img.find_blobs(
        [thrs[idx]],
        roi=roi,
        pixels_threshold=MIN_PIXELS,
        area_threshold=AREA_THRESHOLD,
        merge=False,
    )
    ellipse_list = []
    for b in blobs:
        e = b.ellipse()
        if e is not None:
            cx, cy, major, minor, angle = e
            ellipse_list.append([cx, cy, major, minor])
            img.draw_ellipse((cx, cy, major, minor, angle), color=(0,255,0))

    for i in range(len(ellipse_list)):
        x1, y1, ma1, mi1 = ellipse_list[i]
        for j in range(i+1, len(ellipse_list)):
            x2, y2, ma2, mi2 = ellipse_list[j]
            if abs(x1 - x2) < ELLIPSE_DIST_MAX and abs(ma1 - ma2) > ELLIPSE_MAJOR_DIFF_MIN:
                cx = (x1 + x2) // 2
                cy = (y1 + y2) // 2
                w = abs(x1 - x2) + max(ma1, ma2)
                r = w // 2
                img.draw_line((int(x1),int(y1), int(x2),int(y2)), color=(255,255,0))
                img.draw_cross(cx, cy, color=(255,0,255))
                return (cx, cy, r, x1, y1, x2, y2)
    return None


def main():
    cam = init_camera()
    uart = UART(UART_ID, BAUD)

    names = [t[0] for t in THRESHOLDS]
    thrs = [t[1] for t in THRESHOLDS]

    bomb_color = None
    rescue_color = None
    area_color = None

    # 圆台追踪状态变量
    cf_tracking = False
    cf_stopped = False
    cf_last_cx = 0
    cf_last_cy = 0
    cf_static_cnt = 0
    cf_last_x1 = 0
    cf_last_y1 = 0
    cf_last_x2 = 0
    cf_last_y2 = 0

    stage = "FIND" if TASK_OVERRIDE is not None else "SCAN"
    if TASK_OVERRIDE is not None:
        A,B,C = TASK_OVERRIDE
        bomb_color = BOMB_COLOR_MAP[str(A)]
        rescue_color = TARGET_COLOR_MAP[str(B)]
        area_color = AREA_COLOR_MAP[str(C)]
        print("DEBUG TASK: 排爆物=%s,救援目标(圆台)=%s,安置区=%s" % (bomb_color,rescue_color,area_color))

    print("start, stage =", stage)
    clock = time.clock()
    last_send = time.ticks_ms()

    while True:
        clock.tick()
        img = cam.snapshot()

        # ---------- 阶段1 扫码解析 A+B+C ----------
        if stage == "SCAN":
            codes = img.find_qrcodes()
            if codes:
                payload = codes[0].payload()
                img.draw_rectangle(codes[0].rect(), color=(255,0,255))
                print("QR raw:", payload)
                parts = payload.split("+")
                if len(parts) == 3:
                    A_str, B_str, C_str = parts
                    if A_str in BOMB_COLOR_MAP and B_str in TARGET_COLOR_MAP and C_str in AREA_COLOR_MAP:
                        bomb_color = BOMB_COLOR_MAP[A_str]
                        rescue_color = TARGET_COLOR_MAP[B_str]
                        area_color = AREA_COLOR_MAP[C_str]
                        stage = "FIND"
                        # 扫码成功，重置圆台追踪状态
                        cf_tracking = False
                        cf_stopped = False
                        cf_static_cnt = 0
                        print("✅解析成功：")
                        print("  排爆物A:",A_str,"->",bomb_color)
                        print("  救援目标B:",B_str,"->",rescue_color,"【圆台】")
                        print("  安置区C:",C_str,"->",area_color)
                    else:
                        print("❌编码超出映射范围")
                else:
                    print("❌格式不对，需要 A+B+C")
            print("SCAN fps=%.1f" % clock.fps())
            continue

        # ---------- 阶段2 识别三个目标 ----------
        now = time.ticks_ms()
        if time.ticks_diff(now, last_send) < SEND_EVERY_MS:
            continue
        last_send = now

        # ---- 1.排爆物（普通色块） ----
        res = find_blob(img, bomb_color, names, thrs)
        if res:
            cx,cy,r = res
            line = f"{bomb_color},{cx},{cy},{r}\n"
        else:
            line = f"{bomb_color},0,0,0\n"
        uart.write(line)
        print(line.strip(), end=" | ")

        # ---- 2.救援目标：圆台逻辑 ----
        if cf_stopped:
            # 已经停下，锁定旧坐标
            cf_cx, cf_cy, cf_r = cf_last_cx, cf_last_cy, 30
            line = f"{rescue_color},{cf_cx},{cf_cy},{cf_r}\n"
        else:
            if not cf_tracking:
                # 全图搜索圆台
                cf_res = find_cf_full(img, rescue_color, names, thrs)
            else:
                # ROI局部追踪
                x0 = min(cf_last_x1, cf_last_x2)
                y0 = min(cf_last_y1, cf_last_y2)
                w0 = abs(cf_last_x1 - cf_last_x2) + ROI_MARGIN*2
                h0 = max(60, abs(cf_last_y1 - cf_last_y2) + ROI_MARGIN*2)
                roi_x = max(0, x0 - ROI_MARGIN)
                roi_y = max(0, y0 - ROI_MARGIN)
                roi_w = min(img.width() - roi_x, w0 + ROI_MARGIN*2)
                roi_h = min(img.height() - roi_y, h0 + ROI_MARGIN*2)
                roi = (roi_x, roi_y, roi_w, roi_h)
                cf_res = find_cf_roi(img, rescue_color, names, thrs, roi)

            if cf_res is not None:
                cx, cy, r, x1, y1, x2, y2 = cf_res
                cf_tracking = True
                dist = math.sqrt((cx - cf_last_cx)**2 + (cy - cf_last_cy)**2)
                if dist < STATIC_THRESHOLD:
                    cf_static_cnt += 1
                    if cf_static_cnt >= STATIC_FRAME_CNT:
                        cf_stopped = True
                        print("🛑 圆台静止，锁定坐标")
                else:
                    cf_static_cnt = 0
                cf_last_cx = cx
                cf_last_cy = cy
                cf_last_x1 = x1
                cf_last_y1 = y1
                cf_last_x2 = x2
                cf_last_y2 = y2
                line = f"{rescue_color},{cx},{cy},{r}\n"
            else:
                # 丢失目标，重置追踪，下次全图搜索
                cf_tracking = False
                cf_static_cnt = 0
                line = f"{rescue_color},0,0,0\n"
        uart.write(line)
        print(line.strip(), end=" | ")

        # ---- 3.安置区（普通色块） ----
        res = find_blob(img, area_color, names, thrs)
        if res:
            cx,cy,r = res
            line = f"{area_color},{cx},{cy},{r}\n"
        else:
            line = f"{area_color},0,0,0\n"
        uart.write(line)
        print(line.strip(), end=" | ")

        print(" fps=%.1f" % clock.fps())


main()
