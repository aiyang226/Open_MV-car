"""三轮小车 · 视觉主程序（分阶段）

阶段 1「扫码」：看到二维码 -> 解出数字 -> 查出目标颜色
阶段 2「找物块」：只找目标颜色 -> 输出坐标

同一个摄像头、同一个循环，每帧按阶段做不同的事。

按键：
    1 / 2 / 3   手动指定目标（红/绿/蓝），跳过扫码
    r           回到扫码阶段
    t           填充率过滤开关
    s           截图
    q           退出（先点一下窗口再按）

终端输出（接串口后发这一行）：
    RED,320,240,35
    NONE,0,0,0
"""

import cv2
import numpy as np
import time

try:
    from pyzbar.pyzbar import decode as qr_decode
    HAS_QR = True
except Exception:
    HAS_QR = False

# ==================== 参数区 ====================

TEMP = -3
GREEN = -3

CAM_INDEX = 1

# 颜色范围（现场实测 2026-11-06）
COLORS = {
    "RED":    ((4, 168, 38),   (25, 255, 255)),
    "GREEN":  ((76, 140, 40),  (100, 255, 255)),
    "YELLOW": ((38, 200, 110), (52, 255, 255)),
    "CYAN":   ((120, 110, 60),  (130, 255, 255)),
    "BLUE":   ((131, 110, 40),  (142, 255, 255)),
    "BLACK":  ((0, 0, 0),      (179, 75, 90)),
}


DRAW = {
    "RED":    (0, 0, 255),
    "GREEN":  (0, 255, 0),
    "YELLOW": (0, 255, 255),
    "CYAN":   (255, 255, 0),
    "BLUE":   (255, 0, 0),
    "BLACK":  (200, 200, 200),
}

TARGET = "RED"       # 当前要抓的颜色（可由 qr.txt 自动更新）

# 二维码数字 -> 颜色（跟队友确认这个对应关系）
QR_MAP = {
    "1": "RED",
    "2": "GREEN",
    "3": "BLUE",
}

MIN_AREA = 800
MAX_AREA = 200000
MIN_FILL = 0.60
USE_SHAPE = True

QR_EVERY = 3         # 每几帧扫一次码（扫码很慢）

# ===============================================

SCAN = "扫码"
FIND = "找物块"

KERNEL = np.ones((5, 5), np.uint8)


def apply_adjust(img, t=TEMP, g=GREEN):
    if t == 0 and g == 0:
        return img
    out = img.astype(np.float32)
    kt = t / 100.0
    out[:, :, 2] *= (1 + 0.50 * kt)
    out[:, :, 0] *= (1 - 0.50 * kt)
    kg = g / 100.0
    out[:, :, 1] *= (1 + 0.90 * kg)
    if kg < 0:
        out[:, :, 2] *= (1 - 0.20 * kg)
        out[:, :, 0] *= (1 - 0.20 * kg)
    return np.clip(out, 0, 255).astype(np.uint8)


def put_text(img, text, pos, scale=0.6, thick=2):
    cv2.putText(img, text, pos, cv2.FONT_HERSHEY_SIMPLEX, scale,
                (0, 0, 0), thick + 2, cv2.LINE_AA)
    cv2.putText(img, text, pos, cv2.FONT_HERSHEY_SIMPLEX, scale,
                (255, 255, 255), thick, cv2.LINE_AA)


def fill_ratio(c):
    area = cv2.contourArea(c)
    w, h = cv2.minAreaRect(c)[1]
    rect_area = w * h
    if rect_area < 1e-6:
        return 0.0
    return area / rect_area


def scan_qr(frame):
    """扫二维码，返回内容字符串；没有返回 None。顺带画框。"""
    if not HAS_QR:
        return None

    try:
        results = qr_decode(frame)
    except Exception:
        return None

    if not results:
        return None

    for r in results:
        x, y, w, h = r.rect
        cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 0, 255), 3)

    return results[0].data.decode("utf-8", errors="ignore").strip()


# 黑色特殊：只要大块的（避免地板缝、阴影、桌腿）
BLACK_MIN_AREA = 3000


def find_target(hsv, name):
    """只找指定颜色的目标，返回 (x, y, r, area) 或 None。"""
    lo, hi = COLORS[name]
    min_area = BLACK_MIN_AREA if name == "BLACK" else MIN_AREA
    mask = cv2.inRange(hsv, np.array(lo), np.array(hi))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)

    best = None
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area or area > MAX_AREA:
            continue
        if USE_SHAPE and fill_ratio(c) < MIN_FILL:
            continue
        if best is None or area > best[3]:
            (x, y), r = cv2.minEnclosingCircle(c)
            best = (int(x), int(y), int(r), area)

    return best


def main():
    global TARGET, USE_SHAPE

    cap = cv2.VideoCapture(CAM_INDEX, cv2.CAP_DSHOW)
    if not cap.isOpened():
        print("打不开摄像头，跑 scan_cam2.py 查编号")
        return

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    # 固定曝光（跟 exposure.py 调出来的一致）
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0)
    cap.set(cv2.CAP_PROP_EXPOSURE, -4)
    cap.set(cv2.CAP_PROP_GAIN, 0)

    stage = SCAN
    qr_code = ""
    frame_id = 0
    fps = 0.0
    fps_t0 = time.time()
    fps_count = 0

    print("阶段1: 扫码（对着二维码）")
    print("1~6=选颜色(红绿蓝黄青黑)  r=重新扫码  t=形状过滤  s=截图  q=退出\n")

    while True:
        ok, frame = cap.read()
        if not ok:
            break

        frame = apply_adjust(frame)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        frame_id += 1

        fps_count += 1
        if fps_count >= 10:
            now = time.time()
            fps = fps_count / (now - fps_t0)
            fps_t0 = now
            fps_count = 0

        h, w = frame.shape[:2]

        # ---------- 阶段 1：扫码 ----------
        if stage == SCAN:
            if frame_id % QR_EVERY == 0:
                data = scan_qr(frame)
                if data:
                    qr_code = data
                    if data in QR_MAP:
                        TARGET = QR_MAP[data]
                        stage = FIND
                        print(f"扫码成功: '{data}' -> 目标颜色 {TARGET}")
                    else:
                        print(f"扫到 '{data}'，但 QR_MAP 里没有这个编号")

            put_text(frame, f"SCAN  QR:{qr_code or '---'}", (12, 34), 0.8)

        # ---------- 阶段 2：找物块 ----------
        else:
            hit = find_target(hsv, TARGET)

            if hit is None:
                print("NONE,0,0,0")
                put_text(frame, f"NO {TARGET}", (12, 34), 0.9)
            else:
                x, y, r, area = hit
                cx_img = w // 2
                cv2.circle(frame, (x, y), r, DRAW[TARGET], 2)
                cv2.circle(frame, (x, y), 3, DRAW[TARGET], -1)
                cv2.line(frame, (cx_img, 0), (cx_img, h), (255, 0, 0), 1)

                dx = x - cx_img
                print(f"{TARGET},{x},{y},{r}")
                put_text(frame, f"{TARGET} ({x},{y}) dx={dx:+d}", (12, 34), 0.8)

        put_text(frame, f"{stage}  T={TARGET}  {fps:.0f}FPS",
                 (12, h - 12), 0.55)

        cv2.imshow("car vision", frame)
        key = cv2.waitKey(1) & 0xFF

        if key == ord("q"):
            break
        elif key == ord("r"):
            stage = SCAN
            print("回到扫码阶段")
        elif key == ord("1"):
            TARGET, stage = "RED", FIND
            print("手动 -> RED")
        elif key == ord("2"):
            TARGET, stage = "GREEN", FIND
            print("手动 -> GREEN")
        elif key == ord("3"):
            TARGET, stage = "BLUE", FIND
            print("手动 -> BLUE")
        elif key == ord("4"):
            TARGET, stage = "YELLOW", FIND
            print("手动 -> YELLOW")
        elif key == ord("5"):
            TARGET, stage = "CYAN", FIND
            print("手动 -> CYAN")
        elif key == ord("6"):
            TARGET, stage = "BLACK", FIND
            print("手动 -> BLACK")
        elif key == ord("t"):
            USE_SHAPE = not USE_SHAPE
            print("形状过滤:", "开" if USE_SHAPE else "关")
        elif key == ord("s"):
            cv2.imwrite(f"shot_{frame_id}.jpg", frame)
            print("已截图")

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
