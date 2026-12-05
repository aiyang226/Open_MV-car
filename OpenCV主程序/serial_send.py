"""视觉 → 串口 发送端

摄像头找红球，把坐标通过串口发出去。
格式：  RED,320,240,35\n    （颜色,x,y,半径）
没找到：NONE,0,0,0\n

用法：
    1. 想发串口就把 PORT 改成实际端口（如 "COM5"）
    2. 不填 PORT 就只打印，不发串口（调识别时用）
    3. 按 q 退出（先点一下窗口再按）

注意：程序先开摄像头，再开串口 —— 串口卡住也不会挡住画面。
"""

import cv2
import numpy as np
import time

try:
    import serial
    import serial.tools.list_ports
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False

# ==================== 参数 ====================
PORT = ""            # "" = 不发串口；要发就写 "COM5"
BAUD = 115200

CAM_INDEX = 1        # 摄像头编号（用 scan_cam2.py 查）

TEMP = -3
GREEN = -3

H_LO, H_HI = 5, 25   # 红色的 H 范围
S_MIN = 150
V_MIN = 80
MIN_AREA = 800

SEND_INTERVAL = 0.05
# ==============================================

KERNEL = np.ones((5, 5), np.uint8)


def apply_adjust(img, t=TEMP, g=GREEN):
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


def put_text(img, text, pos, scale=0.65):
    cv2.putText(img, text, pos, cv2.FONT_HERSHEY_SIMPLEX, scale,
                (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(img, text, pos, cv2.FONT_HERSHEY_SIMPLEX, scale,
                (255, 255, 255), 2, cv2.LINE_AA)


def open_serial():
    """只有显式填了 PORT 才开串口，避免卡在蓝牙口上"""
    if not PORT:
        print("PORT 为空 -> 只打印，不发串口")
        return None

    if not HAS_SERIAL:
        print("没有 pyserial -> 只打印")
        return None

    try:
        ser = serial.Serial(PORT, BAUD, timeout=0.1, write_timeout=0.2)
        print(f"串口已打开: {PORT} @ {BAUD}")
        return ser
    except Exception as e:
        print("串口打不开:", e)
        print("（继续运行，只打印不发）")
        return None


def main():
    # 先开摄像头，画面马上出来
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
    print("摄像头已打开")

    # 再开串口
    ser = open_serial()

    # 没有串口时，消息写进这个文件（模拟发送）
    log = open("send_log.txt", "a", encoding="utf-8")

    print("运行中：点一下窗口，再按 q 退出\n")

    last_send = 0.0

    while True:
        ok, frame = cap.read()
        if not ok:
            print("读不到画面")
            break

        frame = apply_adjust(frame)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        mask = cv2.inRange(hsv, np.array([H_LO, S_MIN, V_MIN]),
                           np.array([H_HI, 255, 255]))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)

        hit = None
        for c in contours:
            area = cv2.contourArea(c)
            if area < MIN_AREA:
                continue
            if hit is None or area > hit[3]:
                (x, y), r = cv2.minEnclosingCircle(c)
                hit = (int(x), int(y), int(r), area)

        if hit:
            x, y, r, _ = hit
            msg = f"RED,{x},{y},{r}\n"
            cv2.circle(frame, (x, y), r, (0, 0, 255), 2)
            put_text(frame, f"RED {x},{y}", (max(0, x - 55), y - r - 8))
        else:
            msg = "NONE,0,0,0\n"
            put_text(frame, "NONE", (12, 30))

        now = time.time()
        if now - last_send >= SEND_INTERVAL:
            last_send = now

            if ser is not None:
                # 有串口：真的发出去
                try:
                    ser.write(msg.encode())
                except Exception:
                    pass
            else:
                # 没串口：写进文件，模拟"发送"
                log.write(msg)
                log.flush()

            print(msg.strip())

        cv2.imshow("send", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()
    log.close()
    if ser is not None:
        ser.close()


if __name__ == "__main__":
    main()
