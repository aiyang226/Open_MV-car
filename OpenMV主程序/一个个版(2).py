# ==========================================================
#  OpenMV —— 一个一个识别版
#
#  电控按顺序发指令，视觉切模式：
#      s1  ->  排爆区：只认二维码指定的那一颗球，看到就发 STOP
#      s2  ->  转盘  ：圆一个个转进画面，记下顺序，预判下一个是不是目标，是才发 1
#      s3  ->  安置区：只认二维码指定的那一颗球，看到就发 STOP
#
#  发给电控的只有这三样，别的一律只 print 给自己看：
#      ok      s1 之前：二维码扫到并解析成功时发一次
#      STOP    s1、s3：目标球落在画面正中间才发，最多连发 5 次
#      1       s2：下一个是目标圆台才发，最多连发 5 次
#
#  画面模式（和现场调好的两个测试文件一致）：
#      扫码   VGA + SCAN_WINDOW
#      s1/s3  QVGA 全画面            ← 对应 test1.py
#      s2     VGA + TT_WINDOW        ← 对应 test2.py
# ==========================================================
import sensor, time
from machine import UART
# ================= 你可以改的地方 =================
UART_ID = 3
BAUD = 115200
SEND_MS = 50            # 多久发一帧
SEND_REPEAT = 5         # 同一条指令最多重复发几次（防止丢包；一共发 5 次约 250ms）
# 排爆区 / 安置区找球的区域，留 None 就是全画面
BOMB_ROI = None
# 小球要落在画面正中心多大范围内，才算"到位"，才发 STOP
BALL_NEAR_X = 20        # 左右容差（像素）
BALL_NEAR_Y = 20        # 上下容差（像素），只想看左右对中就调到 120
# ---------------- 画面裁切 ----------------
# 扫码阶段：VGA 上取一块
SCAN_WINDOW = (280, 210, 80, 60)
# 转盘阶段：和 test2.py 完全一致
TT_WINDOW = (80, 60, 320, 240)
# ---------------- 转盘 ----------------
TT_ROI = None                # 只在某块区域找圆
PLATFORM_COLORS = ("RED", "YELLOW", "GREEN", "LIGHT_BLUE", "BLUE", "BLACK", "BOMB_GREEN", "AREA_BLUE", "AREA_RED")
LAND_FRAMES = 3              # 同一个颜色连续看到几帧，才算"转进来一个"
CIRCLE_THRESHOLD = 2000      # 圆的强度阈值：越大越严格
CIRCLE_R_MIN = 30            # 圆的最小半径（像素）
CIRCLE_R_MAX = 120           # 圆的最大半径（像素）
COLOR_MIN_PX = 300           # 圆内某颜色至少占多少像素，才认这个颜色
# 小球大小限制 (最小像素, 最大宽, 最大高, 最大像素, 长宽比)
BALL = (60, 80, 80, 3500, 1.2)
# 颜色阈值 (L最小, L最大, A最小, A最大, B最小, B最大)
TH = {
    "RED":         (10, 30, 0, 50, 10, 60),#s1红和s2圆台红
    "GREEN":       (25, 80, -70, -25, 5, 65),#s2圆台绿
    "BLUE":        (1, 27, -8, 46, -113, -22),#s1排爆蓝+s2圆台蓝
    "YELLOW":      (40, 80, -25, 16, 30, 120),#s2圆台黄
    "LIGHT_BLUE":  (17, 47, -17, 8, -64, -13),#s2浅蓝圆台
    "BLACK":       (0, 17, -20, -1, -5, 15),#s2圆台黑+s3安置区黑
    "BOMB_GREEN":  (20, 80, -60, -30, 0, 80),#s1排爆物绿
    "AREA_BLUE": (10, 70, -10, 20, -100, -15),#s3安置区蓝
    "AREA_RED":  (10, 70, 10, 55, 0, 47),#s3安置区红
}
# 二维码数字 -> 颜色
BOMB_MAP   = {"1": "BLUE", "2": "BOMB_GREEN", "3": "RED"}
RESCUE_MAP = {"1": "RED", "2": "YELLOW", "3": "GREEN",
              "4": "LIGHT_BLUE", "5": "BLUE", "6": "BLACK"}
AREA_MAP   = {"1": "AREA_RED", "2": "AREA_BLUE", "3": "BLACK"}
# ==========================================================
#  找一种颜色的色块
# ==========================================================
def find(img, color, size, roi=None):
    thr = TH.get(color)
    if thr is None:
        return None
    min_px, max_w, max_h, max_px, ratio = size
    kw = {"pixels_threshold": min_px, "area_threshold": min_px, "merge": True}
    if roi is not None:
        kw["roi"] = roi
    blobs = img.find_blobs([thr], **kw)
    blobs.sort(key=lambda b: b.pixels(), reverse=True)   # 大的排前面
    for b in blobs:
        w = b.w()
        h = b.h()
        if w > max_w or h > max_h:
            continue
        if b.pixels() > max_px:
            continue
        if max(w, h) > ratio * min(w, h):
            continue
        return (b.cx(), b.cy(), max(w, h) // 2)
    return None
# ==========================================================
#  转盘上的圆（一次只看一个，转进来一个记一个）
# ==========================================================
tt = {
    "cur": None,      # 现在停在画面里的圆
    "cand": None,     # 这一帧看到的颜色
    "stable": 0,      # 这个颜色连续出现了几帧
    "seq": [],        # 按转进来的先后记下的颜色
}
def reset_turntable():
    tt["cur"] = None
    tt["cand"] = None
    tt["stable"] = 0
    tt["seq"] = []
def color_in_circle(img, cx, cy, r):
    """在圆的范围里数各颜色的像素，返回最多的那个颜色名（不够多则 None）"""
    x = cx - r
    y = cy - r
    if x < 0:
        x = 0
    if y < 0:
        y = 0
    w = 2 * r
    h = 2 * r
    if x + w > img.width():
        w = img.width() - x
    if y + h > img.height():
        h = img.height() - y
    if w < 8 or h < 8:
        return None
    best_color = None
    best_px = 0
    for c in PLATFORM_COLORS:
        thr = TH.get(c)
        if thr is None:
            continue
        blobs = img.find_blobs([thr], roi=(x, y, w, h),
                               pixels_threshold=50, area_threshold=50,
                               merge=True)
        total = 0
        for b in blobs:
            total += b.pixels()
        if total > best_px:
            best_px = total
            best_color = c
    if best_px < COLOR_MIN_PX:
        return None
    return best_color
def scan_one(img):
    """找画面里最靠近中心的那一个圆，并判断它的颜色
    返回 (颜色, cx, cy, r) 或 None
    """
    kw = {"threshold": CIRCLE_THRESHOLD,
          "x_margin": 10, "y_margin": 10, "r_margin": 10,
          "r_min": CIRCLE_R_MIN, "r_max": CIRCLE_R_MAX,
          "r_step": 2}
    if TT_ROI is not None:
        kw["roi"] = TT_ROI
    circles = img.find_circles(**kw)
    if not circles:
        return None
    mcx = img.width() // 2
    mcy = img.height() // 2
    best = None
    best_score = 99999
    for c in circles:
        score = abs(c.x() - mcx) + abs(c.y() - mcy)
        if score < best_score:
            best_score = score
            best = c
    color = color_in_circle(img, best.x(), best.y(), best.r())
    if color is None:
        return None
    return (color, best.x(), best.y(), best.r())
def predict_next():
    """三个一轮：下一个转进来的，就是三轮之前转进来的那个"""
    if len(tt["seq"]) < 3:
        return None
    return tt["seq"][-3]
def update_turntable(img, target):
    """返回 (圆坐标, state, 下一个是不是目标, 说明文字)
    state: 0 = 顺序还没记够   1 = 可以预判
    """
    hit = scan_one(img)
    if hit is None:
        tt["cand"] = None
        tt["stable"] = 0
    else:
        color = hit[0]
        if color == tt["cand"]:
            tt["stable"] += 1
        else:
            tt["cand"] = color
            tt["stable"] = 1
        if tt["stable"] == LAND_FRAMES and color != tt["cur"]:
            pred = predict_next()
            if pred is not None and color != pred:
                tt["seq"] = [color]
                print("顺序对不上（本来该是 %s），重新记" % pred)
            else:
                tt["seq"].append(color)
                if len(tt["seq"]) > 9:
                    tt["seq"] = tt["seq"][-9:]
            tt["cur"] = color
            print("转进来一个 %s，顺序：%s"
                  % (color, "->".join(tt["seq"])))
    pred = predict_next()
    if pred is None:
        now = "->".join(tt["seq"])
        if now == "":
            now = "空"
        return hit, 0, 0, "[转盘] 还在记顺序（%s），不能预判" % now
    is_target = 1 if pred == target else 0
    return hit, 1, is_target, \
        "[转盘] 顺序 %s | 当前 %s | 下一个 %s（目标 %s）-> %s" % (
            "->".join(tt["seq"]), tt["cur"], pred, target,
            "发 1" if is_target else "不发")
# ==========================================================
#  二维码解析   "123" 或 "1+2+3"
# ==========================================================
def parse(s):
    s = s.strip()
    if "+" in s:
        parts = s.split("+")
    else:
        parts = list(s)
    if len(parts) != 3:
        return None
    a = parts[0].strip()
    b = parts[1].strip()
    c = parts[2].strip()
    if a not in BOMB_MAP:
        return None
    if b not in RESCUE_MAP:
        return None
    if c not in AREA_MAP:
        return None
    return BOMB_MAP[a], RESCUE_MAP[b], AREA_MAP[c]
# ==========================================================
#  按阶段切画面
#  s1/s3 用 QVGA 全画面（test1 调好的）
#  s2 用 VGA + TT_WINDOW（test2 调好的）
# ==========================================================
def set_stage_camera(stage):
    if stage == 2:
        sensor.set_framesize(sensor.VGA)
        sensor.set_windowing(TT_WINDOW)
    else:
        sensor.set_framesize(sensor.QVGA)
    sensor.skip_frames(time=100)
# ==========================================================
#  主程序
# ==========================================================
def main():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    # 扫码阶段用 VGA + 裁切
    sensor.set_framesize(sensor.VGA)
    sensor.set_windowing(SCAN_WINDOW)
    sensor.skip_frames(time=2000)
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)
    uart = UART(UART_ID, baudrate=BAUD, bits=8, parity=None, stop=1)
    clock = time.clock()
    stage = 0            # 0=等二维码/s1  1=排爆区  2=转盘  3=安置区
    bomb = None
    rescue = None
    area = None
    last = time.ticks_ms()
    last_dbg = last
    last_qr = ""         # 上一次打印过的二维码内容，避免刷屏
    repeat_cnt = 0       # 当前这条指令已经重复发了几次
    while True:
        clock.tick()
        img = sensor.snapshot()
        now = time.ticks_ms()
        mcx = img.width() // 2      # 当前画面中心
        mcy = img.height() // 2
        # ========== 第 1 步：收电控指令 ==========
        if uart.any():
            line = uart.readline()
            if line:
                cmd = line.decode().strip().lower()
                print("收到指令:", cmd)
                if cmd == "s1":
                    stage = 1
                    repeat_cnt = 0
                    set_stage_camera(1)
                    print(">>> s1 排爆区")
                    continue
                if cmd == "s2":
                    stage = 2
                    repeat_cnt = 0
                    reset_turntable()      # 每次进转盘都重新记顺序
                    set_stage_camera(2)
                    print(">>> s2 转盘")
                    continue
                if cmd == "s3":
                    stage = 3
                    repeat_cnt = 0
                    set_stage_camera(3)
                    print(">>> s3 安置区")
                    continue
                if cmd == "reset":
                    stage = 0
                    bomb = None
                    rescue = None
                    area = None
                    repeat_cnt = 0
                    last_qr = ""          # 清掉记录，重扫同一个码也会重新发 ok
                    reset_turntable()
                    # 回到扫码阶段，重新用 VGA + 裁切
                    sensor.set_framesize(sensor.VGA)
                    sensor.set_windowing(SCAN_WINDOW)
                    sensor.skip_frames(time=300)
                    print(">>> 复位，等二维码")
                    continue
        # ========== 第 2 步：二维码没读到就一直扫 ==========
        if bomb is None:
            codes = img.find_qrcodes()
            if not codes:
                last_qr = ""          # 码离开画面，下次再扫到会重新打印
                continue
            payload = codes[0].payload()
            # 同一个内容只打印一次，避免刷屏
            if payload == last_qr:
                continue
            last_qr = payload
            res = parse(payload)
            if res is None:
                print("[QR] 读到 %r  格式不对，应该是 3 位数字或 1+2+3（不发）"
                      % payload)
                continue
            bomb, rescue, area = res
            print("[QR] 读到 %r  ->  排爆%s 圆台%s 安置%s"
                  % (payload, bomb, rescue, area))
            # 只给电控发一个 ok
            uart.write("ok\n")
            print("[QR] 已发 ok，切回 QVGA 全画面")
            # 识别阶段：回到 QVGA 全画面（球是按这个画面调的）
            sensor.set_framesize(sensor.QVGA)
            sensor.skip_frames(time=300)
            continue
        # 还没收到 s1，不发数据
        if stage == 0:
            continue
        # ========== 第 3 步：到时间了才发 ==========
        if time.ticks_diff(now, last) < SEND_MS:
            continue
        last = now
        # ========== 第 4 步：按当前模式找目标 ==========
        hit_bomb = None
        hit_area = None
        t_state = 0
        t_next = 0
        info = ""
        # 排爆区：只找二维码指定的那一颗球
        if stage == 1:
            hit_bomb = find(img, bomb, BALL, roi=BOMB_ROI)
            if hit_bomb is None:
                info = "[排爆区] 没看到 %s（不发）" % bomb
            else:
                dx = hit_bomb[0] - mcx
                dy = hit_bomb[1] - mcy
                info = "[排爆区] %s(%d,%d) 偏离中心 %+d,%+d" \
                       % (bomb, hit_bomb[0], hit_bomb[1], dx, dy)
        # 转盘：圆一个个转进来，记顺序再预判
        if stage == 2:
            hit_rescue, t_state, t_next, info = update_turntable(img, rescue)
        # 安置区：只找二维码指定的那一颗球
        if stage == 3:
            hit_area = find(img, area, BALL)
            if hit_area is None:
                info = "[安置区] 没看到 %s（不发）" % area
            else:
                dx = hit_area[0] - mcx
                dy = hit_area[1] - mcy
                info = "[安置区] %s(%d,%d) 偏离中心 %+d,%+d" \
                       % (area, hit_area[0], hit_area[1], dx, dy)
        # ========== 第 5 步：只发电控要的那几行 ==========
        # 同一条指令最多连发 SEND_REPEAT 次，条件消失后计数清零
        # s1 排爆区：目标球在画面正中间才发 STOP
        if stage == 1:
            center_ok = False
            if hit_bomb is not None:
                if abs(hit_bomb[0] - mcx) <= BALL_NEAR_X:
                    if abs(hit_bomb[1] - mcy) <= BALL_NEAR_Y:
                        center_ok = True
            if center_ok:
                if repeat_cnt < SEND_REPEAT:
                    uart.write("STOP\n")
                    repeat_cnt += 1
            else:
                repeat_cnt = 0
        # s2 转盘：预判出"下一个就是目标"才发 1
        if stage == 2:
            if t_state == 1 and t_next == 1:
                if repeat_cnt < SEND_REPEAT:
                    uart.write("1\n")
                    repeat_cnt += 1
            else:
                repeat_cnt = 0
        # s3 安置区：目标球在画面正中间才发 STOP
        if stage == 3:
            center_ok = False
            if hit_area is not None:
                if abs(hit_area[0] - mcx) <= BALL_NEAR_X:
                    if abs(hit_area[1] - mcy) <= BALL_NEAR_Y:
                        center_ok = True
            if center_ok:
                if repeat_cnt < SEND_REPEAT:
                    uart.write("STOP\n")
                    repeat_cnt += 1
            else:
                repeat_cnt = 0
        # ========== 第 6 步：剩下的都只打印给自己看 ==========
        if time.ticks_diff(now, last_dbg) >= 500:
            last_dbg = now
            print(info)
            print("        fps=%.1f" % clock.fps())
main()
