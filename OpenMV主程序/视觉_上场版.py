"""现场自测版 —— 不依赖电控，也能测三个阶段

==========================================================
和主程序（一个个版12月1日发.py）的唯一区别：
    顶部多了三个"自测开关"，默认关闭。
    打开后，不用等电控指令、不用扫码，直接进某个阶段。

为什么要这个：
    去场地时电控可能还没接好，收不到 s1/s2/s3。
    但阈值、画面、识别效果照样可以自己测。

==========================================================
三个开关怎么用
==========================================================
    TEST_STAGE = 0            正常模式（等电控指令，和主程序一样）
    TEST_STAGE = 1            直接进 s1 排爆区
    TEST_STAGE = 2            直接进 s2 转盘
    TEST_STAGE = 3            直接进 s3 安置区

    TEST_COLORS = ("RED", "YELLOW", "AREA_RED")
        自测模式下用这三个颜色（不用扫码）
        按需要改成你要测的颜色

    AUTO_ROTATE = True
        自动轮换三个阶段，每个 AUTO_SECONDS 秒换一次
        （不用改代码就能把三个阶段都过一遍）
==========================================================
"""

import sensor , time
from machine import UART

# ==========================================================
#  ★ 自测开关 ★
# ==========================================================
# 上场用 0（等电控发 s1/s2/s3）；实验室单测某阶段临时改 1/2/3
TEST_STAGE = 0      # 0=正常  1/2/3=固定在这个阶段
# 这三个颜色必须都在 TH 里（TH 现在是 RED/GREEN/BLUE/YELLOW/LIGHT_BLUE/BLACK）
TEST_COLORS = ("GREEN", "YELLOW", "RED")   # 自测时用的三个颜色

AUTO_ROTATE = False       # True = 自动轮换三个阶段
AUTO_SECONDS = 15         # 每个阶段停留多少秒

# ==========================================================
#  以下和主程序完全一致
# ==========================================================
UART_ID = 3
BAUD = 115200
SEND_MS = 50
SEND_REPEAT = 5

BOMB_ROI = None
BALL_NEAR_X = 20
BALL_NEAR_Y = 20

# 扫码窗口（VGA 640x480 上的矩形，中心正好是画面中心）
# 原来是 (650,500,160,140)，按 HD 1280x720 算的，VGA 下越界
SCAN_WINDOW = (650,500,160,140)
TT_WINDOW = (80, 60, 320, 240)

TT_ROI = None
PLATFORM_COLORS = ("RED", "YELLOW", "GREEN", "LIGHT_BLUE", "BLUE", "BLACK")
LAND_FRAMES = 3
CIRCLE_THRESHOLD = 2000
# 转盘不再用 VGA 裁切放大，圆在 QVGA 里只有原来一半大
# 最小半径从 30 降到 15；还检不到就继续降到 10
CIRCLE_R_MIN = 30
CIRCLE_R_MAX = 120
# 圆变小后圆内颜色像素只剩约 1/4，门槛从 300 降到 120
COLOR_MIN_PX = 300

BALL = (120, 270, 255, 49000, 1.2)

TH = {
    "RED":         (20, 50, 0, 70, 15, 90),
    "GREEN":       (25, 80, -70, -25, 5, 65),
    "BLUE":        (1, 70, -8, 46, -113, -22),
    "YELLOW":      (50, 97, -25, 16, 30, 120),
    "LIGHT_BLUE":  (48, 88, -17, 8, -84, -15),
    "BLACK":       (0, 17, -20, -1, -5, 15),
}


BOMB_MAP   = {"1": "BLUE", "2": "GREEN", "3": "RED"}
RESCUE_MAP = {"1": "RED", "2": "YELLOW", "3": "GREEN",
              "4": "LIGHT_BLUE", "5": "BLUE", "6": "BLACK"}
AREA_MAP   = {"1": "RED", "2": "BLUE", "3": "BLACK"}


def send_coordinates(uart, x):
    try:
        uart.write("@{}#".format(x))
    except:
        print("发送失败")


def find(img, color, size, roi=None):
    thr = TH.get(color)
    if thr is None:
        return None
    min_px, max_w, max_h, max_px, ratio = size
    kw = {"pixels_threshold": min_px, "area_threshold": min_px, "merge": True}
    if roi is not None:
        kw["roi"] = roi
    blobs = img.find_blobs([thr], **kw)
    blobs.sort(key=lambda b: b.pixels(), reverse=True)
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


tt = {"cur": None, "cand": None, "stable": 0, "seq": []}


def reset_turntable():
    tt["cur"] = None
    tt["cand"] = None
    tt["stable"] = 0
    tt["seq"] = []


def color_in_circle(img, cx, cy, r):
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
    if len(tt["seq"]) < 3:
        return None
    return tt["seq"][-3]


def update_turntable(img, target):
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
        now_s = "->".join(tt["seq"])
        if now_s == "":
            now_s = "空"
        return hit, 0, 0, "[转盘] 还在记顺序（%s），不能预判" % now_s
    is_target = 1 if pred == target else 0
    return hit, 1, is_target, \
        "[转盘] 顺序 %s | 当前 %s | 下一个 %s（目标 %s）-> %s" % (
            "->".join(tt["seq"]), tt["cur"], pred, target,
            "发 1" if is_target else "不发")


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


def set_exposure_now(us):
    """
    切换当前曝光值并立即生效。

    为什么需要：扫码阶段和识别阶段需要的曝光不一样。
    扫码时画面亮，曝光要短；识别时曝光要长。
    """
    global _exposure_now
    _exposure_now = us
    lock_camera()


def set_stage_camera(stage):
    if stage == 2:
        sensor.set_framesize(sensor.QVGA)
        sensor.set_framerate(FRAMERATE)
    else:
        sensor.set_framesize(sensor.QVGA)
        sensor.set_framerate(FRAMERATE)
    sensor.skip_frames(time=100)
    # ⚠️ 切完分辨率后重新固定曝光/增益（部分传感器会重置寄存器）
    lock_camera()


# ==========================================================
#  相机参数锁定
# ==========================================================
EXPOSURE_US = 20000

# 扫码阶段单独用的曝光值（微秒）
# 扫码用 VGA + 大窗，画面本来就亮，18000 会把二维码照成一片白。
# 现场调：二维码黑白分明为准；一片白就调小，太暗就调大。
SCAN_EXPOSURE_US = 18000

# 当前生效的曝光值（lock_camera 用它）
_exposure_now = EXPOSURE_US

# 固定帧率。曝光时间受帧周期限制，帧率一变亮度就变，
# 所以帧率也必须固定，否则锁定曝光等于白锁
FRAMERATE = 15
GAIN_DB = 0.0            # 增益，固定 0 防止自动增益拉满
REAPPLY_EVERY = 15       # 每隔多少帧重新固定一次


def lock_camera():
    """
    固定曝光 / 增益 / 白平衡。

    MT9M114 的自动增益关不干净，实测"捂着镜头启动再移开"
    会严重过曝。周期性重写寄存器能压住。
    """
    try:
        sensor.set_auto_gain(False, gain_db=GAIN_DB)
    except Exception:
        pass
    try:
        sensor.set_auto_whitebal(False)
    except Exception:
        pass
    try:
        # ⚠️ 双写一次，强制驱动重新计算曝光行数
        #
        # 曝光在传感器里按"行数"编程：VGA 一行 640 像素、
        # QVGA 一行 320 像素，行时间差一倍。切分辨率后必须重算。
        # 但驱动可能"记住"了请求值，判断没变化就不写寄存器，
        # 于是传感器还按旧行数跑 → 实际曝光减半 → 画面突然变暗。
        # 先写 EXPOSURE_US-1 再写目标值，逼它真的重算。
        sensor.set_auto_exposure(False, _exposure_now - 1)
        sensor.set_auto_exposure(False, _exposure_now)
    except Exception:
        pass


def main():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)

    # 自测模式下不用扫码，直接进识别画面
    if TEST_STAGE != 0 or AUTO_ROTATE:
        sensor.set_framesize(sensor.QVGA)
        sensor.set_framerate(FRAMERATE)
    else:
        # 原来是 sensor.HD（1280x720），RGB565 要 1.8MB，
        # H7 只有 1MB，必然内存溢出。改回 VGA。
        sensor.set_framesize(sensor.HD)
        sensor.set_framerate(FRAMERATE)
        sensor.set_windowing(SCAN_WINDOW)

    # ① 先掐死曝光/增益/白平衡，不让相机有机会"适应黑暗"
    lock_camera()
    sensor.skip_frames(time=500)
    # ② 再补一次，防止寄存器被重置
    lock_camera()

    # ③ 正常模式下，扫码阶段用短曝光
    #    （自测模式直接进识别阶段，用 EXPOSURE_US 即可）
    if TEST_STAGE == 0 and not AUTO_ROTATE:
        set_exposure_now(SCAN_EXPOSURE_US)
        print("[CAM] 扫码曝光 = %d us" % SCAN_EXPOSURE_US)
    else:
        set_exposure_now(EXPOSURE_US)
        print("[CAM] 识别曝光 = %d us" % EXPOSURE_US)

    uart = UART(UART_ID, baudrate=BAUD, bits=8, parity=None, stop=1)

    clock = time.clock()

    stage = 0
    bomb = None
    rescue = None
    area = None
    last = time.ticks_ms()
    last_dbg = last
    last_qr = ""
    repeat_cnt = 0
    last_cam_dbg = time.ticks_ms()      # 相机参数自检计时

    # ---------------- 自测模式初始化 ----------------
    if TEST_STAGE != 0 or AUTO_ROTATE:
        bomb, rescue, area = TEST_COLORS
        stage = TEST_STAGE if TEST_STAGE != 0 else 1
        set_stage_camera(stage)
        reset_turntable()
        print("")
        print("=" * 40)
        print("★ 自测模式 ★")
        print("  颜色: %s / %s / %s" % TEST_COLORS)
        print("  阶段: %d" % stage)
        print("  自动轮换: %s" % AUTO_ROTATE)
        print("=" * 40)
        print("")

    # 自动轮换用的计时
    stage_t0 = time.ticks_ms()
    frame_cnt = 0

    while True:
        clock.tick()
        img = sensor.snapshot()
        now = time.ticks_ms()

        # 周期性重新固定曝光/增益
        frame_cnt += 1
        if REAPPLY_EVERY > 0 and frame_cnt % REAPPLY_EVERY == 0:
            lock_camera()

        # ---- 相机参数自检（任何阶段都打印）----
        # 放在这里是因为后面"等 s1"时会被 continue 跳过
        if time.ticks_diff(now, last_cam_dbg) >= 1000:
            last_cam_dbg = now
            try:
                _e = sensor.get_exposure_us()
            except Exception:
                _e = -1
            try:
                _g = sensor.get_gain_db()
            except Exception:
                _g = -999
            try:
                _L = img.get_statistics().l_mean()
            except Exception:
                _L = -1
            print("[CAM] EXP=%d GAIN=%.1f fps=%.1f L=%.1f %dx%d stage=%d"
                  % (_e, _g, clock.fps(), _L,
                     img.width(), img.height(), stage))

        mcx = img.width() // 2
        mcy = img.height() // 2

        # ---------------- 自动轮换 ----------------
        if AUTO_ROTATE:
            if time.ticks_diff(now, stage_t0) >= AUTO_SECONDS * 1000:
                stage_t0 = now
                stage = stage + 1
                if stage > 3:
                    stage = 1
                set_stage_camera(stage)
                reset_turntable()
                repeat_cnt = 0
                print("")
                print(">>> 自动切到阶段 %d" % stage)
                print("")

        # ---------------- 收电控指令 ----------------
        if uart.any():
            aaa = uart.read()
            data = str(aaa)[3:5]
            if data:
                print("收到指令:", data)
                if data == "s1":
                    stage = 1
                    repeat_cnt = 0
                    set_stage_camera(1)
                    print(">>> s1 排爆区")
                    continue
                if data == "s2":
                    stage = 2
                    repeat_cnt = 0
                    reset_turntable()
                    set_stage_camera(2)
                    print(">>> s2 转盘")
                    continue
                if data == "s3":
                    stage = 3
                    repeat_cnt = 0
                    set_stage_camera(3)
                    print(">>> s3 安置区")
                    continue

        # ---------------- 扫码（只在正常模式下） ----------------
        if TEST_STAGE == 0 and not AUTO_ROTATE and bomb is None:
            codes = img.find_qrcodes()
            if not codes:
                last_qr = ""
                continue
            payload = codes[0].payload()
            if payload == last_qr:
                continue
            last_qr = payload
            res = parse(payload)
            if res is None:
                print("[QR] 读到 %r  格式不对" % payload)
                continue
            bomb, rescue, area = res
            print("[QR] 读到 %r  ->  排爆%s 圆台%s 安置%s"
                  % (payload, bomb, rescue, area))
            send_coordinates(uart, "ok")
            print("[QR] 已发 ok，切回 QVGA 全画面")
            sensor.set_framesize(sensor.QVGA)
            sensor.set_framerate(FRAMERATE)
            sensor.skip_frames(time=300)
            # 切分辨率 + 切回识别曝光（双写会强制重算行数）
            set_exposure_now(EXPOSURE_US)
            print("[CAM] 识别曝光 = %d us" % EXPOSURE_US)
            continue

        if stage == 0:
            continue

        # ---------------- 限频 ----------------
        if time.ticks_diff(now, last) < SEND_MS:
            continue
        last = now

        # ---------------- 按阶段找目标 ----------------
        hit_bomb = None
        hit_area = None
        t_state = 0
        t_next = 0
        info = ""

        if stage == 1:
            hit_bomb = find(img, bomb, BALL, roi=BOMB_ROI)
            if hit_bomb is None:
                info = "[排爆区] 没看到 %s" % bomb
            else:
                dx = hit_bomb[0] - mcx
                dy = hit_bomb[1] - mcy
                info = "[排爆区] %s(%d,%d) 偏离 %+d,%+d" \
                       % (bomb, hit_bomb[0], hit_bomb[1], dx, dy)

        if stage == 2:
            hit_rescue, t_state, t_next, info = update_turntable(img, rescue)

        if stage == 3:
            hit_area = find(img, area, BALL)
            if hit_area is None:
                info = "[安置区] 没看到 %s" % area
            else:
                dx = hit_area[0] - mcx
                dy = hit_area[1] - mcy
                info = "[安置区] %s(%d,%d) 偏离 %+d,%+d" \
                       % (area, hit_area[0], hit_area[1], dx, dy)

        # ---------------- 发信号 ----------------
        # ⚠️ 自测模式下也照常发（虽然没人收），
        #    这样能看到"什么时候该发"，便于判断逻辑对不对
        if stage == 1:
            center_ok = False
            if hit_bomb is not None:
                if abs(hit_bomb[0] - mcx) <= BALL_NEAR_X:
                    if abs(hit_bomb[1] - mcy) <= BALL_NEAR_Y:
                        center_ok = True
            if center_ok:
                if repeat_cnt < SEND_REPEAT:
                    send_coordinates(uart, "STOP")
                    repeat_cnt += 1
            else:
                repeat_cnt = 0

        if stage == 2:
            if t_state == 1 and t_next == 1:
                if repeat_cnt < SEND_REPEAT:
                    send_coordinates(uart, "1")
                    repeat_cnt += 1
            else:
                repeat_cnt = 0

        if stage == 3:
            center_ok = False
            if hit_area is not None:
                if abs(hit_area[0] - mcx) <= BALL_NEAR_X:
                    if abs(hit_area[1] - mcy) <= BALL_NEAR_Y:
                        center_ok = True
            if center_ok:
                if repeat_cnt < SEND_REPEAT:
                    send_coordinates(uart, "STOP")
                    repeat_cnt += 1
            else:
                repeat_cnt = 0

        # ---------------- 调试打印 ----------------
        if time.ticks_diff(now, last_dbg) >= 500:
            last_dbg = now
            print("[阶段%d] %s" % (stage, info))
            print("          fps=%.1f  repeat=%d"
                  % (clock.fps(), repeat_cnt))


main()
