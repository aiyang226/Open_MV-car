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
    TEST_COLORS = ("BLUE", "YELLOW", "BLACK")
        自测模式下用这三个颜色（不用扫码）
        按需要改成你要测的颜色
    AUTO_ROTATE = True
        自动轮换三个阶段，每个 AUTO_SECONDS 秒换一次
==========================================================
发给电控的指令（新版协议）：
    ok        扫码解析成功时发一次
    T1/T2/T3  s1、s3：按"出现顺序"记住的编号，目标是第几个就发几
    STOP      s1：T 报完之后，黑色圆柱落在画面中间才发
    1         s2：下一个是目标圆台才发
s1 排爆区分两步，顺序不能乱：
    第一步  数球 -> 发 T1/T2/T3（发满 SEND_REPEAT 次才算报完）
    第二步  找黑色圆柱 -> 落在画面中间就发 STOP
    第一步没报完，绝不会进第二步。
s1 / s3 的"记忆"是怎么算的：
    每帧把三个候选球都找一遍，每个球要连续 LAND_FRAMES 帧
    都看到才算"认下"，认下之后按先后顺序编号，从 1 开始：
        三个球同框  -> 同一帧一起认下，按画面从左到右记 1、2、3
        一个一个出现 -> 按认下的先后记 1、2、3
    编号一旦记下就不变，球暂时离开画面也不会跳号。
==========================================================
"""
import sensor, time
from machine import UART
# ==========================================================
#  ★ 自测开关 ★
# ==========================================================
TEST_STAGE = 0
# 0=正常  1/2/3=固定在这个阶段
TEST_COLORS = ("BLUE", "YELLOW", "BLACK")   # 自测时用的三个颜色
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
BALL_NEAR_X = 10        # 现在不用了（s1/s3 改发 t 指令，不再判居中）
BALL_NEAR_Y = 80
SCAN_WINDOW = (450, 300, 350, 350)
TT_WINDOW = (80, 60, 320, 24002)
TT_ROI = None
PLATFORM_COLORS = ("RED", "YELLOW", "GREEN", "LIGHT_BLUE", "BLUE", "BLACK")
LAND_FRAMES = 1
CIRCLE_THRESHOLD = 2000
CIRCLE_R_MIN = 30
CIRCLE_R_MAX = 120
COLOR_MIN_PX = 300
BALL = (60, 500, 700, 100000, 4.0)
# ---- 排爆区第二步：黑色圆柱 ----
CYL = (150, 300, 300, 50000, 1.8)   # (最小像素, 最大宽, 最大高, 最大像素, 长宽比)
CYL_ROI = None                      # 只在某块区域找，None = 全画面
CYL_NEAR_X = 25                   # 左右容差（像素），进这个范围就发 STOP
CYL_NEAR_Y = 60                     # 上下容差（像素）
TH = {
    "RED":         (20, 50, 0, 70, 15, 90),
    "GREEN":       (25, 80, -70, -25, 5, 65),
    "BLUE":        (0, 63, 0, 35, -90, -13),
    "YELLOW":      (40, 80, -25, 16, 30, 120),
    "LIGHT_BLUE":  (17, 47, -17, 8, -64, -13),
    "BLACK":       (0, 17, -20, -1, -5, 15),
}
BOMB_MAP   = {"1": "BLUE", "2": "GREEN", "3": "RED"}
RESCUE_MAP = {"1": "RED", "2": "YELLOW", "3": "GREEN",
              "4": "LIGHT_BLUE", "5": "BLUE", "6": "BLACK"}
AREA_MAP   = {"1": "RED", "2": "BLUE", "3": "BLACK"}
# 每个阶段的三个候选
BOMB_BALLS = ("BLUE", "GREEN", "RED")        # s1 排爆区的三颗球
AREA_BALLS = ("RED", "BLUE", "BLACK")        # s3 安置区的三个位
# 连续这么多帧判定的"第几个"都一样，才发指令
T_LAND = 1
def send_coordinates(uart, x):
    try:
        uart.write("@{}#\n".format(x))
        print(f"{x}发送成功")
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
# ==========================================================
#  数第几个球（s1 / s3 共用）—— 和转盘一样"记住顺序"
# ==========================================================
mem = {"seq": [], "cnt": {}}     # seq=按认下的先后记住的颜色；cnt=每个颜色连续看到几帧
def reset_memory():
    mem["seq"] = []
    mem["cnt"] = {}
def update_memory(img, colors, target):
    """一个个认：每个球要连续 LAND_FRAMES 帧都看到，才算"认下"，
    认下之后按先后顺序追加进 seq，编号 = 它在 seq 里的位置 + 1。
    三个球同时看到 -> 同一帧一起认下，按 x 从左到右编号
    一个一个出现   -> 按认下的先后编号
    编号只增不减，球暂时走开了也不会跳号。
    """
    balls = []
    for c in colors:
        hit = find(img, c, BALL, roi=BOMB_ROI)
        if hit is None:
            mem["cnt"][c] = 0        # 这一帧没看到，连续计数清零
            continue
        mem["cnt"][c] = mem["cnt"].get(c, 0) + 1
        balls.append((c, hit[0], hit[1], hit[2]))
    balls.sort(key=lambda b: b[1])
    for b in balls:
        c = b[0]
        if mem["cnt"][c] >= LAND_FRAMES and c not in mem["seq"]:
            mem["seq"].append(c)
            print("记住第 %d 个：%s" % (len(mem["seq"]), c))
    if target in mem["seq"]:
        idx = mem["seq"].index(target) + 1
    else:
        idx = 0
    seen = "->".join([b[0] for b in balls]) if balls else "无"
    have = "->".join(mem["seq"]) if mem["seq"] else "空"
    info = "本帧 %d 个（%s） 已记 %s，目标 %s 是第 %d 个" \
           % (len(balls), seen, have, target, idx)
    return idx, info
# ---- T 指令的发送状态（s1 / s3 共用）----
ts = {"cand": 0, "stable": 0, "sent": 0}
def reset_t_send():
    ts["cand"] = 0
    ts["stable"] = 0
    ts["sent"] = 0
def try_send_t(uart, idx, tag, target):
    """编号连续 T_LAND 帧不变就发 T%d，最多发 SEND_REPEAT 次。
    返回 True 表示这条 T 已经发满（s1 可以进下一步了）。
    """
    if idx and idx == ts["cand"]:
        ts["stable"] += 1
    else:
        ts["cand"] = idx
        ts["stable"] = 1 if idx else 0
    if ts["stable"] == T_LAND:
        print("[%s] 确认：目标 %s 是第 %d 个" % (tag, target, idx))
    if idx and ts["stable"] >= T_LAND:
        if ts["sent"] < SEND_REPEAT:
            send_coordinates(uart, "T%d" % idx)
            ts["sent"] += 1
    return ts["sent"] >= SEND_REPEAT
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
SCAN_EXPOSURE_US = 21000
# 当前生效的曝光值（lock_camera 用它）
_exposure_now = EXPOSURE_US
# 固定帧率。曝光时间受帧周期限制，帧率一变亮度就变，
# 所以帧率也必须固定，否则锁定曝光等于白锁
FRAMERATE = 5
SCAN_FRAMERATE = 3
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
        sensor.set_framesize(sensor.HD)
        sensor.set_framerate(SCAN_FRAMERATE )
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
    s1_phase = 0                        # s1 排爆区：0=先数球 1=再找黑柱
    cyl_repeat = 0                      # STOP 发了几次
    last_stage = -1
    # ---------------- 自测模式初始化 ----------------
    if TEST_STAGE != 0 or AUTO_ROTATE:
        bomb, rescue, area = TEST_COLORS
        stage = TEST_STAGE if TEST_STAGE != 0 else 1
        set_stage_camera(stage)
        reset_turntable()
        reset_memory()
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
        # 换阶段就把"第几个"的判定和记忆清空，避免带上一阶段的结论
        if stage != last_stage:
            last_stage = stage
            repeat_cnt = 0
            cyl_repeat = 0
            s1_phase = 0
            reset_memory()
            reset_t_send()
        # ---- 相机参数自检（任何阶段都打印）----
        # 放在这里是因为后面"等 S1"时会被 continue 跳过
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
                if data == "S1":
                    stage = 1
                    repeat_cnt = 0
                    set_stage_camera(1)
                    print(">>> s1 排爆区")
                    continue
                if data == "S2":
                    stage = 2
                    repeat_cnt = 0
                    reset_turntable()
                    set_stage_camera(2)
                    print(">>> s2 转盘")
                    continue
                if data == "S3":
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
            n = 0
            while n <= 2:
                send_coordinates(uart, "ok")
                n += 1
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
        t_state = 0
        t_next = 0
        info = ""
        # ---------- s1 排爆区：第一步数球发 T，第二步找黑柱发 STOP ----------
        if stage == 1:
            if s1_phase == 0:
                idx, info = update_memory(img, BOMB_BALLS, bomb)
                info = "[排爆区-数球] %s" % info
                if try_send_t(uart, idx, "排爆区", bomb):
                    s1_phase = 1
                    print(">>> 球已报完，开始找黑色圆柱")
            else:
                hit = find(img, "BLACK", CYL, roi=CYL_ROI)
                if hit is None:
                    info = "[排爆区-黑柱] 没看到"
                else:
                    dx = hit[0] - mcx
                    dy = hit[1] - mcy
                    info = "[排爆区-黑柱] (%d,%d) 偏离 %+d,%+d" \
                           % (hit[0], hit[1], dx, dy)
                    if abs(dx) <= CYL_NEAR_X and abs(dy) <= CYL_NEAR_Y:
                        if cyl_repeat < SEND_REPEAT:
                            send_coordinates(uart, "2")
                            cyl_repeat += 1
                    else:
                        cyl_repeat = 0
        # ---------- s3 安置区：数球发 T ----------
        if stage == 3:
            idx, info = update_memory(img, AREA_BALLS, area)
            info = "[安置区] %s" % info
            try_send_t(uart, idx, "安置区", area)
        # s2 转盘：预判下一个是不是目标
        if stage == 2:
            hit_rescue, t_state, t_next, info = update_turntable(img, rescue)
            if t_state == 1 and t_next == 1:
                if repeat_cnt < SEND_REPEAT:
                    send_coordinates(uart, "1")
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
