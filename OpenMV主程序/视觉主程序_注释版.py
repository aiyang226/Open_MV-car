# ==============================================================================
#  OpenMV 视觉主程序 —— 详细注释版
#  基于「一个个版12月1日发.py」，逻辑完全一致，只加了注释
# ==============================================================================
#
#  【这块板子在队伍里干什么】
#
#     摄像头装在机械臂的夹爪上（不是车体上！）。
#     所以它看到什么，完全取决于机械臂摆成什么姿态。
#
#     视觉不做决策、不报坐标，只回答两个问题：
#         ① 指定的目标是不是已经"对正"了？   → 发 STOP
#         ② 转盘上接下来转过来的那个是不是目标？→ 发 1
#
#     剩下的（开车、伸臂、夹取）全部由电控负责。
#
# ------------------------------------------------------------------------------
#  【整体流程】
#
#     上电
#      ↓
#     ① 初始化：摄像头切成 VGA + 80×60 小窗（专门看二维码）
#      ↓
#     ② 扫描二维码 → 解析出三个颜色 → 发 @ok# → 切回 QVGA 全画面
#      ↓
#     ③ 等电控发指令 s1 / s2 / s3
#      ↓
#     ④ 按阶段找目标 → 判断是否到位 → 发 @STOP# 或 @1#
#      ↓
#     （没有复位指令，如需重新开始只能重启板子）
#
# ------------------------------------------------------------------------------
#  【串口协议】
#
#     下行（电控 → 视觉），格式 @xxx#
#         @s1#    切到排爆区：找二维码指定的那颗球
#         @s2#    切到转盘  ：识别转盘上的圆台
#         @s3#    切到安置区：找二维码指定的那颗球
#
#     上行（视觉 → 电控），格式 @xxx#
#         @ok#     二维码扫到并解析成功（只发一次）
#         @STOP#   s1/s3 阶段：目标球落在画面正中央
#         @1#      s2 阶段：下一个转到正前方的圆台就是目标
#
#     为什么要 @ 和 # 包起来：
#         串口是字节流，没有"消息边界"的概念。
#         用电控可以靠"见到 @ 开始收、见到 # 结束"来切分消息，
#         就算中间丢几个字节，也能重新同步，比单纯用换行结尾可靠。
#
# ------------------------------------------------------------------------------
#  【三个阶段的画面配置】
#
#     阶段          分辨率          裁切窗口              为什么
#     ────────────────────────────────────────────────────────────────
#     扫码          VGA 640×480     (280,210,80,60)      只关心二维码那一小块
#     s1/s3 找球    QVGA 320×240    全画面               球是按这个配置标定的
#     s2 转盘       VGA 640×480     (80,60,320,240)      圆台细节要清楚
#
#     ⚠️ 换分辨率后，阈值和"画面中心"都会变，所以 set_stage_camera() 里
#        要 skip_frames 丢掉切换瞬间的几帧乱数据。
#
# ------------------------------------------------------------------------------
#  【已知问题（本文件按原样保留，未修改）】
#
#     ① 没有 reset 指令
#        比赛允许 3 次尝试，复位后需要重新扫码。
#        但现在 bomb 一旦有值就再也不会变回 None，
#        所以视觉不会重新进入扫码流程。第二次尝试只能重启板子。
#
#     ② 收指令的解析方式很脆弱
#        data = str(aaa)[3:5]
#        它依赖 bytes 转字符串后的固定前缀 "b'" 和帧头的 "@"。
#        推算：str(b'@s1#') = "b'@s1#'"
#                              0123456  → [3:5] 正好是 "s1"
#        但如果一次读到两帧、或者发的是三字符指令（比如 reset），就会出错。
#
#     ③ 文件头原来的颜色阈值注释被删掉了（哪个颜色属于哪个阶段），
#        本文件在 TH 表里补回来了。
#
#     ④ set_auto_exposure(False) 是新加的，关掉自动曝光后画面亮度会变，
#        TH 里的九个阈值大概率需要重新标定。
#
# ==============================================================================

import sensor          # 摄像头
import time            # 计时、帧率
from machine import UART   # 串口

# ==============================================================================
#  一、可调参数
#  下面这些数字都是"现场要调"的，改这里不用动下面的逻辑
# ==============================================================================

# ---------------- 串口 ----------------
UART_ID = 3            # H7 上 UART3 对应 P4(TX) / P5(RX)
BAUD = 115200          # 波特率，必须和电控一致

# 每多少毫秒处理一次（不是每帧都处理，省算力）
SEND_MS = 50           # 50ms = 20Hz，够电控用了

# 同一条信号最多连发几次
# 为什么要连发：串口可能丢字节，发 5 次覆盖 250ms，只要收到一次就成功
SEND_REPEAT = 5

# ---------------- 找球区域 ----------------
# 排爆区 / 安置区找球时，只在画面的一块区域里找
# None = 全画面。如果现场发现别处有同色干扰，改成 (x, y, w, h) 收窄
BOMB_ROI = None

# ---------------- "到位"判定容差 ----------------
# 球要落在画面中心多大范围内，才认为"夹爪正对目标"，才发 STOP
BALL_NEAR_X = 20       # 左右容差（像素）
BALL_NEAR_Y = 20       # 上下容差（像素）
# 提示：只想看左右对中的话，把 BALL_NEAR_Y 改成 120（接近半个画面高），
#       上下方向就不限制了

# ---------------- 画面裁切窗口 ----------------
# 格式 (x, y, w, h)，坐标是在 VGA 640×480 上的位置
# set_windowing 是硬件裁切：传感器只把这些像素传出来，不是软件裁剪，很快

# 扫码用的小窗：中心正好在 VGA 正中央 (320, 240)
#   280 + 80/2 = 320 ，210 + 60/2 = 240
# ⚠️ 窗口越小越快，但要求车停得越准。如果扫不到，把 w/h 加大（保持中心不变）
SCAN_WINDOW = (200, 120, 240, 240)

# 转盘用的窗口：从 VGA 中间取 320×240
# 这样得到的 320×240 比直接用 QVGA 更清楚（每个像素对应的物理范围更小）
TT_WINDOW = (80, 60, 320, 240)

# ---------------- 转盘参数 ----------------
TT_ROI = None          # 只在画面某块区域找圆；None = 全部

# 转盘上可能出现的所有颜色
# 前 6 个是规则里的圆台颜色，后 3 个是排爆物/安置区单独标定的颜色
# 放在这里不影响转盘识别，只是多试几个颜色，多花一点时间
PLATFORM_COLORS = ("RED", "YELLOW", "GREEN", "LIGHT_BLUE",
                   "BLUE", "BLACK", "BOMB_GREEN", "AREA_BLUE", "AREA_RED")

# 同一个颜色连续看到几帧，才算"转进来一个"
# 作用：防抖。转盘在转，颜色会闪，连续 3 帧同色才认
LAND_FRAMES = 3

# 霍夫圆检测的严格程度：票数门槛，越大越严格（漏检多、误检少）
CIRCLE_THRESHOLD = 2000

CIRCLE_R_MIN = 30      # 圆的最小半径（像素），太小的不是圆台
CIRCLE_R_MAX = 120     # 圆的最大半径（像素），太大的不是圆台

# 圆内某种颜色至少占多少像素，才认为"这个圆是那个颜色"
# 太少说明这块区域颜色不明确，宁可不认
COLOR_MIN_PX = 300

# ---------------- 小球的尺寸限制 ----------------
# 五元组：(最小像素数, 最大宽, 最大高, 最大像素数, 长宽比上限)
# 用途：一个球在画面里不可能太大，超过限制的肯定不是球
#       最后一项 1.2 是"形状识别"——排除长条形的东西（胶带、电线）
BALL = (60, 80, 80, 3500, 1.2)

# ---------------- 颜色阈值（LAB） ----------------
# 格式：(L最小, L最大, A最小, A最大, B最小, B最大)
#   L = 亮度   0(黑) ~ 100(白)
#   A = 绿(-) ↔ 红(+)
#   B = 蓝(-) ↔ 黄(+)
#
# ⚠️ 这些值必须用 OpenMV IDE 的「阈值编辑器」现场采集：
#      工具 → 机器视觉 → 阈值编辑器 → 帧缓冲区
#      把目标放到它实际工作时的位置，拖滑块直到只有目标是白的，
#      复制底部显示的六元组，替换下面的数字
#
# ⚠️ 采集时要注意：这个颜色是在哪个阶段的画面配置下使用的！
#      s1/s3 用 QVGA 全画面，s2 用 VGA 裁切，两种配置下亮度可能有差异。
#
# 后面注释标明了每个颜色被哪个阶段使用（便于判断修改影响范围）
TH = {
    "RED":         (10, 30, 0, 50, 10, 60),      # s1排爆物红 + s2圆台红
    "GREEN":       (25, 80, -70, -25, 5, 65),    # s2圆台绿
    "BLUE":        (1, 27, -8, 46, -113, -22),   # s1排爆物蓝 + s2圆台蓝
    "YELLOW":      (40, 80, -25, 16, 30, 120),   # s2圆台黄
    "LIGHT_BLUE":  (17, 47, -17, 8, -64, -13),   # s2圆台浅蓝
    "BLACK":       (0, 17, -20, -1, -5, 15),     # s2圆台黑 + s3安置区黑
    "BOMB_GREEN":  (20, 80, -60, -30, 0, 80),    # s1排爆物绿
    "AREA_BLUE":   (10, 70, -10, 20, -100, -15), # s3安置区蓝
    "AREA_RED":    (10, 70, 10, 55, 0, 47),      # s3安置区红
}

# ---------------- 二维码编码 → 颜色名 ----------------
# 规则：
#   排爆物  1蓝 2绿 3红
#   圆台    1红 2黄 3绿 4浅蓝 5深蓝 6黑
#   安置区  1红 2蓝 3黑
#
# ⚠️ 注意 RESCUE_MAP["5"] 映射到 "BLUE"，和排爆物的蓝共用 TH["BLUE"]。
#    如果两个"蓝"实测差别大，要拆成两个独立阈值。
BOMB_MAP = {
    "1": "BLUE",
    "2": "BOMB_GREEN",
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
    "1": "AREA_RED",
    "2": "AREA_BLUE",
    "3": "BLACK",
}


# ==============================================================================
#  二、发送工具
# ==============================================================================

def send_coordinates(uart, x):
    """
    统一的发送函数：把内容包成 @xxx# 发出去。

    参数：
        uart  —— 串口对象
        x     —— 要发送的内容，字符串，比如 "ok" / "STOP"

    为什么包 @ 和 #：
        串口是字节流，没有消息边界。加帧头帧尾后，电控能靠
        "见 @ 开始收、见 # 结束" 来切分，中途丢字节也能重新同步。

    为什么包 try/except：
        串口异常（比如线松了）不会让整个程序崩掉。
    """
    try:
        uart.write("@{}#".format(x))
    except:
        print("发送失败")


# ==============================================================================
#  三、找一种颜色的色块
# ==============================================================================

def find(img, color, size, roi=None):
    """
    在画面里找指定颜色、符合尺寸形状要求的最大色块。

    参数：
        img   —— 当前帧
        color —— 颜色名，必须在 TH 里
        size  —— 五元组 (最小像素, 最大宽, 最大高, 最大像素, 长宽比上限)
        roi   —— 可选，只在这块矩形区域里找

    返回：
        (cx, cy, r) 或 None
    """
    # 取这个颜色的 LAB 阈值；颜色名写错就返回 None
    thr = TH.get(color)
    if thr is None:
        return None

    # 把五元组拆开
    min_px, max_w, max_h, max_px, ratio = size

    # 组装 find_blobs 的参数
    kw = {
        "pixels_threshold": min_px,   # 色块至少多少像素
        "area_threshold": min_px,     # 外接矩形面积下限
        "merge": True,                # 相邻碎块合并成一个
    }
    if roi is not None:
        kw["roi"] = roi               # 只在指定区域找

    # 按颜色找所有色块
    blobs = img.find_blobs([thr], **kw)

    # 按像素数从大到小排序
    # lambda b: b.pixels() 的意思是"给我一个色块 b，返回它的像素数"
    blobs.sort(key=lambda b: b.pixels(), reverse=True)

    # 逐个检查，第一个通过全部条件的就返回
    for b in blobs:
        w = b.w()
        h = b.h()

        # 一维尺寸超限 → 不是目标（比如近处过大的色块）
        if w > max_w or h > max_h:
            continue

        # 像素总数超限 → 不是目标
        if b.pixels() > max_px:
            continue

        # 长宽比太大 → 长条形（胶带、电线），不是目标
        # 这里就是所谓的"形状识别"：用长宽比排除细长的东西
        if max(w, h) > ratio * min(w, h):
            continue

        # 半径取长边的一半，粗略反映距离
        return (b.cx(), b.cy(), max(w, h) // 2)

    # 一个合格的都没有
    return None


# ==============================================================================
#  四、转盘识别
#
#  为什么转盘不能用"按颜色找"：
#      转盘上同时有三个圆台，颜色各不相同。如果直接全图按颜色找，
#      找到的可能是转盘侧面的另一个，而且背景有标记、有干扰。
#
#  所以改成两步走：
#      第一步：用霍夫圆找"圆"（不管颜色）—— 圆台俯视就是个圆
#      第二步：在这个圆的范围里，比九种颜色谁占的像素最多
#
#  这样"形状"负责定位，"颜色"只负责确认，两者配合更稳。
# ==============================================================================

# 转盘观察状态，用一个字典集中存放
tt = {
    "cur": None,      # 上一个"确认转入"的颜色（防重复记录）
    "cand": None,     # 这一帧看到的颜色（候选）
    "stable": 0,      # 这个候选颜色连续出现了几帧
    "seq": [],        # 按转进来的先后记录的颜色序列
}


def reset_turntable():
    """
    清空转盘的观察状态。

    什么时候调用：
        · 收到 s2 指令时（每次进转盘重新记顺序）
        · 收到复位时
    """
    tt["cur"] = None
    tt["cand"] = None
    tt["stable"] = 0
    tt["seq"] = []


def color_in_circle(img, cx, cy, r):
    """
    判断一个圆里是什么颜色。

    做法：在这个圆的外接正方形范围内，逐个试九种颜色，
          谁占的像素最多，这个圆就是什么颜色。

    为什么用"比较"而不是"判断"：
        绝对阈值判断容易出错（光照一变就错）。
        九种颜色一起比，取最多的那个，鲁棒得多。

    参数：
        cx, cy, r —— 圆的圆心和半径

    返回：
        颜色名 或 None（颜色不明确时）
    """
    # ① 算圆的外接正方形，作为搜索区域
    x = cx - r
    y = cy - r

    # 边界保护：圆可能有一半在画面外，坐标变负数会让 find_blobs 报错
    if x < 0:
        x = 0
    if y < 0:
        y = 0

    w = 2 * r
    h = 2 * r

    # 同理，右边和下边也不能超出画面
    if x + w > img.width():
        w = img.width() - x
    if y + h > img.height():
        h = img.height() - y

    # 区域太小（圆在画面边缘）→ 放弃
    if w < 8 or h < 8:
        return None

    # ② 九种颜色逐个统计，取像素最多的
    best_color = None
    best_px = 0

    for c in PLATFORM_COLORS:
        thr = TH.get(c)
        if thr is None:
            continue

        # 在这个小区域里找这种颜色的像素
        # 这里像素门槛很低（50），因为我们只是"数数"，不做最终判定
        blobs = img.find_blobs([thr], roi=(x, y, w, h),
                               pixels_threshold=50, area_threshold=50,
                               merge=True)

        # 累加这种颜色的总像素数
        total = 0
        for b in blobs:
            total += b.pixels()

        # 比当前最优的还多 → 换
        if total > best_px:
            best_px = total
            best_color = c

    # ③ 最多的那个颜色也太少 → 说明这块区域颜色不明确，不瞎猜
    if best_px < COLOR_MIN_PX:
        return None

    return best_color


def scan_one(img):
    """
    找画面里"最靠近中心"的那一个圆，并判断它的颜色。

    为什么取"离中心最近"而不是"最大的"：
        转盘停稳时，指定的目标正好在画面正中央。
        所以离中心最近的那个圆，才是当前该关注的那个。

    返回：
        (颜色, cx, cy, r) 或 None
    """
    # 霍夫圆检测参数
    kw = {
        "threshold": CIRCLE_THRESHOLD,   # 票数门槛，越大越严格
        "x_margin": 10,                  # 两个圆心差多少算同一个
        "y_margin": 10,
        "r_margin": 10,                  # 两个半径差多少算同一个
        "r_min": CIRCLE_R_MIN,           # 半径范围
        "r_max": CIRCLE_R_MAX,
        "r_step": 2,                     # 半径搜索步长，越大越快越粗
    }
    if TT_ROI is not None:
        kw["roi"] = TT_ROI

    circles = img.find_circles(**kw)
    if not circles:
        return None

    # 画面中心
    mcx = img.width() // 2
    mcy = img.height() // 2

    # 找离中心最近的那个圆
    # 距离用"曼哈顿距离"（x 差 + y 差），简单够用
    best = None
    best_score = 99999
    for c in circles:
        score = abs(c.x() - mcx) + abs(c.y() - mcy)
        if score < best_score:
            best_score = score
            best = c

    # 判断这个圆是什么颜色
    color = color_in_circle(img, best.x(), best.y(), best.r())
    if color is None:
        return None

    return (color, best.x(), best.y(), best.r())


def predict_next():
    """
    预测"下一个转到正前方的"是哪个颜色。

    原理：转盘上三个目标间隔 120°，匀速转动，
          所以下一个转进来的，**必然是三个之前转进来的那个**。

        观察序列：  A → B → C → A → B → C → ...
                      ↑           ↑
                    三个之前      当前
                          ↘   下一个就是它

    返回：
        颜色名 或 None（还没记够 3 个）
    """
    if len(tt["seq"]) < 3:
        return None
    return tt["seq"][-3]


def update_turntable(img, target):
    """
    转盘核心逻辑：记录顺序 + 预判下一个是不是目标。

    参数：
        target —— 二维码指定的目标圆台颜色

    返回四个值：
        hit       —— 当前圆的坐标（可能 None）
        state     —— 0 = 顺序还没记够，不能预判；1 = 可以预判
        is_target —— 1 = 下一个就是目标，0 = 不是
        info      —— 打印用的说明文字
    """
    hit = scan_one(img)

    # ---------- 这一帧没看到圆 ----------
    if hit is None:
        tt["cand"] = None
        tt["stable"] = 0
    # ---------- 看到了圆 ----------
    else:
        color = hit[0]

        # 防抖：同一个颜色连续出现才累加，换色就重新计
        if color == tt["cand"]:
            tt["stable"] += 1
        else:
            tt["cand"] = color
            tt["stable"] = 1

        # 连续 3 帧同色，且和上次记录的不同 → 判定"转进来一个新目标"
        # 第二个条件 color != tt["cur"] 是防止同一个圆被重复记录
        if tt["stable"] == LAND_FRAMES and color != tt["cur"]:
            pred = predict_next()

            if pred is not None and color != pred:
                # 预测失败：说明中间漏记了（比如掉帧）
                # 一旦漏记，后面所有预测都会错 → 宁可重来，不要错下去
                tt["seq"] = [color]
                print("顺序对不上（本来该是 %s），重新记" % pred)
            else:
                # 预测对上了（或者还没开始预测）→ 正常记录
                tt["seq"].append(color)
                # 只保留最近 9 个，防止无限增长
                if len(tt["seq"]) > 9:
                    tt["seq"] = tt["seq"][-9:]

            tt["cur"] = color
            print("转进来一个 %s，顺序：%s"
                  % (color, "->".join(tt["seq"])))

    # ---------- 判断下一个是不是目标 ----------
    pred = predict_next()

    if pred is None:
        # 还没记够 3 个，不能预测
        now = "->".join(tt["seq"])
        if now == "":
            now = "空"
        return hit, 0, 0, "[转盘] 还在记顺序（%s），不能预判" % now

    is_target = 1 if pred == target else 0
    return hit, 1, is_target, \
        "[转盘] 顺序 %s | 当前 %s | 下一个 %s（目标 %s）-> %s" % (
            "->".join(tt["seq"]), tt["cur"], pred, target,
            "发 1" if is_target else "不发")


# ==============================================================================
#  五、二维码解析
# ==============================================================================

def parse(s):
    """
    解析二维码内容，支持两种写法：
        "3+2+1"   带加号
        "321"     三位数字

    返回：
        (排爆物颜色, 圆台颜色, 安置区颜色) 或 None
    """
    s = s.strip()

    if "+" in s:
        parts = s.split("+")       # "3+2+1" → ["3", "2", "1"]
    else:
        parts = list(s)            # "321"   → ["3", "2", "1"]

    if len(parts) != 3:
        return None

    a = parts[0].strip()
    b = parts[1].strip()
    c = parts[2].strip()

    # 逐位校验：编号必须在映射表里
    if a not in BOMB_MAP:
        return None
    if b not in RESCUE_MAP:
        return None
    if c not in AREA_MAP:
        return None

    # 查表翻译成颜色名
    return BOMB_MAP[a], RESCUE_MAP[b], AREA_MAP[c]


# ==============================================================================
#  六、按阶段切换摄像头配置
# ==============================================================================

# 曝光（微秒）。固定值，避免每帧亮度乱跳
EXPOSURE_US = 18000

# 固定帧率。曝光时间受帧周期限制，帧率一变亮度就变，
# 所以帧率也必须固定，否则锁定曝光等于白锁
FRAMERATE = 27

# 增益（dB）。固定 0，防止自动增益在暗环境下拉满导致过曝
GAIN_DB = 0.0

# 每隔多少帧重新固定一次相机参数
# 为什么需要：MT9M114 内部的自动增益关不干净，
#             实测捂着镜头启动再移开会严重过曝，
#             周期性重写寄存器可以把它压住
REAPPLY_EVERY = 15


def lock_camera():
    """
    固定曝光 / 增益 / 白平衡。

    为什么要单独写成函数：
        · 初始化时要调
        · 每次切分辨率后要调（切 framesize 可能重置寄存器）
        · 主循环里还要周期性调（压住传感器自己的自动增益）

    三项分开 try/except：某一项传感器不支持，也不影响另外两项。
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
        sensor.set_auto_exposure(False, EXPOSURE_US)
    except Exception:
        pass


def set_stage_camera(stage):
    """
    按当前阶段切换分辨率和裁切窗口。

    为什么转盘要用 VGA 裁切：
        转盘上的圆台细节（颜色分界）需要更清楚。
        VGA 裁出 320×240，相当于"光学变焦"——同样大小的图像，
        但每个像素对应的物理范围更小，细节更多。

    为什么 s1/s3 用 QVGA：
        球的阈值是在 QVGA 全画面下标定的，换配置阈值就不准了。

    skip_frames(100)：等切换稳定，丢掉前几帧乱数据
    """
    if stage == 2:
        sensor.set_framesize(sensor.VGA)
        sensor.set_framerate(FRAMERATE)
        sensor.set_windowing(TT_WINDOW)
    else:
        sensor.set_framesize(sensor.QVGA)
        sensor.set_framerate(FRAMERATE)

    sensor.skip_frames(time=100)

    # ⚠️ 切完分辨率后重新固定曝光/增益
    # 有些传感器在 set_framesize 之后会重置曝光寄存器，
    # 不补这一刀的话，切到 s2 画面亮度会突然变，阈值就飘了
    lock_camera()


# ==============================================================================
#  七、主程序
# ==============================================================================

def main():
    # ---------------- 初始化 ----------------
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)      # 彩色

    # 一开始就进入"扫码模式"：VGA + 80×60 小窗
    sensor.set_framesize(sensor.VGA)
    sensor.set_framerate(FRAMERATE)
    sensor.set_windowing(SCAN_WINDOW)

    # ① 先掐死曝光/增益/白平衡，不让相机有机会"适应黑暗"
    lock_camera()
    sensor.skip_frames(time=500)
    # ② 再补一次，防止寄存器被重置
    lock_camera()

    # 开串口
    # UART3 = P4(TX) / P5(RX)，8 数据位，无校验，1 停止位
    uart = UART(UART_ID, baudrate=BAUD, bits=8, parity=None, stop=1)

    clock = time.clock()                     # 用来算帧率

    # ---------------- 状态变量 ----------------
    stage = 0            # 0=等二维码 1=排爆区 2=转盘 3=安置区
    bomb = None          # 排爆物颜色（扫码得到）
    rescue = None        # 圆台颜色（扫码得到）
    area = None          # 安置区颜色（扫码得到）

    last = time.ticks_ms()          # 上次处理的时刻（限频用）
    last_dbg = last                  # 上次打印的时刻
    last_qr = ""                     # 上次扫到的二维码内容（去重用）
    repeat_cnt = 0                   # 当前信号已重复发了几次

    # ==================== 主循环 ====================
    frame_cnt = 0                    # 用来周期性重新固定相机参数

    while True:
        clock.tick()
        img = sensor.snapshot()      # 拍一帧
        now = time.ticks_ms()

        # 周期性重新固定曝光/增益，压住传感器自己的自动增益
        frame_cnt += 1
        if REAPPLY_EVERY > 0 and frame_cnt % REAPPLY_EVERY == 0:
            lock_camera()

        # 画面中心：每帧重算，因为分辨率会切换
        mcx = img.width() // 2       # QVGA → 160
        mcy = img.height() // 2      # QVGA → 120

        # ==========================================================
        #  第 1 步：收电控指令（每帧最先做）
        #
        #  为什么放最前面：电控发指令时，要能立刻响应，
        #  不能等这一帧识别做完。
        # ==========================================================
        if uart.any():
            aaa = uart.read()

            # ⚠️ 这里是个很脆的写法：
            #    str(b'@s1#') = "b'@s1#'"
            #                    0123456
            #    取 [3:5] 正好是 "s1"
            #    它依赖 bytes 转字符串后的 "b'" 前缀和帧头的 "@"
            #    如果一次读到两帧、或指令超过 2 个字符，就会出错
            data = str(aaa)[3:5]

            if data:
                print("收到指令:", data)

                # ---- s1：排爆区，找指定颜色的球 ----
                if data == "s1":
                    stage = 1
                    repeat_cnt = 0
                    set_stage_camera(1)      # 切到 QVGA
                    print(">>> s1 排爆区")
                    continue                 # 刚切完配置，本帧不识别

                # ---- s2：转盘，识别圆台顺序 ----
                if data == "s2":
                    stage = 2
                    repeat_cnt = 0
                    reset_turntable()        # 每次进转盘都重新记顺序
                    set_stage_camera(2)      # 切到 VGA + 裁切
                    print(">>> s2 转盘")
                    continue

                # ---- s3：安置区，找指定颜色的球 ----
                if data == "s3":
                    stage = 3
                    repeat_cnt = 0
                    set_stage_camera(3)      # 切到 QVGA
                    print(">>> s3 安置区")
                    continue

                # ⚠️ 注意：没有 reset 指令
                #    这意味着比赛第 2、3 次尝试时，视觉不会重新扫码。
                #    详见文件头的"已知问题"。

        # ==========================================================
        #  第 2 步：还没扫码就一直扫
        # ==========================================================
        if bomb is None:
            codes = img.find_qrcodes()

            if not codes:
                # 码不在画面里 → 清空记录，下次再扫到时会重新处理
                last_qr = ""
                continue

            payload = codes[0].payload()

            # 同一个内容只处理一次，避免刷屏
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

            # 只给电控发一个 ok，表示"扫到了，可以开始了"
            send_coordinates(uart, "ok")
            print("[QR] 已发 ok，切回 QVGA 全画面")

            # 切回 QVGA：球的阈值是按这个画面配置标定的
            sensor.set_framesize(sensor.QVGA)
            sensor.set_framerate(FRAMERATE)
            sensor.skip_frames(time=300)
            continue

        # ==========================================================
        #  第 3 步：还没收到 s1/s2/s3 → 什么都不发
        # ==========================================================
        if stage == 0:
            continue

        # ==========================================================
        #  第 4 步：限频，每 50ms 才处理一次
        # ==========================================================
        if time.ticks_diff(now, last) < SEND_MS:
            continue
        last = now

        # ==========================================================
        #  第 5 步：按当前阶段找目标
        # ==========================================================
        hit_bomb = None
        hit_area = None
        t_state = 0
        t_next = 0
        info = ""

        # ---- s1 排爆区：只找二维码指定的那颗球 ----
        if stage == 1:
            hit_bomb = find(img, bomb, BALL, roi=BOMB_ROI)

            if hit_bomb is None:
                info = "[排爆区] 没看到 %s（不发）" % bomb
            else:
                # 算一下偏离画面中心多少（只用于打印，不发串口）
                dx = hit_bomb[0] - mcx
                dy = hit_bomb[1] - mcy
                info = "[排爆区] %s(%d,%d) 偏离中心 %+d,%+d" \
                       % (bomb, hit_bomb[0], hit_bomb[1], dx, dy)

        # ---- s2 转盘：找圆、判色、记顺序、预判 ----
        if stage == 2:
            hit_rescue, t_state, t_next, info = update_turntable(img, rescue)

        # ---- s3 安置区：只找二维码指定的那颗球 ----
        if stage == 3:
            hit_area = find(img, area, BALL)

            if hit_area is None:
                info = "[安置区] 没看到 %s（不发）" % area
            else:
                dx = hit_area[0] - mcx
                dy = hit_area[1] - mcy
                info = "[安置区] %s(%d,%d) 偏离中心 %+d,%+d" \
                       % (area, hit_area[0], hit_area[1], dx, dy)

        # ==========================================================
        #  第 6 步：判断发不发信号
        #
        #  规则：同一条信号最多连发 SEND_REPEAT 次；
        #        条件消失后计数归零，下次条件满足时重新发。
        # ==========================================================

        # ---- s1 排爆区：球在画面正中间才发 STOP ----
        if stage == 1:
            center_ok = False

            if hit_bomb is not None:
                # 左右在容差内
                if abs(hit_bomb[0] - mcx) <= BALL_NEAR_X:
                    # 上下也在容差内
                    if abs(hit_bomb[1] - mcy) <= BALL_NEAR_Y:
                        center_ok = True

            if center_ok:
                if repeat_cnt < SEND_REPEAT:
                    send_coordinates(uart, "STOP")
                    repeat_cnt += 1
            else:
                repeat_cnt = 0

        # ---- s2 转盘：预判下一个是目标才发 1 ----
        if stage == 2:
            if t_state == 1 and t_next == 1:
                if repeat_cnt < SEND_REPEAT:
                    # 这里直接写 @1#，没用 send_coordinates
                    # （因为 send_coordinates 的调用方式对 1 个字符也成立，
                    #   只是写法不统一）
                    uart.write("@1#")
                    repeat_cnt += 1
            else:
                repeat_cnt = 0

        # ---- s3 安置区：同 s1 ----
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

        # ==========================================================
        #  第 7 步：每 0.5 秒打印一次调试信息
        #
        #  只给自己看，不发串口。
        #  这是唯一的调试窗口——出问题就看这里。
        # ==========================================================
        if time.ticks_diff(now, last_dbg) >= 500:
            last_dbg = now
            print(info)
            print("        fps=%.1f" % clock.fps())


main()
