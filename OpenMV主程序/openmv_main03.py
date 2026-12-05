"""
三轮小车 · 视觉主程序
=========================================================
硬件：OpenMV Cam H7 (STM32H743) + OV5640 摄像头
固件：OpenMV 4.x（用 sensor 模块）
=========================================================


一、这块板子在队伍里干什么？
---------------------------------------------------------
它只干一件事：告诉电控"目标在哪"。

    摄像头拍画面 -> 找到指定颜色的目标 -> 算出中心坐标 -> 串口发出去

它不管电机、不管机械臂、不管循迹。那些都是电控的事。


二、任务的三个阶段
---------------------------------------------------------
阶段1【扫码】
    车开到二维码前面，扫出内容。二维码里是三位数字，例如 "321"：
        第一位 = 排爆物的颜色编号
        第二位 = 救援目标（圆台）的颜色编号
        第三位 = 安置区的颜色编号

    所以 "321" 的意思是：
        排爆物编号 3、救援目标编号 2、安置区编号 1

    扫到之后，就知道接下来要抓什么颜色了。

阶段2【识别】
    每帧在画面里找这三个颜色的色块，把坐标发给电控。

阶段3【抓取】（不在本程序负责范围）
    电控拿到坐标，自己决定怎么转向、怎么伸手。


三、串口输出格式
---------------------------------------------------------
每帧发三行，一行一个目标：

    BOMB,BLUE,160,120,35        排爆物：蓝色，中心(160,120)，半径35
    RESCUE,YELLOW,200,100,40    救援目标：黄色
    AREA,RED,80,180,25          安置区：红色

    ｜      ｜   ｜   ｜  ｜
    ｜      ｜   ｜   ｜  └─ 半径（外接矩形长边的一半，可用来估算距离）
    ｜      ｜   ｜   └──── 中心 y（越小越靠上，越大越靠下/越近）
    ｜      ｜   └──────── 中心 x（320 是正中，小于 320 在左，大于在右）
    ｜      └──────────── 颜色名
    └─────────────────── 角色名（BOMB/RESCUE/AREA）

    找不到目标时：BOMB,BLUE,0,0,0

    为什么要有"角色名"？
        万一排爆物和安置区碰巧都是红色，
        电控看到两行 "RED,..." 就分不清哪个是哪个了。
        加上 BOMB / AREA 前缀就绝不会混。


四、什么是 LAB 颜色空间？
---------------------------------------------------------
OpenMV 不用 HSV，用 LAB。三个通道的含义：

    L = 亮度       0（纯黑） ~ 100（纯白）
    A = 绿 ↔ 红    -128（很绿） ~ +127（很红）
    B = 蓝 ↔ 黄    -128（很蓝） ~ +127（很黄）

举例：
    红色   -> A 很大正数
    绿色   -> A 负数
    蓝色   -> B 负数
    黄色   -> B 很大正数
    黑色   -> L 很小，A/B 都接近 0

一个阈值长这样：(L_min, L_max, A_min, A_max, B_min, B_max)

    只要像素同时满足这 6 个条件，就算"命中"。


五、阈值怎么取（最重要的一步）
---------------------------------------------------------
绝对不能瞎填，必须现场用 IDE 的工具取：

    1. 程序跑起来，画面出现在 IDE 右上角
    2. 菜单：工具 -> 机器视觉 -> 阈值编辑器
    3. 弹窗里选"帧缓冲区"
    4. 把目标放到画面中间
    5. 拖 6 个滑块，直到右边黑白图里"只有目标是白的"
    6. 窗口底部会显示元组，例如 (5, 80, 14, 127, -40, 60)
    7. 复制它，粘到下面 THRESHOLDS 里对应的颜色

⚠️ 常见坑：
    只框到物体的一半 -> L 范围太窄，物体暗的部分被切掉了
    背景也被框进来   -> 范围太宽，或者 L 收得太松
    完全框不到       -> A/B 方向反了，或者范围太窄


六、摄像头位置
---------------------------------------------------------
一旦装死就不要再动。
位置变了 -> 光照角度变了 -> 颜色数值全变 -> 阈值全部作废。
"""

import sensor          # 摄像头
import time            # 计时、帧率
from machine import UART   # 串口，跟电控通信


# ==========================================================
#  配 置 区
#  这里的所有数字都是"可调参数"，改这里不用动下面的代码
# ==========================================================

# ---------- 串口 ----------
# UART3 在 H7 上对应 P4(TX) 和 P5(RX)
# 接线：板子 P4 -> 电控的 RX，板子 P5 -> 电控的 TX，GND 对 GND
UART_ID = 3

# 波特率，必须和电控那边一致，否则收到的是乱码
BAUD = 115200


# ---------- 调试开关 ----------
# None      = 正常流程（先扫码，再识别）
# ("1","3","2") = 跳过扫码，直接按这个组合识别
#               （三个字符分别是 排爆物A / 救援目标B / 安置区C 的编号）
TASK_OVERRIDE = None


# ---------- 二维码编号 -> 颜色名 ----------
# 这里改了，扫码后的对应关系就变了
# 具体哪个数字对应哪个颜色，要和负责扫码的同学确认

BOMB_MAP = {          # A：排爆物
    "1": "BLUE",
    "2": "GREEN",
    "3": "RED",
}

RESCUE_MAP = {        # B：救援目标（转盘上的圆台）
    "1": "RED",
    "2": "YELLOW",
    "3": "GREEN",
    "4": "LIGHT_BLUE",    # 天蓝 / 浅蓝
    "5": "DEEP_BLUE",     # 深蓝 / 海军蓝
    "6": "BLACK",
}

AREA_MAP = {          # C：安置区
    "1": "RED",
    "2": "BLUE",
    "3": "BLACK",
}


# ---------- LAB 阈值 ----------
# 格式：(L_min, L_max, A_min, A_max, B_min, B_max)
#
# ⚠️ 除了 RED 是实测过的，其余全部是参考值，必须现场重测！
#    不重测的话大概率一个都认不出来。

THRESHOLDS = {
    "RED":        (5, 80, 14, 127, -40, 60),
    "GREEN":      (30, 70, -60, -20, 5, 40),
    "BLUE":       (20, 60, -20, 20, -60, -20),
    "YELLOW":     (40, 80, -10, 20, 20, 60),
    "LIGHT_BLUE": (30, 70, -20, 10, -40, -10),
    "DEEP_BLUE":  (15, 50, -20, 20, -60, -25),
    "BLACK":      (0, 30, -12, 12, -12, 12),
}


# ---------- 色块过滤参数 ----------
# 画面里会有很多细小的噪点，这两个参数用来滤掉它们

# 一个色块至少要有多少像素才算数（320x240 画面一共 76800 像素）
MIN_PIXELS = 200

# 色块外接矩形的面积下限
AREA_THRESHOLD = 200


# ---------- 发送频率 ----------
# 每隔多少毫秒发一次。
# 50ms = 20Hz，也就是每秒 20 次，够电控用了。
# 调太小会把串口塞满，调太大反应会迟钝。
SEND_EVERY_MS = 50


# ---------- 救援目标追踪参数 ----------
# 转盘在转的时候，目标位置一直在变，需要"跟住"它。

# 追踪时，在上一次位置的周围开一个多大的窗口（像素）
# 窗口越小越快、越不容易被别处的同色物体干扰
ROI_MARGIN = 60

# 两帧之间，目标中心位移小于多少像素算"没动"
# 太小 -> 永远判定不了静止；太大 -> 明明在动也被判成静止
STATIC_DIST = 6

# 连续多少帧"没动"，才判定为静止
STATIC_FRAMES = 10

# 连续多少帧找不到目标，就解除锁定、退回全图搜索
LOST_FRAMES = 10


# ==========================================================
#  以下是对外接口（函数）
# ==========================================================


def init_camera():
    """
    初始化摄像头。

    每个 OpenMV 程序开头都要做这几步，顺序不能乱。
    """
    sensor.reset()                     # 复位摄像头

    sensor.set_pixformat(sensor.RGB565)  # 彩色格式
                                         # 另一种是 GRAYSCALE（灰度），快但看不出颜色

    sensor.set_framesize(sensor.QVGA)    # 分辨率 320x240
                                         # 可选 QQVGA(160x120,更快) / VGA(640x480,更慢)
                                         # 我们的板子是 H7 标准版，没有额外内存，
                                         # 别用 VGA，会卡

    sensor.skip_frames(time=2000)        # 等 2 秒，让自动曝光稳定下来
                                         # 不等的话前几帧是黑的或者过曝的

    # 关掉自动调节。
    # 如果开着，画面亮一点暗一点，颜色数值就跟着变，
    # 阈值会时灵时不灵。
    sensor.set_auto_gain(False)
    sensor.set_auto_whitebal(False)


def find_color(img, color, roi=None):
    """
    在画面里找指定颜色最大的那个色块。

    参数：
        img    - 当前这一帧画面（sensor.snapshot() 的返回值）
        color  - 颜色名，比如 "RED"，必须在 THRESHOLDS 里有
        roi    - 可选。只在这个矩形区域内找，格式 (x, y, w, h)
                 追踪时用，范围小所以又快又稳

    返回：
        (cx, cy, r)  - 找到时的中心坐标和半径
        None         - 没找到，或者颜色名不在阈值表里
    """
    # 从阈值表里查这个颜色
    thr = THRESHOLDS.get(color)
    if thr is None:          # 颜色名写错了 / 表里没有
        return None

    # 组装参数
    kwargs = {
        "pixels_threshold": MIN_PIXELS,    # 太小的色块丢掉
        "area_threshold": AREA_THRESHOLD,
        "merge": True,                     # 相邻的碎块合并成一个大块
                                           # 物体上被光照切碎的情况下很有用
    }
    if roi is not None:
        kwargs["roi"] = roi                # 只在指定区域找

    # find_blobs 是 OpenMV 的核心函数：
    # 一句话完成"按颜色二值化 + 找连通区域 + 算外接矩形"
    blobs = img.find_blobs([thr], **kwargs)

    if not blobs:            # 一个都没找到
        return None

    # 可能有多个色块，取面积最大的那个
    # 理由：离车最近的物体看起来最大，通常就是我们想要的
    b = max(blobs, key=lambda x: x.pixels())

    # ---- 下面两行只是画在画面上给调试看，不影响发送的数据 ----
    img.draw_rectangle(b.rect(), color=(0, 255, 0))     # 绿框
    img.draw_cross(b.cx(), b.cy(), color=(255, 0, 0))   # 中心红点

    # 半径：取宽和高里较大的那个的一半
    # 物体越近，这个值越大，所以可以粗略估算距离
    r = max(b.w(), b.h()) // 2

    return (b.cx(), b.cy(), r)


def parse_qr(payload):
    """
    解析二维码内容。

    二维码里是三位数字，例如 "321"：
        第一位 = 排爆物编号
        第二位 = 救援目标编号
        第三位 = 安置区编号

    （另外也兼容带加号的写法，比如 "3+2+1"，以防以后改格式）

    参数：
        payload - 二维码扫出来的字符串

    返回：
        (排爆物颜色, 救援目标颜色, 安置区颜色)   - 解析成功
        None                                     - 格式错 / 编号超出表范围
    """
    payload = payload.strip()          # 去掉首尾的空格和换行

    if "+" in payload:
        parts = payload.split("+")     # "1+3+2" -> ["1", "3", "2"]
    elif len(payload) == 3:
        parts = list(payload)          # "132" -> ["1", "3", "2"]
    else:
        return None

    if len(parts) != 3:            # 不是三段，格式不对
        return None

    # 去掉每段可能带的空格
    parts = [p.strip() for p in parts]

    a, b, c = parts                # 拆成三个编号

    # 三个编号都必须能在映射表里找到
    if a not in BOMB_MAP or b not in RESCUE_MAP or c not in AREA_MAP:
        return None

    # 翻译成颜色名
    return (BOMB_MAP[a], RESCUE_MAP[b], AREA_MAP[c])


# ==========================================================
#  救援目标追踪
# ==========================================================
#
#  为什么需要追踪？
#      转盘在转，目标一直动。每帧全图搜索虽然也能找到，
#      但遇到画面里别处的同色物体容易被带偏。
#
#  ROI（Region Of Interest，感兴趣区域）是什么？
#      就是"只看画面的这一小块"。
#      知道目标上一帧在哪，这一帧就只在它附近找，快且稳。
#
#  状态机：
#
#       [未追踪] --找到目标--> [追踪中] --连续10帧没动--> [已锁定]
#           ^                      |                        |
#           |                      | 连续10帧找不到          | 连续10帧找不到
#           +----------------------+------------------------+
#
#      [已锁定] 的意思是：转盘停了，坐标固定，电控可以直接伸手抓。

# 追踪状态，用一个字典存所有状态变量
track = {
    "active": False,     # 是否已经在用 ROI 追踪
    "locked": False,     # 是否已经判定静止、锁定了坐标
    "cx": 0,             # 上一次的中心 x
    "cy": 0,             # 上一次的中心 y
    "r": 0,              # 上一次的半径
    "static_cnt": 0,     # 连续"没动"的帧数
    "lost_cnt": 0,       # 连续"找不到"的帧数
}


def reset_track():
    """把追踪状态清空。扫码成功后、或者目标丢失后调用。"""
    track["active"] = False
    track["locked"] = False
    track["static_cnt"] = 0
    track["lost_cnt"] = 0


def track_rescue(img, color):
    """
    救援目标专用：ROI 追踪 + 静止锁定。

    返回 (cx, cy, r) 或 None。
    """

    # ---------- 情况一：已经锁定了 ----------
    if track["locked"]:
        # 虽然锁定了，但还是要确认目标没跑掉
        # 在锁定点周围开个小窗口看看
        x = max(0, track["cx"] - ROI_MARGIN)
        y = max(0, track["cy"] - ROI_MARGIN)
        w = min(img.width() - x, ROI_MARGIN * 2)
        h = min(img.height() - y, ROI_MARGIN * 2)

        hit = find_color(img, color, roi=(x, y, w, h))

        if hit is None:
            # 这一帧没看到，不急着解除，可能是闪了一下
            track["lost_cnt"] += 1
            if track["lost_cnt"] >= LOST_FRAMES:
                reset_track()               # 确认跑掉了，解除锁定
                return None
            # 还没到确认时间，继续沿用旧坐标
            return (track["cx"], track["cy"], track["r"])

        # 还在，更新一下精确坐标
        track["lost_cnt"] = 0
        track["cx"], track["cy"], track["r"] = hit
        return hit

    # ---------- 情况二：在追踪中，或者还没开始 ----------
    if track["active"]:
        # 在上一帧位置附近找
        x = max(0, track["cx"] - ROI_MARGIN)
        y = max(0, track["cy"] - ROI_MARGIN)
        w = min(img.width() - x, ROI_MARGIN * 2)
        h = min(img.height() - y, ROI_MARGIN * 2)

        hit = find_color(img, color, roi=(x, y, w, h))

        if hit is None:
            # 在小窗口里没找到，可能是移动太快跑出窗口了
            # 退回全图再找一次
            hit = find_color(img, color)
    else:
        # 还没开始追踪，直接全图搜索
        hit = find_color(img, color)

    if hit is None:
        track["lost_cnt"] += 1
        if track["lost_cnt"] >= LOST_FRAMES:
            track["active"] = False         # 跟丢了，下次重新全图搜
            track["static_cnt"] = 0
        return None

    # ---------- 找到了，判断有没有在动 ----------
    track["lost_cnt"] = 0
    cx, cy, r = hit

    if track["active"]:
        # 和上一帧比，位移了多少
        moved = abs(cx - track["cx"]) + abs(cy - track["cy"])

        if moved < STATIC_DIST:
            # 基本没动
            track["static_cnt"] += 1
            if track["static_cnt"] >= STATIC_FRAMES:
                track["locked"] = True
                print("RESCUE 静止，锁定坐标")
        else:
            # 动了，计数清零
            track["static_cnt"] = 0

    # 更新状态
    track["cx"], track["cy"], track["r"] = cx, cy, r
    track["active"] = True

    return hit


# ==========================================================
#  主 程 序
# ==========================================================

def main():
    init_camera()                       # 开摄像头
    uart = UART(UART_ID, BAUD)          # 开串口

    # ---------- 决定从哪个阶段开始 ----------
    if TASK_OVERRIDE is not None:
        # 调试模式：跳过扫码，直接给三个颜色
        a, b, c = TASK_OVERRIDE
        bomb = BOMB_MAP.get(a)
        rescue = RESCUE_MAP.get(b)
        area = AREA_MAP.get(c)
        stage = "FIND"
        print("DEBUG 排爆物=%s 救援=%s 安置区=%s" % (bomb, rescue, area))
    else:
        # 正常模式：先扫码
        bomb = rescue = area = None
        stage = "SCAN"
        print("阶段1: 扫码（对着二维码）")

    clock = time.clock()                # 用来算帧率
    last_send = time.ticks_ms()         # 上次发送的时间

    while True:
        clock.tick()                    # 记录这一帧开始的时间
        img = sensor.snapshot()         # 拍一张，img 就是这一帧画面

        # ================= 阶段1：扫码 =================
        if stage == "SCAN":
            # find_qrcodes() 会找出画面里所有二维码
            codes = img.find_qrcodes()

            if codes:
                payload = codes[0].payload()      # 取第一个二维码的内容
                img.draw_rectangle(codes[0].rect(), color=(255, 0, 255))
                print("扫到:", payload)

                result = parse_qr(payload)
                if result is None:
                    print("  格式不对，需要 A+B+C，且编码在映射表内")
                else:
                    bomb, rescue, area = result
                    reset_track()                 # 新任务，清掉旧的追踪状态
                    stage = "FIND"
                    print("  排爆物 =", bomb)
                    print("  救援目标 =", rescue)
                    print("  安置区 =", area)

            print("SCAN fps=%.1f" % clock.fps())
            continue                          # 扫码阶段不做识别，直接下一帧

        # ================= 阶段2：识别三个目标 =================
        # 限速：不用每帧都发，按 SEND_EVERY_MS 控制频率
        now = time.ticks_ms()
        if time.ticks_diff(now, last_send) < SEND_EVERY_MS:
            continue
        last_send = now

        # 依次处理三个目标
        for role, color in (("BOMB", bomb), ("RESCUE", rescue), ("AREA", area)):

            if role == "RESCUE":
                # 救援目标要走追踪逻辑
                hit = track_rescue(img, color)
            else:
                # 排爆物和安置区不走追踪，直接全图找
                hit = find_color(img, color)

            # 组装要发送的一行
            if hit is None:
                line = "%s,%s,0,0,0\n" % (role, color)
            else:
                cx, cy, r = hit
                line = "%s,%s,%d,%d,%d\n" % (role, color, cx, cy, r)

            uart.write(line)      # 发出去
            print(line.strip())   # 同时在终端打印一份，方便调试

        print("fps=%.1f" % clock.fps())


# 程序入口：直接运行就执行 main()
main()
