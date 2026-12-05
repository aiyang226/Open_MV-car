import sensor, time
from machine import UART
TEST_STAGE = 0
TEST_COLORS = ("BLUE", "YELLOW", "BLACK")
AUTO_ROTATE = False
AUTO_SECONDS = 15
UART_ID = 3
BAUD = 115200
SEND_MS = 50
SEND_REPEAT = 5
BOMB_ROI = None
SCAN_WINDOW = (400, 200, 340, 340)
TT_ROI = None
PLATFORM_COLORS = ("RED", "YELLOW", "GREEN", "LIGHT_BLUE", "BLUE", "BLACK")
BALL_LAND = 1
TT_LAND = 1
CIRCLE_THRESHOLD = 2000
CIRCLE_R_MIN = 30
CIRCLE_R_MAX = 120
COLOR_MIN_PX = 300
BALL = (60, 500, 700, 10000, 1.2)
AREA_SHAPE = (200, 700, 500, 100000, 3.0)
BOMB_SHAPE = (100, 600, 600, 80000, 3.0)
TH = {
	"RED":		 (20, 50, 0, 70, 15, 90),
	"GREEN":	   (25, 80, -70, -25, 5, 65),
	"BLUE":		(1, 53, -1, 28, -100, -44),
	"YELLOW":	  (40, 80, -25, 16, 30, 120),
	"LIGHT_BLUE":  (17, 47, -17, 8, -64, -13),
	"BLACK":	   (0, 17, -20, -1, -5, 15),
}
BOMB_MAP   = {"1": "BLUE", "2": "GREEN", "3": "RED"}
RESCUE_MAP = {"1": "RED", "2": "YELLOW", "3": "GREEN",
			  "4": "LIGHT_BLUE", "5": "BLUE", "6": "BLACK"}
AREA_MAP   = {"1": "RED", "2": "BLUE", "3": "BLACK"}
BOMB_BALLS = ("BLUE", "GREEN", "RED")
AREA_BALLS = ("RED", "BLUE", "BLACK")
T_LAND = 2
def send_coordinates(uart, x):
	try:
		uart.write("@{}#\n".format(x))
		print("发送成功")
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
mem = {"seq": [], "cnt": {}}
def reset_memory():
	mem["seq"] = []
	mem["cnt"] = {}
def update_memory(img, colors, target, size=BALL):
	balls = []
	for c in colors:
		hit = find(img, c, size, roi=BOMB_ROI)
		if hit is None:
			mem["cnt"][c] = 0
			continue
		mem["cnt"][c] = mem["cnt"].get(c, 0) + 1
		balls.append((c, hit[0], hit[1], hit[2]))
	balls.sort(key=lambda b: b[1])
	for b in balls:
		c = b[0]
		if mem["cnt"][c] >= BALL_LAND and c not in mem["seq"]:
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
ts = {"cand": 0, "stable": 0, "sent": 0}
def reset_t_send():
	ts["cand"] = 0
	ts["stable"] = 0
	ts["sent"] = 0
def try_send_t(uart, idx, tag, target):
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
tt = {"cur": None, "cand": None, "stable": 0}
def reset_turntable():
	tt["cur"] = None
	tt["cand"] = None
	tt["stable"] = 0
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
		if tt["stable"] == TT_LAND and color != tt["cur"]:
			tt["cur"] = color
			print("转进来一个 %s" % color)
	if hit is None or tt["stable"] < TT_LAND:
		return hit, 0, 0, "[转盘] 当前还没认准"
	is_target = 1 if tt["cand"] == target else 0
	return hit, 1, is_target, "[转盘] 当前 %s（目标 %s）-> %s" % (
		tt["cand"], target, "发 1" if is_target else "不发")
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
	global _exposure_now
	_exposure_now = us
	lock_camera()
def set_stage_camera(stage):
	sensor.set_framesize(sensor.QVGA)
	sensor.set_framerate(FRAMERATE)
	sensor.skip_frames(time=100)
	lock_camera()
EXPOSURE_US = 20000
SCAN_EXPOSURE_US = 21000
_exposure_now = EXPOSURE_US
FRAMERATE = 10
SCAN_FRAMRATE = 5
GAIN_DB = 0.0
REAPPLY_EVERY = 15
def lock_camera():
	try:
		sensor.set_auto_gain(False, gain_db=GAIN_DB)
	except Exception:
		pass
	try:
		sensor.set_auto_whitebal(False)
	except Exception:
		pass
	try:
		sensor.set_auto_exposure(False, _exposure_now - 1)
		sensor.set_auto_exposure(False, _exposure_now)
	except Exception:
		pass
def main():
	sensor.reset()
	sensor.set_pixformat(sensor.RGB565)
	if TEST_STAGE != 0 or AUTO_ROTATE:
		sensor.set_framesize(sensor.QVGA)
		sensor.set_framerate(FRAMERATE)
	else:
		sensor.set_framesize(sensor.HD)
		sensor.set_framerate(SCAN_FRAMRATE)
		sensor.set_windowing(SCAN_WINDOW)
	lock_camera()
	sensor.skip_frames(time=500)
	lock_camera()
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
	last_cam_dbg = time.ticks_ms()
	last_stage = -1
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
	stage_t0 = time.ticks_ms()
	frame_cnt = 0
	while True:
		clock.tick()
		img = sensor.snapshot()
		now = time.ticks_ms()
		frame_cnt += 1
		if REAPPLY_EVERY > 0 and frame_cnt % REAPPLY_EVERY == 0:
			lock_camera()
		if stage != last_stage:
			last_stage = stage
			repeat_cnt = 0
			reset_memory()
			reset_t_send()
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
			set_exposure_now(EXPOSURE_US)
			print("[CAM] 识别曝光 = %d us" % EXPOSURE_US)
			continue
		if stage == 0:
			continue
		if time.ticks_diff(now, last) < SEND_MS:
			continue
		last = now
		t_state = 0
		t_next = 0
		info = ""
		if stage == 1:
			idx, info = update_memory(img, BOMB_BALLS, bomb, BOMB_SHAPE)
			info = "[排爆区] %s" % info
			try_send_t(uart, idx, "排爆区", bomb)
		if stage == 3:
			idx, info = update_memory(img, AREA_BALLS, area, AREA_SHAPE)
			info = "[安置区] %s" % info
			try_send_t(uart, idx, "安置区", area)
		if stage == 2:
			hit_rescue, t_state, t_next, info = update_turntable(img, rescue)
			if t_state == 1 and t_next == 1:
				if repeat_cnt < SEND_REPEAT:
					send_coordinates(uart, "grap")
					repeat_cnt += 1
			else:
				repeat_cnt = 0
		if time.ticks_diff(now, last_dbg) >= 500:
			last_dbg = now
			print("[阶段%d] %s" % (stage, info))
			print("		  fps=%.1f  repeat=%d"
				  % (clock.fps(), repeat_cnt))
main()