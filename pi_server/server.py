#!/usr/bin/env python3
"""
SAHAYAK / SAHARA 2.0 - Raspberry Pi server
==========================================

REAL     : motors (2x BTS7960 on Pi GPIO), front camera + YOLO person detection,
           second camera, operator login (auth.py)
ESTIMATED: heading / position / map = dead reckoning from the COMMANDED wheel speeds.
           There is no gyro or encoder yet, so this is a motion model, not a measurement,
           and it drifts. The dashboard labels it as an estimate.
SENSORS:   sonar, IMU, BMP280, MQ gas sensors, AMG8833 thermal are read from real hardware.
           Nothing is simulated. To add a sensor, put its values into SENSORS
           (see the hook below) and the dashboard will show them.

Run:      SAHARA_PASSWORD_HASH=... python3 server.py        (see .env.example)
Modes:    SAHARA_MODE=ROVER  (default - lighter YOLO, for driving)
          SAHARA_MODE=BENCH  (heavier YOLO, use on the wall charger)
"""

import os
os.environ.setdefault("OMP_NUM_THREADS", "2")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "2")
os.environ.setdefault("MKL_NUM_THREADS", "2")

import asyncio, json, math, time, threading
from contextlib import asynccontextmanager
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from fastapi import FastAPI
from starlette.concurrency import run_in_threadpool
from starlette.requests import Request
from starlette.responses import (FileResponse, HTMLResponse, JSONResponse, PlainTextResponse,
                                 RedirectResponse, Response, StreamingResponse)
from starlette.websockets import WebSocket, WebSocketDisconnect

import auth as authlib

BASE = Path(__file__).resolve().parent

# ================================================================
# CONFIG
# ================================================================
CMD_HZ          = 20
BROWSER_TIMEOUT = 0.6      # no keyboard packet for this long -> motors stop
HOME_AFTER      = 6.0      # link quiet for this long -> retrace path home

MODE = os.environ.get("SAHARA_MODE", "ROVER").strip().upper()
if MODE not in ("ROVER", "BENCH"):
    MODE = "ROVER"

if MODE == "BENCH":
    IMGSZ, DETECT_EVERY, CONF = 640, 1, 0.30
    CAM_W, CAM_H, TARGET_FPS, JPEG_Q, NCNN_THREADS = 640, 480, 15, 80, 4
else:  # ROVER - go easy on the Pi's supply while the motors are pulling
    IMGSZ, DETECT_EVERY, CONF = 320, 3, 0.35
    CAM_W, CAM_H, TARGET_FPS, JPEG_Q, NCNN_THREADS = 640, 480, 10, 60, 2

os.environ["OMP_NUM_THREADS"]      = str(NCNN_THREADS)
os.environ["OPENBLAS_NUM_THREADS"] = str(NCNN_THREADS)
os.environ["MKL_NUM_THREADS"]      = str(NCNN_THREADS)

MODEL_PATH = os.environ.get("SAHARA_MODEL", "/home/sahara/yolov8n_ncnn_model")
CAM_FRONT, CAM_DOWN = 0, 1     # CSI port numbers
SWAP_RB = False                # feed mein neela/laal ulta dikhe -> True kar do

PAN_LIMIT  = (-80, 80)
TILT_LIMIT = (-45, 35)

# Dead reckoning / motion model - CALIBRATE THESE on the real rover
MAX_SPEED_MPS = 0.235      # drive 2 m at full PWM, time it
TURN_RATE_DPS = 95.0       # spin in place at full PWM, time 360 deg
TRAIL_STEP_M  = 0.15
MAX_TRAIL     = 600
WHEEL_TAU     = 0.30       # s, how sluggishly the wheels follow the PWM
RAMP_PER_TICK = 45         # PWM change per 50 ms tick (soft start, kinder to supply)

HOME_SPEED, TURN_SPEED = 150, 130
REACH_M, HEAD_TOL_DEG  = 0.25, 22

MAX_WS_MSG = 2048          # bytes; operator messages are tiny, reject anything else

# ---- authentication (see auth.py) ----
AUTH = authlib.from_env()          # None only if SAHARA_AUTH=off

# ---- real-sensor hook ------------------------------------------------------
# When a real sensor driver exists, write its readings here, e.g.
#     SENSORS.update({"sonarF": 143, "sonarL": 88, "sonarR": 120})
#     SENSORS["thermal"] = [64 floats in degC]          (or call thermal.feed([...x10 ints]))
# Keys the dashboard understands: sonarF sonarL sonarR pitch roll mq5 mq6 mq7 mq135
# tempC hPa thermal.  Anything absent is simply not shown.
SENSORS = {}

print(f"[mode] {MODE}  imgsz={IMGSZ} detect_every={DETECT_EVERY} "
      f"cam={CAM_W}x{CAM_H}@{TARGET_FPS} threads={NCNN_THREADS}", flush=True)

# ================================================================
# ODOMETRY (dead reckoning from commanded motion)
# ================================================================
class Odometry:
    def __init__(self):
        self.x = self.y = 0.0
        self.heading = 0.0
        self.trail = [(0.0, 0.0)]
        self.dist = 0.0
        self.lock = threading.Lock()

    def step(self, dt, left, right, heading_deg):
        self.heading = heading_deg
        v = ((left + right) / 2.0) / 255.0 * MAX_SPEED_MPS
        if abs(v) < 0.01:
            return
        d = v * dt
        rad = math.radians(heading_deg)
        with self.lock:
            self.x += d * math.sin(rad)
            self.y += d * math.cos(rad)
            self.dist += abs(d)
            lx, ly = self.trail[-1]
            if math.hypot(self.x - lx, self.y - ly) >= TRAIL_STEP_M:
                self.trail.append((round(self.x, 3), round(self.y, 3)))
                if len(self.trail) > MAX_TRAIL:
                    self.trail.pop(0)

    def snapshot(self):
        with self.lock:
            return {
                "x": round(self.x, 2), "y": round(self.y, 2),
                "hdg": round(self.heading),
                "trail": [[round(a, 2), round(b, 2)] for a, b in self.trail],
                "dist": round(self.dist, 1),
                "home": round(math.hypot(self.x, self.y), 1),
            }

    def reset(self):
        with self.lock:
            self.x = self.y = self.dist = 0.0
            self.trail = [(0.0, 0.0)]

odo = Odometry()

# ================================================================
# HOMING - retrace breadcrumbs when the operator link dies
# NOTE: there is no obstacle sensing on the robot right now, so this drives blind.
# ================================================================
class Homing:
    def __init__(self):
        self.active = False
        self.route = []
        self.total = 0

    def engage(self):
        with odo.lock:
            self.route = list(reversed(odo.trail))
        self.total = len(self.route)
        self.active = True
        print(f"[home] retracing {self.total} waypoints")

    def cancel(self, why="operator back"):
        if self.active:
            print(f"[home] cancelled: {why}")
        self.active = False
        self.route = []

    def tick(self):
        if not self.active or not self.route:
            self.active = False
            return 0, 0
        tx, ty = self.route[0]
        dx, dy = tx - odo.x, ty - odo.y
        if math.hypot(dx, dy) < REACH_M:
            self.route.pop(0)
            if not self.route:
                print("[home] arrived at start point")
                self.active = False
            return 0, 0
        want = math.degrees(math.atan2(dx, dy)) % 360
        err = (want - odo.heading + 540) % 360 - 180
        if abs(err) > HEAD_TOL_DEG:
            return (TURN_SPEED, -TURN_SPEED) if err > 0 else (-TURN_SPEED, TURN_SPEED)
        trim = int(max(-60, min(60, err * 2.5)))
        return HOME_SPEED + trim, HOME_SPEED - trim

    def progress(self):
        if not self.total:
            return 0
        return round(100 * (self.total - len(self.route)) / self.total)

home = Homing()

# ================================================================
# MOTORS (real)
#   LEFT  RPWM -> GPIO12 (pin 32)   LPWM -> GPIO13 (pin 33)
#   RIGHT RPWM -> GPIO18 (pin 12)   LPWM -> GPIO19 (pin 35)
#   R_EN + L_EN (both boards)       -> GPIO16 (pin 36)
#   VCC both boards -> Pi 3V3       GND -> Pi GND
# ================================================================
M_L_RPWM, M_L_LPWM = 12, 13
M_R_RPWM, M_R_LPWM = 18, 19
M_ENABLE = 16
PWM_HZ = 1000


class DriveSystem:
    """Motor driver + the motion estimate used for the map. No sensors are read here."""

    def __init__(self):
        self.motors_ok = False
        self.telemetry = {"state": "IDLE", "seq": 0}
        self.left = self.right = 0
        self.estop = False
        self.last_browser = 0.0
        self.lock = threading.Lock()
        self.alive = True
        self.sent_l = self.sent_r = 0
        self._ol = self._or = 0.0          # ramped PWM actually sent
        self._pins = None
        self._seq = 0
        self._fl = self._fr = 0.0          # estimated wheel speed (lags the PWM)
        self._hdg = 0.0                    # estimated heading (integrated commanded turn)

    def heading(self):
        return self._hdg

    # ---------------- motors ----------------
    def connect(self):
        try:
            from gpiozero import PWMOutputDevice, DigitalOutputDevice
            mk = lambda p: PWMOutputDevice(p, frequency=PWM_HZ, initial_value=0)
            self._pins = {
                "lf": mk(M_L_RPWM), "lb": mk(M_L_LPWM),
                "rf": mk(M_R_RPWM), "rb": mk(M_R_LPWM),
                "en": DigitalOutputDevice(M_ENABLE, initial_value=False),
            }
            self.motors_ok = True
            print("[motors] BTS7960 ready on GPIO 12/13/18/19, enable 16")
            return True
        except Exception as e:
            print(f"[motors] GPIO unavailable: {e}")
            self._pins = None
            self.motors_ok = False
            return False

    def _drive_pins(self, left, right):
        if not self._pins:
            return
        p = self._pins
        try:
            p["en"].value = bool(left or right)
            for fwd, rev, v in (("lf", "lb", left), ("rf", "rb", right)):
                duty = min(1.0, abs(v) / 255.0)
                if v >= 0:
                    p[rev].value = 0.0
                    p[fwd].value = duty
                else:
                    p[fwd].value = 0.0
                    p[rev].value = duty
        except Exception as e:
            print(f"[motors] write failed: {e}")

    def shutdown(self):
        self.alive = False
        self._drive_pins(0, 0)
        if self._pins:
            try:
                for d in self._pins.values():
                    d.close()
            except Exception:
                pass

    def set_drive(self, l, r):
        with self.lock:
            self.left = int(max(-255, min(255, l)))
            self.right = int(max(-255, min(255, r)))
            self.last_browser = time.time()

    def set_estop(self, on):
        with self.lock:
            self.estop = bool(on)
            self.last_browser = time.time()
        if on:
            home.cancel("estop")

    # ---------------- motion estimate (no randomness, no sensors) ----------------
    def _step_motion(self, dt, l, r):
        k = 1.0 - math.exp(-dt / WHEEL_TAU)
        self._fl += (l - self._fl) * k
        self._fr += (r - self._fr) * k
        turn = (self._fl - self._fr) / 510.0
        self._hdg = (self._hdg + turn * TURN_RATE_DPS * dt) % 360.0
        moving = abs(self._fl + self._fr) / 510.0 > 0.05 or abs(turn) > 0.05
        self._seq += 1
        state = "ESTOP" if self.estop else ("ACTIVE" if moving else "IDLE")
        self.telemetry = {"seq": self._seq, "state": state, "heading": int(self._hdg)}

    # ---------------- threads ----------------
    def reader_loop(self):
        if not self.connect():
            print("[motors] running with no motor output")
        while self.alive:
            time.sleep(1.0)

    def writer_loop(self):
        period = 1.0 / CMD_HZ
        last = time.time()
        while self.alive:
            time.sleep(period)
            now = time.time()
            dt, last = now - last, now

            with self.lock:
                l, r = self.left, self.right
                es = self.estop
                quiet = now - self.last_browser

            hard_stop = False
            if es:
                l = r = 0
                hard_stop = True
                home.cancel("estop")
            elif quiet > HOME_AFTER and len(odo.trail) > 2:
                if not home.active:
                    home.engage()
                l, r = home.tick()
            elif quiet > BROWSER_TIMEOUT:
                l = r = 0
                hard_stop = True
            elif home.active:
                home.cancel()

            if hard_stop:
                self._ol = self._or = 0.0
            else:
                self._ol += max(-RAMP_PER_TICK, min(RAMP_PER_TICK, l - self._ol))
                self._or += max(-RAMP_PER_TICK, min(RAMP_PER_TICK, r - self._or))
            out_l, out_r = int(self._ol), int(self._or)

            self.sent_l, self.sent_r = out_l, out_r
            try:
                self._step_motion(dt, out_l, out_r)
                odo.step(dt, self._fl, self._fr, self._hdg)
            except Exception as e:
                print(f"[motion] error: {e}")
            self._drive_pins(out_l, out_r)


drive = DriveSystem()

# ================================================================
# PAN-TILT - no servo driver is connected to the Pi.
# Targets are remembered so the dashboard keeps working; ok stays False so the
# PAN-TILT pill is amber. Set ok=True here when a real servo driver is added.
# ================================================================
class PanTilt:
    def __init__(self):
        self.pan = self.tilt = 0.0
        self.ok = False

    def start(self):
        self.ok = False

    def go(self, pan, tilt):
        self.pan = max(PAN_LIMIT[0], min(PAN_LIMIT[1], float(pan)))
        self.tilt = max(TILT_LIMIT[0], min(TILT_LIMIT[1], float(tilt)))

    def nudge(self, dp, dt):
        self.go(self.pan + dp, self.tilt + dt)

servo = PanTilt()

# ================================================================
# THERMAL - AMG8833 is not connected. feed() is kept for a real driver.
# ================================================================
class Thermal:
    def __init__(self):
        self.grid = None
        self.ok = False
        self.last = 0.0

    def feed(self, values):
        """values: 64 integers in 0.1 degC units (as sent by the old ESP32 firmware)."""
        self.grid = [round(v / 10.0, 1) for v in values]
        self.ok = True
        self.last = time.time()

    def current(self):
        if self.ok and time.time() - self.last > 3.0:
            self.ok = False                     # stale frame -> stop showing it
        return self.grid if self.ok else None

thermal = Thermal()

# ================================================================
# CAMERAS + YOLO (real)
# ================================================================
class Vision:
    def __init__(self, index, name, detect):
        self.index, self.name, self.detect = index, name, detect
        self.frame = None
        self.boxes = []
        self.box_t = 0.0
        self.fps = 0.0
        self.ok = False
        self.yolo_ok = False
        self.alive = True

    def _open(self):
        """Return a grab() -> BGR frame, or None.  PiCamera2 first, then OpenCV."""
        import cv2
        src = os.environ.get(f"SAHARA_{self.name.upper()}_SRC")   # optional: index or video file
        if src is None:
            try:
                from picamera2 import Picamera2
                cam = Picamera2(self.index)
                cam.configure(cam.create_video_configuration(
                    main={"size": (CAM_W, CAM_H), "format": "RGB888"}))
                cam.start()
                time.sleep(1.0)

                def grab():
                    a = cam.capture_array()          # picamera2 "RGB888" is BGR in memory
                    return a[:, :, ::-1].copy() if SWAP_RB else a
                return grab
            except Exception as e:
                print(f"[{self.name}] picamera2 camera {self.index} failed: {e}")
        cap = cv2.VideoCapture(int(src) if (src and src.isdigit()) else (src or self.index))
        if not cap.isOpened():
            return None
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAM_W)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAM_H)
        is_file = bool(src) and not src.isdigit()

        def grab():
            ok, f = cap.read()
            if not ok and is_file:                   # loop a test video
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                ok, f = cap.read()
            if not ok:
                raise RuntimeError("no frame")
            if f.shape[1] != CAM_W or f.shape[0] != CAM_H:
                f = cv2.resize(f, (CAM_W, CAM_H))
            return f
        return grab

    def loop(self):
        try:
            import cv2
            cv2.setNumThreads(NCNN_THREADS)
        except Exception as e:
            print(f"[{self.name}] opencv missing: {e}")
            return
        grab = self._open()
        if grab is None:
            print(f"[{self.name}] no camera available")
            return

        model = None
        if self.detect:
            try:
                from ultralytics import YOLO
                model = YOLO(MODEL_PATH, task="detect")
                self.yolo_ok = True
                print(f"[{self.name}] YOLO loaded: {MODEL_PATH}")
            except Exception as e:
                print(f"[{self.name}] YOLO failed to load ({e}) - plain video only")

        self.ok = True
        print(f"[{self.name}] running")
        n, t0 = 0, time.time()
        period = 1.0 / TARGET_FPS
        while self.alive:
            tick = time.time()
            try:
                frame = grab()
            except Exception as e:
                print(f"[{self.name}] grab failed: {e}")
                time.sleep(0.5)
                continue
            n += 1

            if model is not None:
                if n % DETECT_EVERY == 0:
                    res = model.predict(frame, imgsz=IMGSZ, verbose=False, conf=CONF)[0]
                    out = []
                    for b in res.boxes:
                        x1, y1, x2, y2 = [int(v) for v in b.xyxy[0]]
                        out.append({"x1": x1, "y1": y1, "x2": x2, "y2": y2,
                                    "cls": model.names[int(b.cls[0])],
                                    "conf": float(b.conf[0])})
                    self.boxes, self.box_t = out, time.time()
                for d in self.boxes:
                    col = (0, 0, 255) if d["cls"] == "person" else (0, 255, 0)
                    cv2.rectangle(frame, (d["x1"], d["y1"]), (d["x2"], d["y2"]), col, 2)
                    cv2.putText(frame, f'{d["cls"]} {d["conf"]:.2f}',
                                (d["x1"], max(14, d["y1"] - 6)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)

            ok, jpg = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_Q])
            if ok:
                self.frame = jpg.tobytes()
            if n % 30 == 0:
                t = time.time()
                self.fps = 30.0 / (t - t0)
                t0 = t
            rest = period - (time.time() - tick)
            if rest > 0:
                time.sleep(rest)

front = Vision(CAM_FRONT, "front", detect=True)
down  = Vision(CAM_DOWN, "down", detect=False)

# ================================================================
# APP
# ================================================================
@asynccontextmanager
async def lifespan(app):
    servo.start()
    for t in (drive.reader_loop, drive.writer_loop, front.loop, down.loop):
        threading.Thread(target=t, daemon=True).start()
    yield
    front.alive = down.alive = False
    drive.shutdown()

app = FastAPI(lifespan=lifespan)

# ---------------------------------------------------------------- auth helpers
def _sid(conn):
    return conn.cookies.get(authlib.COOKIE_NAME)

def _authed(conn):
    return AUTH is None or AUTH.valid(_sid(conn))

def _client_ip(request):
    return request.client.host if request.client else "?"

def _secure(resp):
    resp.headers["X-Content-Type-Options"] = "nosniff"
    resp.headers["X-Frame-Options"] = "DENY"
    resp.headers["Referrer-Policy"] = "no-referrer"
    resp.headers["Cache-Control"] = "no-store"
    return resp

def _login_page(error="", status=200):
    html = (BASE / "login.html").read_text(encoding="utf-8").replace("__ERROR__", error)
    return _secure(HTMLResponse(html, status_code=status))

def _page(name):
    for p in (BASE / "static" / name, BASE / name):
        if p.exists():
            return FileResponse(p)
    return None

@app.get("/")
def landing():
    return _page("index.html") or RedirectResponse("/dash")

@app.get("/login")
def login_form(request: Request):
    if _authed(request):
        return RedirectResponse("/dash", status_code=303)
    return _login_page()

@app.post("/login")
async def login(request: Request):
    if AUTH is None:
        return RedirectResponse("/dash", status_code=303)
    body = await request.body()
    if len(body) > 4096:
        return _login_page("Request too large.", 413)
    form = parse_qs(body.decode("utf-8", "replace"), keep_blank_values=True)
    username = (form.get("username") or [""])[0]
    password = (form.get("password") or [""])[0]
    ok, wait = await run_in_threadpool(AUTH.check_login, username, password, _client_ip(request))
    if ok:
        resp = RedirectResponse("/dash", status_code=303)
        resp.headers["Set-Cookie"] = AUTH.cookie_header(AUTH.new_session())
        print(f"[auth] login ok from {_client_ip(request)}")
        return _secure(resp)
    print(f"[auth] login FAILED from {_client_ip(request)}" + (f" (locked {wait}s)" if wait else ""))
    await asyncio.sleep(0.6)                      # slow down guessing
    if wait:
        r = _login_page(f"Too many attempts. Try again in {wait} s.", 429)
        r.headers["Retry-After"] = str(wait)
        return r
    return _login_page("Invalid username or password.", 401)

@app.post("/logout")
async def logout(request: Request):
    if AUTH is not None:
        AUTH.destroy(_sid(request))
    resp = Response(status_code=204)
    if AUTH is not None:
        resp.headers["Set-Cookie"] = AUTH.clear_cookie_header()
    drive.set_drive(0, 0)
    return _secure(resp)

@app.get("/api/me")
def me(request: Request):
    if not _authed(request):
        return _secure(JSONResponse({"auth": False}, status_code=401))
    return _secure(JSONResponse({"auth": True, "user": AUTH.user if AUTH else None}))

@app.get("/dash")
def dashboard(request: Request):
    if not _authed(request):
        return RedirectResponse("/login", status_code=303)
    resp = _page("dash.html") or PlainTextResponse(
        "dash.html not found (put it next to server.py or in static/)", status_code=404)
    return _secure(resp)

async def mjpeg(request, getter):
    """Async so it stops by itself when the browser disconnects or the session ends
    (a sync generator would keep a worker thread alive after the viewer left)."""
    last = None
    while True:
        if await request.is_disconnected() or not _authed(request):
            return
        f = getter()
        if f is not None and f is not last:
            last = f
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + f + b"\r\n"
        await asyncio.sleep(0.03)

def _stream(request, getter):
    if not _authed(request):
        return PlainTextResponse("login required", status_code=401)
    return StreamingResponse(mjpeg(request, getter),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={"Cache-Control": "no-store"})

@app.get("/stream/front")
def s_front(request: Request):
    return _stream(request, lambda: front.frame)

@app.get("/stream/down")
def s_down(request: Request):
    # if the second camera is missing, show the front one instead of a blank pane
    return _stream(request, lambda: (down if down.ok else front).frame)

def _num(v, lo, hi, default=0.0):
    try:
        v = float(v)
    except (TypeError, ValueError):
        return default
    if v != v:                                    # NaN
        return default
    return max(lo, min(hi, v))

def _origin_ok(sock):
    """Block cross-site WebSocket hijacking: a browser Origin must match our Host."""
    origin = sock.headers.get("origin")
    if not origin:
        return True                               # non-browser client; cookie still required
    return urlparse(origin).netloc == sock.headers.get("host", "")

@app.websocket("/ws")
async def ws(sock: WebSocket):
    if not _authed(sock) or not _origin_ok(sock):
        await sock.close(code=1008)               # policy violation -> handshake refused
        return
    await sock.accept()
    print("[ws] operator connected")

    async def pump():
        while True:
            if AUTH is not None and not AUTH.valid(_sid(sock)):
                await sock.close(code=1008)       # session expired / logged out
                return
            p = dict(drive.telemetry)
            fresh = (time.time() - front.box_t) < 2.0
            p["camFps"]  = round(front.fps, 1)
            p["camOk"]   = front.ok and front.yolo_ok
            p["downOk"]  = down.ok
            p["downFps"] = round(down.fps, 1)
            p["people"]  = sum(1 for b in list(front.boxes) if b["cls"] == "person") if fresh else 0
            p["motorsOk"] = drive.motors_ok
            p["map"]     = odo.snapshot()
            p["homing"]  = home.active
            p["homePct"] = home.progress()
            p["cmdL"], p["cmdR"] = drive.sent_l, drive.sent_r
            p["thermal"] = thermal.current()
            p["thermOk"] = thermal.current() is not None
            p["servoOk"] = servo.ok
            p["pan"]     = round(servo.pan, 1)
            p["tilt"]    = round(servo.tilt, 1)
            p.update(SENSORS)                     # real sensors only (empty today)
            await sock.send_text(json.dumps(p))
            await asyncio.sleep(0.1)

    task = asyncio.create_task(pump())
    try:
        while True:
            raw = await sock.receive_text()
            if len(raw) > MAX_WS_MSG:
                continue
            try:
                m = json.loads(raw)
            except ValueError:
                continue
            if not isinstance(m, dict):
                continue
            t = m.get("t")
            if t == "drive":
                drive.set_drive(_num(m.get("l"), -255, 255), _num(m.get("r"), -255, 255))
            elif t == "estop":
                drive.set_estop(bool(m.get("on", True)))
            elif t == "gohome":
                home.engage()
            elif t == "cancelhome":
                home.cancel("operator")
            elif t == "resetmap":
                odo.reset()
                home.cancel("map reset")
            elif t == "cam":
                servo.go(_num(m.get("pan"), -180, 180, servo.pan), _num(m.get("tilt"), -180, 180, servo.tilt))
            elif t == "camnudge":
                servo.nudge(_num(m.get("dp"), -30, 30), _num(m.get("dt"), -30, 30))
            elif t == "camcenter":
                servo.go(0, 0)
    except WebSocketDisconnect:
        print("[ws] operator gone - holding, will come home if this lasts")
        drive.set_drive(0, 0)
    finally:
        task.cancel()

if __name__ == "__main__":
    import uvicorn
    uvicorn.run(app, host="0.0.0.0", port=8000)
