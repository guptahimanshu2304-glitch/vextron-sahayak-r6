"""End-to-end: HTTP + WebSocket against the real server.py (offline, ASGI). Needs no hardware."""
import asyncio, json, os, sys, unittest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, ".."))
if os.environ.get("USE_FASTAPI_SHIM", "1") == "1":     # offline machines without fastapi
    sys.path.insert(0, os.path.join(HERE, "shim"))
os.environ["SAHARA_PASSWORD"] = "test-password-123"
os.environ["SAHARA_USER"] = "operator"
os.environ.pop("SAHARA_AUTH", None)

import server  # noqa: E402

COOKIE = "sahara_sid"


async def http(method, path, headers=None, body=b""):
    h = [(k.lower().encode(), v.encode()) for k, v in (headers or {}).items()]
    scope = {"type": "http", "asgi": {"version": "3.0"}, "http_version": "1.1", "method": method,
             "scheme": "http", "path": path, "raw_path": path.encode(), "query_string": b"",
             "headers": h, "client": ("9.9.9.9", 1), "server": ("pi", 8000), "root_path": ""}
    sent, done, fed = [], asyncio.Event(), {"b": False}

    async def receive():
        if not fed["b"]:
            fed["b"] = True
            return {"type": "http.request", "body": body, "more_body": False}
        await done.wait()
        return {"type": "http.disconnect"}

    async def send(m):
        sent.append(m)
        if m["type"] == "http.response.body" and not m.get("more_body"):
            done.set()

    t = asyncio.create_task(server.app(scope, receive, send))
    try:
        await asyncio.wait_for(done.wait(), 1.5)
    except asyncio.TimeoutError:
        pass
    t.cancel()
    start = next(m for m in sent if m["type"] == "http.response.start")
    hd = {}
    for k, v in start["headers"]:
        hd.setdefault(k.decode().lower(), []).append(v.decode())
    return start["status"], hd, b"".join(m.get("body", b"") for m in sent if m["type"] == "http.response.body")


class WS:
    def __init__(self, headers):
        self.inbox, self.out = asyncio.Queue(), asyncio.Queue()
        self.headers = [(k.lower().encode(), v.encode()) for k, v in headers.items()]

    async def open(self):
        scope = {"type": "websocket", "asgi": {"version": "3.0"}, "scheme": "ws", "path": "/ws", "raw_path": b"/ws",
                 "query_string": b"", "headers": self.headers, "client": ("9.9.9.9", 1), "server": ("pi", 8000),
                 "subprotocols": [], "root_path": ""}
        await self.inbox.put({"type": "websocket.connect"})
        self.task = asyncio.create_task(server.app(scope, self.inbox.get, self.out.put))
        m = await asyncio.wait_for(self.out.get(), 3)
        return m["type"]            # websocket.accept or websocket.close

    async def send(self, text):
        await self.inbox.put({"type": "websocket.receive", "text": text})

    async def latest(self, timeout=3):
        while not self.out.empty():
            self.out.get_nowait()
        while True:
            m = await asyncio.wait_for(self.out.get(), timeout)
            if m["type"] == "websocket.send":
                return json.loads(m["text"])
            if m["type"] == "websocket.close":
                return None

    async def close(self):
        await self.inbox.put({"type": "websocket.disconnect", "code": 1000})
        try:
            await asyncio.wait_for(self.task, 3)
        except Exception:
            pass


def form(u, p):
    from urllib.parse import urlencode
    return urlencode({"username": u, "password": p}).encode()


class T(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        server.drive.alive = server.front.alive = server.down.alive = True   # module singletons survive between tests
        server.drive.estop = False
        server.drive.left = server.drive.right = 0
        self.cm = server.app.router.lifespan_context(server.app)
        await self.cm.__aenter__()
        server.AUTH._fails.clear(); server.AUTH._locked.clear()
        self.addAsyncCleanup(self.cm.__aexit__, None, None, None)

    async def login(self):
        st, hd, _ = await http("POST", "/login", {"content-type": "application/x-www-form-urlencoded"},
                               form("operator", "test-password-123"))
        self.assertEqual(st, 303)
        self.assertEqual(hd["location"], ["/dash"])
        sc = hd["set-cookie"][0]
        return sc.split(";")[0], sc

    # ------------------------------------------------------------ gatekeeping
    async def test_public_and_protected_routes(self):
        self.assertEqual((await http("GET", "/"))[0], 200)                       # landing stays public
        self.assertEqual((await http("GET", "/login"))[0], 200)
        st, hd, _ = await http("GET", "/dash")
        self.assertEqual((st, hd["location"]), (303, ["/login"]))
        for path in ("/stream/front", "/stream/down", "/api/me"):
            self.assertEqual((await http("GET", path))[0], 401, path)
        st, hd, _ = await http("GET", "/dash", {"cookie": f"{COOKIE}=forged-value"})
        self.assertEqual(st, 303)

    async def test_login_failures(self):
        st, _, body = await http("POST", "/login", {}, form("operator", "wrong-password"))
        self.assertEqual(st, 401)
        self.assertIn(b"Invalid username or password", body)
        st, _, _ = await http("POST", "/login", {}, form("intruder", "test-password-123"))
        self.assertEqual(st, 401)
        st, hd, _ = await http("POST", "/login", {}, b"x" * 5000)
        self.assertEqual(st, 413)

    async def test_bruteforce_lockout(self):
        codes = [(await http("POST", "/login", {}, form("operator", f"guess{i}")))[0] for i in range(7)]
        self.assertIn(429, codes)
        st, hd, _ = await http("POST", "/login", {}, form("operator", "test-password-123"))
        self.assertEqual(st, 429)                      # locked even with the right password
        self.assertIn("retry-after", hd)

    async def test_login_cookie_and_dashboard(self):
        cookie, raw = await self.login()
        for flag in ("HttpOnly", "SameSite=Strict"):
            self.assertIn(flag, raw)
        st, hd, body = await http("GET", "/dash", {"cookie": cookie})
        self.assertEqual(st, 200)
        self.assertIn(b"SAHARA 2.0", body)
        self.assertEqual(hd["x-frame-options"], ["DENY"])
        self.assertEqual((await http("GET", "/api/me", {"cookie": cookie}))[0], 200)
        st, hd, _ = await http("GET", "/login", {"cookie": cookie})                 # already signed in
        self.assertEqual(st, 303)
        st, _, body = await http("GET", "/stream/front", {"cookie": cookie, "x-test": "1"})  # authorised path reaches the stream
        self.assertNotEqual(st, 401)

    # ------------------------------------------------------------ websocket
    async def test_ws_requires_login_and_same_origin(self):
        self.assertEqual(await WS({"host": "pi:8000"}).open(), "websocket.close")
        cookie, _ = await self.login()
        self.assertEqual(await WS({"host": "pi:8000", "cookie": cookie, "origin": "http://evil.example"}).open(),
                         "websocket.close")                                          # cross-site hijack blocked
        ws = WS({"host": "pi:8000", "cookie": cookie, "origin": "http://pi:8000"})
        self.assertEqual(await ws.open(), "websocket.accept")
        await ws.close()

    async def test_telemetry_has_no_simulated_sensors(self):
        cookie, _ = await self.login()
        ws = WS({"host": "pi:8000", "cookie": cookie})
        await ws.open()
        t = await ws.latest()
        for k in ("sonarF", "sonarL", "sonarR", "pitch", "roll", "mq5", "mq6", "mq7", "mq135", "tempC", "hPa"):
            self.assertNotIn(k, t, f"{k} must not be sent when no real sensor exists")
        self.assertIsNone(t["thermal"])
        self.assertFalse(t["thermOk"])
        self.assertFalse(t["servoOk"])
        self.assertIn("motorsOk", t)
        for k in ("state", "map", "cmdL", "cmdR", "people", "heading"):
            self.assertIn(k, t)
        await ws.close()

    async def test_real_sensor_hook(self):
        cookie, _ = await self.login()
        ws = WS({"host": "pi:8000", "cookie": cookie})
        await ws.open()
        server.SENSORS.update({"sonarF": 77})
        try:
            t = await ws.latest()
            self.assertEqual(t["sonarF"], 77)
        finally:
            server.SENSORS.clear()
        await ws.close()

    async def test_drive_estop_and_bad_messages(self):
        cookie, _ = await self.login()
        ws = WS({"host": "pi:8000", "cookie": cookie})
        await ws.open()
        for junk in ("not json", "[]", "42", json.dumps({"t": "drive", "l": "abc", "r": None}),
                     json.dumps({"t": "drive", "l": 1e999, "r": float("nan")}), "x" * 5000):
            await ws.send(junk)
        for _ in range(25):
            await ws.send(json.dumps({"t": "drive", "l": 255, "r": 255}))
            await asyncio.sleep(0.05)
        t = await ws.latest()
        self.assertGreater(t["cmdL"], 0)
        self.assertLessEqual(t["cmdL"], 255)
        await ws.send(json.dumps({"t": "estop", "on": True}))
        await asyncio.sleep(0.4)
        t = await ws.latest()
        self.assertEqual((t["state"], t["cmdL"], t["cmdR"]), ("ESTOP", 0, 0))
        await ws.send(json.dumps({"t": "estop", "on": False}))
        await ws.close()

    async def test_logout_kills_session_and_socket(self):
        cookie, _ = await self.login()
        ws = WS({"host": "pi:8000", "cookie": cookie})
        await ws.open()
        st, hd, _ = await http("POST", "/logout", {"cookie": cookie})
        self.assertEqual(st, 204)
        self.assertIn("Max-Age=0", hd["set-cookie"][0])
        self.assertEqual((await http("GET", "/api/me", {"cookie": cookie}))[0], 401)
        self.assertEqual((await http("GET", "/dash", {"cookie": cookie}))[0], 303)
        self.assertIsNone(await ws.latest(timeout=3))             # server closes the live socket
        await ws.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
