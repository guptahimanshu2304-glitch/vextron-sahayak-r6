"""Operator authentication for the SAHAYAK / SAHARA 2.0 server.

Why: the dashboard drives a 12 V robot over Wi-Fi. Without a login, anyone who joins the
access point (or reaches port 8000) can open the WebSocket and move the motors.

Design (stdlib only):
  * one operator account; password stored as PBKDF2-HMAC-SHA256 hash (never in the repo)
  * random server-side session ids, HttpOnly + SameSite=Strict cookie, absolute expiry,
    revoked on logout / restart
  * login throttling per client IP (5 failures / 5 min -> locked for 5 min)
  * constant-time comparisons, PBKDF2 always computed (no user-enumeration timing)
  * WebSocket and MJPEG streams require the same session cookie

Configuration (environment variables, see .env.example):
  SAHARA_USER             operator name                    (default: operator)
  SAHARA_PASSWORD_HASH    pbkdf2_sha256$iter$salt$hash     (make with make_password_hash.py)
  SAHARA_PASSWORD         plain password, only for quick tests (hashed in memory at start)
  SAHARA_SESSION_HOURS    session lifetime                 (default: 12)
  SAHARA_COOKIE_SECURE    1 only when served over HTTPS    (default: 0)
  SAHARA_AUTH=off         disable authentication (bench use only, prints a warning)
"""
import base64
import hashlib
import hmac
import os
import secrets
import threading
import time

ITERATIONS = 600_000
COOKIE_NAME = "sahara_sid"
MAX_FAILS = 5
FAIL_WINDOW_S = 300
LOCK_S = 300


# ---------------------------------------------------------------- password hashing
def _b64(b):
    return base64.b64encode(b).decode("ascii")


def hash_password(password, iterations=ITERATIONS, salt=None):
    salt = salt if salt is not None else secrets.token_bytes(16)
    dk = hashlib.pbkdf2_hmac("sha256", password.encode("utf-8"), salt, iterations)
    return f"pbkdf2_sha256${iterations}${_b64(salt)}${_b64(dk)}"


def verify_password(password, stored):
    try:
        scheme, it, salt_b64, hash_b64 = stored.split("$")
        if scheme != "pbkdf2_sha256":
            return False
        salt, want = base64.b64decode(salt_b64), base64.b64decode(hash_b64)
        got = hashlib.pbkdf2_hmac("sha256", password.encode("utf-8"), salt, int(it))
        return hmac.compare_digest(got, want)
    except Exception:  # noqa: BLE001  malformed hash -> never authenticate
        return False


# ---------------------------------------------------------------- auth service
class Auth:
    def __init__(self, user, password_hash, session_hours=12.0, cookie_secure=False):
        self.user = user
        self.password_hash = password_hash
        self.ttl = float(session_hours) * 3600.0
        self.cookie_secure = cookie_secure
        self._sessions = {}            # sid -> expiry (monotonic-independent wall clock)
        self._fails = {}               # ip -> [timestamps]
        self._locked = {}              # ip -> unlock time
        self._lock = threading.Lock()
        # a dummy hash so a wrong username costs the same time as a wrong password
        self._dummy = hash_password("dummy-password-for-timing")

    # -- login ---------------------------------------------------------------
    def retry_after(self, ip, now=None):
        now = time.time() if now is None else now
        with self._lock:
            until = self._locked.get(ip, 0.0)
            if until > now:
                return int(until - now) + 1
            self._locked.pop(ip, None)
            return 0

    def check_login(self, username, password, ip, now=None):
        """Return (ok, retry_after_seconds). Blocking (PBKDF2): call from a worker thread."""
        now = time.time() if now is None else now
        wait = self.retry_after(ip, now)
        if wait:
            return False, wait
        user_ok = hmac.compare_digest(username.encode(), self.user.encode())
        pw_ok = verify_password(password, self.password_hash if user_ok else self._dummy)
        ok = bool(user_ok and pw_ok)
        with self._lock:
            if ok:
                self._fails.pop(ip, None)
                return True, 0
            recent = [t for t in self._fails.get(ip, []) if now - t < FAIL_WINDOW_S] + [now]
            self._fails[ip] = recent
            if len(recent) >= MAX_FAILS:
                self._locked[ip] = now + LOCK_S
                self._fails.pop(ip, None)
                return False, LOCK_S
        return False, 0

    # -- sessions ------------------------------------------------------------
    def new_session(self, now=None):
        now = time.time() if now is None else now
        sid = secrets.token_urlsafe(32)
        with self._lock:
            self._sessions = {k: v for k, v in self._sessions.items() if v > now}
            self._sessions[sid] = now + self.ttl
        return sid

    def valid(self, sid, now=None):
        if not sid:
            return False
        now = time.time() if now is None else now
        with self._lock:
            exp = self._sessions.get(sid)
            if exp is None:
                return False
            if exp <= now:
                self._sessions.pop(sid, None)
                return False
            return True

    def destroy(self, sid):
        with self._lock:
            self._sessions.pop(sid, None)

    def cookie_header(self, sid):
        flags = f"Path=/; HttpOnly; SameSite=Strict; Max-Age={int(self.ttl)}"
        if self.cookie_secure:
            flags += "; Secure"
        return f"{COOKIE_NAME}={sid}; {flags}"

    def clear_cookie_header(self):
        flags = "Path=/; HttpOnly; SameSite=Strict; Max-Age=0"
        if self.cookie_secure:
            flags += "; Secure"
        return f"{COOKIE_NAME}=; {flags}"


def from_env(env=None):
    """Build Auth from environment, or return None only if SAHARA_AUTH=off. Exits if misconfigured."""
    env = os.environ if env is None else env
    if env.get("SAHARA_AUTH", "on").strip().lower() == "off":
        print("[auth] !!! AUTHENTICATION DISABLED (SAHARA_AUTH=off) - anyone on the network can drive the robot",
              flush=True)
        return None
    user = env.get("SAHARA_USER", "operator").strip() or "operator"
    pw_hash = env.get("SAHARA_PASSWORD_HASH", "").strip()
    if not pw_hash:
        plain = env.get("SAHARA_PASSWORD", "")
        if len(plain) < 8:
            raise SystemExit(
                "[auth] No credentials configured. Set SAHARA_PASSWORD_HASH (python3 make_password_hash.py) "
                "or, for a quick test, SAHARA_PASSWORD (min 8 chars). To run without login on the bench: SAHARA_AUTH=off")
        pw_hash = hash_password(plain)
    elif not pw_hash.startswith("pbkdf2_sha256$"):
        raise SystemExit("[auth] SAHARA_PASSWORD_HASH is not a pbkdf2_sha256 hash - create it with make_password_hash.py")
    hours = float(env.get("SAHARA_SESSION_HOURS", "12"))
    secure = env.get("SAHARA_COOKIE_SECURE", "0").strip().lower() in ("1", "true", "yes")
    print(f"[auth] enabled for user '{user}', session {hours:g} h, secure-cookie={secure}", flush=True)
    return Auth(user, pw_hash, hours, secure)
