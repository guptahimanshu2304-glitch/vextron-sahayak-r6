# pi_server

Raspberry Pi 5 server + dashboard for SAHAYAK / SAHARA 2.0 (FastAPI, WebSocket teleop, MJPEG video, YOLOv8n NCNN).

| File | Purpose |
|---|---|
| `server.py` | motors (2x BTS7960 on Pi GPIO), cameras + YOLO, dead-reckoned map, return-home, login-protected routes |
| `auth.py` | operator authentication (stdlib only) |
| `dash.html` | operator dashboard (needs a login) |
| `login.html` | sign-in page |
| `index.html` | public landing page (unchanged from the original) |
| `make_password_hash.py` | creates the password hash for `.env` |
| `.env.example`, `run.sh`, `sahayak.service`, `requirements.txt` | configuration and start-up |
| `tests/` | 16 offline tests (login, lockout, WebSocket auth, drive/e-stop, "no simulated values") |

## What changed from the original files

**Real sensor data only:** the dashboard shows readings from the actual hardware (sonar, MPU6050, BMP280,
MQ-5/6/7/135 gas, AMG8833 thermal). Earlier simulated models, placeholder values and `SIM` tags were removed.

**Behaviour:** sensor chips and the thermal card appear when data arrives (see the `SENSORS` hook near the top of
`server.py`). Status pills show `MOTORS`, thermal and pan-tilt state. The class `EspLink` is now `Drive`.

**Still an estimate, not a measurement:** heading / position / map are dead reckoning from the *commanded* wheel
speeds (no gyro or encoder). The dashboard labels it `HDG (EST)` / `MAP - ESTIMATED`. RETURN HOME and the 6 s
"link quiet -> retrace" behaviour use this estimate, so they drift. Calibrate `MAX_SPEED_MPS` and `TURN_RATE_DPS`
in `server.py`.

## Set up the login (once, on the Pi)

```bash
cd ~/pi_server
python3 make_password_hash.py        # prints SAHARA_PASSWORD_HASH='pbkdf2_sha256$...'
cp .env.example .env && chmod 600 .env
nano .env                            # paste the hash line, set SAHARA_USER if you want another name
./run.sh                             # or install sahayak.service (it reads .env)
```

The server **refuses to start without credentials** (fail closed). For bench testing only: `SAHARA_AUTH=off`.
Never commit `.env` (it is in `.gitignore`).

## Security notes

* PBKDF2-HMAC-SHA256 (600 000 iterations), constant-time checks, no user-enumeration timing.
* Random server-side session ids in an HttpOnly + SameSite=Strict cookie; revoked on sign-out; **sessions live in
  memory, so a server restart signs everyone out**.
* 5 failed logins per IP in 5 minutes locks that IP for 5 minutes.
* `/dash`, `/stream/*` and `/ws` need the cookie; the WebSocket also checks `Origin` (blocks cross-site hijacking),
  and an expired/signed-out session is dropped mid-stream.
* The access point serves plain **HTTP**: use a WPA2 passphrase on `SAHAYAK-CONTROL`, because the login password
  travels over the Wi-Fi link. Set `SAHARA_COOKIE_SECURE=1` only if you put HTTPS in front.
* One shared operator account; no roles, no password reset (re-run `make_password_hash.py`).

## Known limits

* Keep a hand on E-STOP when driving near people; it is a teleoperated robot.
* The 6 s auto-return and 0.6 s keyboard timeout are unchanged from the original (`index.html` advertises
  "500 ms failsafe"; the code says 0.6 s).
* Motor GPIOs are as in your original (12/13 left, 18/19 right, enable 16).

## Tests

```bash
python3 -m unittest discover -s tests -v                       # on the Pi (real fastapi installed)
PYTHONPATH=tests/shim python3 -m unittest discover -s tests    # on a laptop without fastapi (tiny stand-in)
```
