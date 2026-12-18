#!/usr/bin/env python3
"""
SAHAYAK stage 10 — Pi-side test for the framed serial link.

  python3 -m venv ~/venv && source ~/venv/bin/activate
  pip install pyserial
  python3 pi_link_test.py

Pi 5 runs Bookworm with PEP 668, so the venv is not optional.

Sends CMD_DRIVE at 20Hz as a keepalive and prints decoded telemetry.
Ctrl-C stops sending — the ESP32 must enter SAFE_STOP within 1 second.
That test is the whole point of this stage; do not skip it.
"""
import serial, struct, time, sys

PORT = "/dev/ttyUSB0"      # or /dev/ttyACM0
BAUD = 115200
M0, M1 = 0xA5, 0x5A

CMD_DRIVE, CMD_ESTOP, CMD_CLEAR, CMD_PING = 0x01, 0x02, 0x03, 0x04
TLM_FAST, TLM_SLOW, EVT, ACK, LOGMSG = 0x81, 0x82, 0x83, 0x84, 0x85


def crc16(data: bytes) -> int:
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


class Link:
    def __init__(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=0)
        self.seq = 0
        self.buf = bytearray()
        self.good = 0
        self.bad = 0

    def send(self, mtype, payload=b""):
        body = bytes([mtype, self.seq]) + payload
        self.seq = (self.seq + 1) & 0xFF
        frame = bytes([M0, M1, len(payload)]) + body
        frame += struct.pack("<H", crc16(body))
        self.ser.write(frame)

    def drive(self, throttle, steer):
        self.send(CMD_DRIVE, struct.pack("bbB", throttle, steer, 0))

    def poll(self):
        self.buf += self.ser.read(4096)
        out = []
        while True:
            i = self.buf.find(bytes([M0, M1]))
            if i < 0:
                del self.buf[:-1]
                break
            if len(self.buf) < i + 3:
                break
            ln = self.buf[i + 2]
            total = i + 3 + ln + 4
            if len(self.buf) < total:
                break
            body = bytes(self.buf[i + 3: i + 3 + ln + 2])
            got = struct.unpack("<H", bytes(self.buf[i + 3 + ln + 2: total]))[0]
            if got == crc16(body):
                out.append((body[0], body[1], body[2:]))
                self.good += 1
            else:
                self.bad += 1
            del self.buf[:total]
        return out


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else PORT
    link = Link(port)
    print(f"opened {port} @ {BAUD}")
    last_tx = last_stat = 0.0
    fast = 0

    try:
        while True:
            now = time.time()
            if now - last_tx >= 0.05:          # 20Hz keepalive
                last_tx = now
                link.drive(0, 0)

            for mtype, seq, pl in link.poll():
                if mtype == TLM_FAST and len(pl) >= 11:
                    fast += 1
                    f, l, r = pl[0], pl[1], pl[2]
                    hdg = struct.unpack("<h", pl[3:5])[0] / 10.0
                    flags = struct.unpack("<H", pl[9:11])[0]
                    if fast % 10 == 0:
                        st = ("SAFE_STOP" if flags & 1 else
                              "DEGRADED" if flags & 2 else "ACTIVE")
                        if flags & 4:
                            st += "+ESTOP"
                        print(f"  sonar {f:3d}/{l:3d}/{r:3d}  hdg {hdg:6.1f}  {st}")
                elif mtype == LOGMSG:
                    print("  [esp]", pl.decode(errors="replace"))
                elif mtype == ACK:
                    print(f"  ACK for seq {pl[0]}")

            if now - last_stat >= 10:
                last_stat = now
                total = link.good + link.bad
                pct = 100.0 * link.bad / total if total else 0
                print(f"-- frames ok={link.good} bad={link.bad} ({pct:.2f}% bad)")
                if link.bad:
                    print("   ANY bad CRC means a stray print or a bad cable.")

            time.sleep(0.005)
    except KeyboardInterrupt:
        print("\nstopped sending. ESP32 should hit SAFE_STOP within 1s.")
        print("watch its LED change to a fast blink. that is the pass.")


if __name__ == "__main__":
    main()
