#!/usr/bin/env python3
"""
Self Fly Drone — live view relay (SERIAL edition).

The drone streams raw grayscale frames over USB serial (UART0 @ 921600,
firmware v3 "serial frame protocol"). This relay converts them to MJPEG
so you can watch live video in any browser:

    http://localhost:8361

Wire format (drone -> laptop):
    [0xA5][0x5A][uint32 LE length][payload][uint16 LE checksum]
    checksum = (sum of payload bytes) & 0xFFFF

Usage:
    python3 tools/live_view.py [--port 8361] [--dev /dev/ttyACM0]
                               [--baud 921600] [--size qqvga|qvga|vga]

NOTE: this process OWNS the serial port. Stop it before re-flashing
(arduino-cli upload fails with "resource busy" while it runs).
"""
import argparse
import http.server
import io
import json
import socketserver
import struct
import threading
import time

import serial
from PIL import Image

MAGIC = b"\xa5\x5a"
HDR_LEN = 8  # magic(2) + len(4) + checksum(2)
JPEG_QUALITY = 60

SIZES = {"qqvga": (160, 120), "qvga": (320, 240), "vga": (640, 480)}

_stats = {
    "frames_ok": 0,
    "frames_bad": 0,
    "resyncs": 0,
    "fps": 0.0,
    "last_error": "",
    "connected": False,
    "w": 0,
    "h": 0,
}
_lock = threading.Lock()
_latest_jpeg = None


def log_error(msg):
    with _lock:
        _stats["last_error"] = str(msg)[:160]


def reader_thread(dev, baud, size_name):
    """Own the serial port: negotiate size, stream frames, keep latest JPEG."""
    global _latest_jpeg
    w, h = SIZES[size_name]
    expected = w * h

    backoff = 1.0
    while True:
        ser = None
        try:
            ser = serial.Serial(dev, baud, timeout=1)
            time.sleep(2.0)          # let firmware boot if it just reset
            ser.reset_input_buffer()

            # deterministic size
            ser.write(("SIZE %s\n" % size_name).encode())
            ser.flush()
            time.sleep(1.5)
            ser.read(4000)           # drain boot + OK lines

            ser.write(b"STREAM\n")
            ser.flush()
            time.sleep(0.5)
            ser.read(4000)

            with _lock:
                _stats["connected"] = True
                _stats["w"], _stats["h"] = w, h
            backoff = 1.0

            buf = bytearray()
            fps_window = []
            while True:
                chunk = ser.read(4096)
                if not chunk:
                    raise IOError("serial read timeout/EOF")
                buf += chunk

                # parse as many frames as possible
                while True:
                    idx = buf.find(MAGIC)
                    if idx < 0:
                        if len(buf) > 64:
                            del buf[:-32]
                        break
                    if idx > 0:
                        with _lock:
                            _stats["resyncs"] += 1
                        del buf[:idx]
                    if len(buf) < HDR_LEN:
                        break
                    length = struct.unpack("<I", buf[2:6])[0]
                    if length != expected:
                        # false magic inside payload — skip 2 bytes, resync
                        del buf[:2]
                        continue
                    if len(buf) < HDR_LEN + length:
                        break  # wait for more bytes
                    payload = bytes(buf[HDR_LEN:HDR_LEN + length])
                    csum = struct.unpack("<H", buf[6:8])[0]
                    ok = (sum(payload) & 0xFFFF) == csum
                    del buf[:HDR_LEN + length]

                    if ok:
                        img = Image.frombytes("L", (w, h), payload)
                        out = io.BytesIO()
                        img.save(out, "JPEG", quality=JPEG_QUALITY)
                        now = time.time()
                        fps_window.append(now)
                        fps_window[:] = [t for t in fps_window if now - t < 3.0]
                        with _lock:
                            _latest_jpeg = out.getvalue()
                            _stats["frames_ok"] += 1
                            _stats["fps"] = round(len(fps_window) / 3.0, 1)
                    else:
                        with _lock:
                            _stats["frames_bad"] += 1
        except Exception as e:  # noqa: BLE001
            log_error(e)
        finally:
            with _lock:
                _stats["connected"] = False
            if ser is not None:
                try:
                    ser.close()
                except Exception:  # noqa: BLE001
                    pass
        time.sleep(backoff)
        backoff = min(backoff * 2, 8.0)


INDEX_HTML = """<!DOCTYPE html><html><head><title>Self Fly Drone - live</title></head>
<body style="background:#111;color:#eee;font-family:monospace;text-align:center">
<h2>Self Fly Drone - live camera (serial relay)</h2>
<p>grayscale over USB serial</p>
<img src="/stream" style="max-width:90%;border:2px solid #444;image-rendering:pixelated">
<p id="s" style="color:#888"></p>
<script>setInterval(async()=>{try{const r=await fetch('/stats');const j=await r.json();
document.getElementById('s').textContent=
'ok:'+j.frames_ok+' bad:'+j.frames_bad+' fps:'+j.fps+' '+(j.connected?'CONNECTED':'RECONNECTING...')+(j.last_error?' err:'+j.last_error:'');
}catch(e){}},2000);</script>
</body></html>""".encode()


class Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):  # silence request logs
        pass

    def do_GET(self):
        if self.path == "/":
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", str(len(INDEX_HTML)))
            self.end_headers()
            self.wfile.write(INDEX_HTML)
        elif self.path == "/stats":
            with _lock:
                body = json.dumps(_stats).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type",
                             "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last = None
            try:
                while True:
                    with _lock:
                        cur = _latest_jpeg
                    if cur is not None and cur is not last:
                        last = cur
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\n"
                            b"Content-Length: %d\r\n\r\n" % len(cur))
                        self.wfile.write(cur)
                        self.wfile.write(b"\r\n")
                        self.wfile.flush()
                    time.sleep(0.03)
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send_error(404)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8361)
    ap.add_argument("--dev", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--size", default="qqvga", choices=sorted(SIZES))
    args = ap.parse_args()

    t = threading.Thread(target=reader_thread,
                         args=(args.dev, args.baud, args.size), daemon=True)
    t.start()

    class Server(socketserver.ThreadingTCPServer):
        allow_reuse_address = True
        daemon_threads = True

    with Server(("0.0.0.0", args.port), Handler) as httpd:
        print("live view relay on http://localhost:%d  (serial %s @ %d, %s)"
              % (args.port, args.dev, args.baud, args.size))
        httpd.serve_forever()


if __name__ == "__main__":
    main()