"""HTTP adapter over the viewer snapshot; never commands a robot."""

import json
import time
from http.server import BaseHTTPRequestHandler
from urllib.parse import parse_qs, urlsplit

from .viewer_page import ALL_HTML, HTML

STREAM_MIN_INTERVAL_SEC = 1.0 / 30.0


def make_handler(viewer):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            parts = urlsplit(self.path)
            path = parts.path
            rotate_ccw = parse_qs(parts.query).get("rotate", [""])[0] == "ccw"
            if path == "/":
                content, mime = HTML.encode(), "text/html; charset=utf-8"
            elif path == "/all":
                content, mime = ALL_HTML.encode(), "text/html; charset=utf-8"
            elif path == "/status":
                content, mime = json.dumps(viewer.state()).encode(), "application/json"
            elif path == "/rgb/left.jpg":
                content = viewer.latest_left_rgb_jpeg(rotate_ccw=rotate_ccw)
                if content is None:
                    self.send_error(503, "Waiting for left wrist RGB image")
                    return
                mime = "image/jpeg"
            elif path == "/rgb/left/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                last_seq = 0
                last_sent = 0.0
                try:
                    while not viewer.stopping:
                        seq, jpeg = viewer.next_left_rgb_jpeg(
                            last_seq, rotate_ccw=rotate_ccw, timeout=1.0
                        )
                        if jpeg is None:
                            continue
                        last_seq = seq
                        now = time.monotonic()
                        wait = STREAM_MIN_INTERVAL_SEC - (now - last_sent)
                        if wait > 0:
                            time.sleep(wait)
                        last_sent = time.monotonic()
                        header = (
                            b"--frame\r\n"
                            b"Content-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                        )
                        self.wfile.write(header)
                        self.wfile.write(jpeg)
                        self.wfile.write(b"\r\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                    return
                return
            elif path == "/depth/left_rim.jpg":
                with viewer.lock:
                    content = viewer.rim["jpeg"]
                if content is None:
                    self.send_error(503, "Waiting for rim image")
                    return
                mime = "image/jpeg"
            elif path == "/depth/left_init.jpg":
                with viewer.lock:
                    content = viewer.init["jpeg"]
                if content is None:
                    self.send_error(503, "Waiting for initial-pose cup image")
                    return
                mime = "image/jpeg"
            elif path == "/depth/right_grasp.jpg":
                with viewer.lock:
                    content = viewer.grasp["jpeg"]
                if content is None:
                    self.send_error(503, "Waiting for a cell plan")
                    return
                mime = "image/jpeg"
            elif path == "/depth/left_candidate.jpg":
                with viewer.lock:
                    content = viewer.candidate["jpeg"]
                if content is None:
                    self.send_error(503, "Waiting for candidate image")
                    return
                mime = "image/jpeg"
            elif path == "/depth/left_filtered.jpg":
                with viewer.lock:
                    content = viewer.filtered["jpeg"]
                if content is None:
                    self.send_error(503, "Waiting for numeric depth")
                    return
                mime = "image/jpeg"
            elif path in ("/depth/head.jpg", "/depth/left.jpg", "/depth/right.jpg"):
                camera = path.split("/")[-1].removesuffix(".jpg")
                with viewer.lock:
                    content = viewer.depth[camera]["jpeg"]
                if content is None:
                    self.send_error(503, "Waiting for depth image")
                    return
                mime = "image/jpeg"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                self.wfile.write(content)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):
            if self.path != "/filter":
                self.send_error(404)
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 1024:
                    raise ValueError("Invalid request size")
                body = json.loads(self.rfile.read(length))
                viewer.set_filter(float(body["min_m"]), float(body["max_m"]))
                status, data = 200, {"ok": True}
            except (ValueError, TypeError, KeyError) as error:
                status, data = 400, {"error": str(error)}
            content = json.dumps(data, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(content)))
            self.end_headers()
            self.wfile.write(content)

        def log_message(self, *_args):
            pass

    return Handler
