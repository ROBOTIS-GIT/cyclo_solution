#!/usr/bin/env python3
"""Serve the control panel from the same origin as its API."""

import argparse
import hmac
import http.client
import ipaddress
import json
import os
import re
import signal
import ssl
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from control import (
    CAMERA_PATHS, CAMERA_STREAMS, Conflict, CycloManager, LiveControl, MockControl, read_camera,
)

STATIC = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
    "/robotis-logo-black.png": ("robotis-logo-black.png", "image/png"),
    "/robotis-logo-white.png": ("robotis-logo-white.png", "image/png"),
}
COMMANDS = {
    "bringup_up", "bringup_down", "refresh_bringup", "demo_up", "demo_down", "cleanup_demo",
    "action", "cancel", "stop_after_cycle", "cells_down", "cells_up", "set_cells",
    "operator_stop", "reset_stop", "configure_scheduler", "set_desk",
}
LOCAL_HOST = re.compile(r"(?:127\.0\.0\.1|localhost)(?::[0-9]{1,5})?", re.IGNORECASE)


class Handler(BaseHTTPRequestHandler):
    def setup(self):
        self.request.settimeout(3)
        super().setup()

    def send_content(self, status, content, mime):
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; img-src 'self' blob:; frame-ancestors 'none'; "
            "base-uri 'none'; form-action 'none'",
        )
        self.end_headers()
        self.wfile.write(content)

    def send_json(self, status, data):
        self.send_content(status, json.dumps(data).encode(), "application/json; charset=utf-8")

    def authorized(self):
        token = self.server.token
        if token is None or hmac.compare_digest(
            self.headers.get("Authorization", "").encode(), b"Bearer " + token,
        ):
            return True
        self.send_json(401, {"error": "운영 토큰을 입력하세요."})
        return False

    def tunnel_request(self):
        if not self.server.ssh_only:
            return True
        hosts = self.headers.get_all("Host", [])
        origins = self.headers.get_all("Origin", [])
        if len(hosts) == 1 and LOCAL_HOST.fullmatch(hosts[0]):
            if not origins or origins == [f"{self.server.scheme}://{hosts[0].lower()}"]:
                return True
        self.send_json(403, {"error": "SSH 터널 모드에서는 로컬 주소로 접속하세요."})
        return False

    def do_GET(self):
        if not self.tunnel_request():
            return
        parts = urlsplit(self.path)
        path = parts.path
        query = parse_qs(parts.query)
        if path in STATIC:
            name, mime = STATIC[path]
            self.send_content(200, Path(__file__).with_name(name).read_bytes(), mime)
        elif path == "/api/status":
            if not self.authorized():
                return
            with self.server.lock:
                content = json.dumps(self.server.control.status()).encode()
            self.send_content(200, content, "application/json; charset=utf-8")
        elif path in {"/api/logs/events", "/api/logs/demo", "/api/logs/bringup"}:
            if self.authorized():
                self.logs(path.rsplit("/", 1)[1])
        elif path in {f"/api/camera/{side}" for side in CAMERA_PATHS}:
            if self.authorized():
                self.camera(path.rsplit("/", 1)[1])
        elif path in {f"/api/camera/{side}/stream" for side in CAMERA_STREAMS}:
            if self.authorized():
                hide_guide = query.get("guide", ["1"])[0] == "0"
                self.camera_stream(path.split("/")[3], hide_guide=hide_guide)
        else:
            self.send_json(404, {"error": "경로가 없습니다."})

    def logs(self, source):
        control = self.server.control
        try:
            if source == "bringup" and control.live:
                content = control.manager.read_logs()
            else:
                with self.server.lock:
                    content = control.output.read(source)
        except (OSError, http.client.HTTPException, ValueError, KeyError, TypeError) as error:
            self.send_json(503, {"error": f"로그를 가져올 수 없습니다 · {error}"})
        else:
            self.send_json(200, {"text": content})

    def camera(self, side):
        with self.server.lock:
            live = self.server.control.live and self.server.control.demo_state == "running"
        if not live:
            self.send_json(503, {"error": "실기 Full Demo가 실행되면 영상이 표시됩니다."})
            return
        try:
            content = read_camera(side)
        except (OSError, http.client.HTTPException, ValueError, KeyError, TypeError):
            self.send_json(503, {"error": "최신 영상 수신 대기"})
        else:
            self.send_content(200, content, "image/jpeg")

    def camera_stream(self, side, hide_guide=False):
        with self.server.lock:
            live = self.server.control.live and self.server.control.demo_state == "running"
        if not live:
            self.send_json(503, {"error": "실기 Full Demo가 실행되면 영상이 표시됩니다."})
            return
        port, stream_path = CAMERA_STREAMS[side]
        if hide_guide and side == "right":
            stream_path += "&guide=0" if "?" in stream_path else "?guide=0"
        connection = http.client.HTTPConnection("127.0.0.1", port, timeout=2)
        try:
            connection.request("GET", stream_path)
            response = connection.getresponse()
            content_type = response.getheader("Content-Type", "")
            if response.status != 200 or "multipart/x-mixed-replace" not in content_type:
                self.send_json(503, {"error": "실시간 스트림 수신 대기"})
                return
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Connection", "close")
            self.end_headers()
            self.request.settimeout(5)
            last_check = time.monotonic()
            while not self.server.stopping.is_set():
                now = time.monotonic()
                if now - last_check >= 0.5:
                    last_check = now
                    with self.server.lock:
                        if not (self.server.control.live and self.server.control.demo_state == "running"):
                            break
                try:
                    chunk = response.read1(16384)
                except TimeoutError:
                    continue
                if not chunk:
                    break
                self.wfile.write(chunk)
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError, http.client.HTTPException):
            return
        finally:
            connection.close()

    def do_POST(self):
        if not self.tunnel_request():
            return
        if self.path != "/api/command":
            self.send_json(404, {"error": "경로가 없습니다."})
            return
        if not self.authorized():
            return
        if self.headers.get_content_type() != "application/json":
            self.send_json(415, {"error": "JSON 요청이 필요합니다."})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 4096:
                raise ValueError
            data = json.loads(self.rfile.read(length))
            if not isinstance(data, dict):
                raise ValueError
            command, action, cells = data.get("command"), data.get("action"), data.get("cells")
            if not isinstance(command, str) or command not in COMMANDS:
                raise ValueError
            if command == "action" and not isinstance(action, str):
                raise ValueError
            if command == "set_cells" and (isinstance(cells, bool) or not isinstance(cells, int)):
                raise ValueError
        except (ValueError, TimeoutError):
            self.send_json(400, {"error": "잘못된 제어 요청입니다."})
            return
        try:
            with self.server.lock:
                if self.server.stopping.is_set():
                    raise Conflict("제어 서버가 종료 중입니다.")
                self.server.control.dispatch(command, action, cells, payload=data)
        except Conflict as error:
            self.send_json(409, {"error": str(error)})
        except Exception:
            import traceback

            traceback.print_exc()
            self.send_json(500, {"error": "서버 오류입니다. 실행 로그를 확인하세요."})
        else:
            self.send_json(202, {"accepted": True})

    def log_request(self, code="-", size="-"):
        if code != 200 and not (code == 503 and self.path.startswith("/api/camera/")):
            super().log_request(code, size)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="connect to real ROS 2 and Cyclo Manager")
    parser.add_argument(
        "--ssh-only", action="store_true", help="loopback-only live mode for an SSH tunnel, without a web token",
    )
    parser.add_argument("--host", type=ipaddress.IPv4Address, default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--manager-port", type=int, default=8081)
    parser.add_argument("--robot-container", default="ai_worker")
    parser.add_argument("--tls-cert")
    parser.add_argument("--tls-key")
    args = parser.parse_args()
    token = os.environ.get("DEMO_WEB_TOKEN", "")
    if args.ssh_only and (not args.live or args.host != ipaddress.IPv4Address("127.0.0.1")):
        parser.error("--ssh-only requires --live and --host 127.0.0.1")
    requires_token = args.live and not args.ssh_only
    if requires_token and (len(token) < 24 or not token.isascii() or any(c.isspace() for c in token)):
        parser.error("live mode requires DEMO_WEB_TOKEN (at least 24 ASCII characters, no whitespace)")
    if bool(args.tls_cert) != bool(args.tls_key):
        parser.error("provide both --tls-cert and --tls-key")
    if args.live and not args.host.is_loopback and not args.tls_cert:
        parser.error("live mode on a network address requires HTTPS (--tls-cert and --tls-key)")
    if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_.-]*", args.robot_container):
        parser.error("invalid robot container name")

    context = None
    if args.tls_cert:
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.load_cert_chain(args.tls_cert, args.tls_key)

    class Server(ThreadingHTTPServer):
        daemon_threads = True

        def get_request(self):
            client, address = super().get_request()
            if context is not None:
                # Defer the handshake to the request thread, with a read timeout.
                client = context.wrap_socket(client, server_side=True, do_handshake_on_connect=False)
            return client, address

    with Server((str(args.host), args.port), Handler) as server:
        server.lock = threading.Lock()
        server.token = token.encode() if requires_token else None
        server.ssh_only = args.ssh_only
        server.scheme = "https" if context else "http"
        server.stopping = threading.Event()
        server.control = (
            LiveControl(CycloManager(args.manager_port, args.robot_container))
            if args.live else MockControl()
        )
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(signum, lambda *_: server.stopping.set())
        thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.1})
        thread.start()
        print(
            f"{'LIVE' if args.live else 'MOCK'} {server.scheme}://{args.host}:{server.server_port}",
            flush=True,
        )
        try:
            while not server.stopping.wait(0.005):
                with server.lock:
                    server.control.tick()
                    server.control.log_changes()
        finally:
            server.stopping.set()
            server.shutdown()
            thread.join()
            with server.lock:
                server.control.close()


if __name__ == "__main__":
    main()
