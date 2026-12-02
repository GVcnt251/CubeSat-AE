"""Serve the EVOLEO manual demo and bridge its local commands to CubeSat UDP."""

import argparse
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import re
import socket
from threading import Event, Lock, Thread
import time

import gs_protocol as protocol


PAGE_DIR = Path(__file__).with_name("evoleo_demo")
INPUT_TIMEOUT = 0.28
COMMAND_INTERVAL = 0.10
TELEMETRY_TIMEOUT = 0.60
ARM_TIMEOUT = 0.32
STOP_INTERVAL = 0.085
TOKEN_PATTERN = re.compile(r"[a-f0-9]{32}")


@dataclass
class ManualInput:
    token: str
    axis: int
    mode: int
    value: float
    expires: float
    arm_seq: int | None = None
    arm_sent: float = 0.0
    armed: bool = False
    last_ack: float = 0.0
    next_command: float = 0.0


def finite_value(value):
    return value if math.isfinite(value) else None


class CubeLink:
    def __init__(self, host, port):
        self.host = host
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.connect((host, port))
        self.sock.setblocking(False)
        self.parser = protocol.Parser()
        self.seq = 0
        self.state = None
        self.diag = None
        self.state_at = self.diag_at = 0.0
        self.session = None
        self.cancelled = {}
        self.reason = ""
        self.stop_until = self.next_stop = self.next_ping = 0.0
        self.lock = Lock()
        self.closed = Event()
        self.thread = Thread(target=self._run, daemon=True)
        self.thread.start()

    def _send(self, packet, *args):
        self.seq = (self.seq + 1) & 255
        self.sock.send(packet(self.seq, *args))
        return self.seq

    def _online(self, now):
        return self.state is not None and self.diag is not None and (
            now - min(self.state_at, self.diag_at) < TELEMETRY_TIMEOUT
        )

    def _healthy(self, now):
        return self._online(now) and self.state[:2] == (0, 7) and all(
            wheel.flags == 3 and wheel.mode != 1 for wheel in self.diag.wheels
        )

    def _ready(self, now):
        return (
            self.session is None and now >= self.stop_until and self._healthy(now)
            and self.state[2][0].mode == 1
            and all(abs(axis.rate) < 1.4 for axis in self.state[2])
            and all(wheel.mode == 0 and not wheel.fault and abs(wheel.rpm) < 1.5
                    for wheel in self.diag.wheels)
        )

    def status(self):
        with self.lock:
            now = time.monotonic()
            online = self._online(now)
            axes = self.state[2] if online else ()
            wheels = [
                {key: finite_value(value) if isinstance(value, float) else value
                 for key, value in vars(wheel).items()}
                for wheel in (self.diag.wheels if online else ())
            ]
            return {
                "host": self.host, "port": self.port, "online": online,
                "ready": self._ready(now), "reason": self.reason,
                "mode": protocol.MODES.get(axes[0].mode, "—") if axes else "—",
                "imu": self.state[0] if online else None,
                "can": self.state[1] if online else None,
                "battery": finite_value(axes[0].vbat) if axes else None,
                "attitude": [finite_value(axis.heading) for axis in axes],
                "rates": [finite_value(axis.rate) for axis in axes],
                "limits": [self.diag.max_rpm, self.diag.max_torque] if online else None,
                "wheels": wheels,
                "held": (dict(token=self.session.token, axis=self.session.axis,
                              armed=self.session.armed) if self.session else None),
            }

    def _validate_reference(self, mode, value):
        if type(value) not in (int, float) or not math.isfinite(value) or value == 0:
            raise ValueError("Escolhe um valor diferente de zero.")
        limit = (self.diag.max_rpm, self.diag.max_torque)[mode]
        if abs(value) > limit:
            raise ValueError("O valor excede o limite anunciado pelo CubeSat.")

    def start(self, token, axis, mode, value):
        if type(axis) is not int or axis not in range(3) or type(mode) is not int or mode not in (0, 1):
            raise ValueError("Seleciona uma roda e um modo válidos.")
        with self.lock:
            now = time.monotonic()
            self.cancelled = {key: until for key, until in self.cancelled.items() if until > now}
            if token in self.cancelled or not self._ready(now):
                raise RuntimeError("O CubeSat ainda não está pronto para o comando manual.")
            self._validate_reference(mode, value)
            self.reason = ""
            self.session = ManualInput(token, axis, mode, value, now + INPUT_TIMEOUT)

    def renew(self, token, value):
        with self.lock:
            now = time.monotonic()
            if self.session is None or self.session.token != token or self.session.expires <= now:
                raise RuntimeError("O comando manual terminou.")
            self._validate_reference(self.session.mode, value)
            self.session.value = value
            self.session.expires = now + INPUT_TIMEOUT

    def stop(self, token, emergency=False):
        with self.lock:
            now = time.monotonic()
            self.cancelled = {key: until for key, until in self.cancelled.items() if until > now}
            self.cancelled[token] = now + 5.0
            if emergency or (self.session and self.session.token == token):
                self._stop(now)

    def _stop(self, now, reason=""):
        if self.session:
            self.cancelled[self.session.token] = now + 5.0
        self.session = None
        self.reason = reason
        self.stop_until = now + 0.55
        self.next_stop = now

    def _receive(self, now):
        for _ in range(96):
            try:
                data = self.sock.recv(65535)
            except BlockingIOError:
                break
            for kind, _, payload in self.parser.feed(data):
                if kind == 0x08 and len(payload) == 159 and payload[0] == 1:
                    axes = tuple(protocol.decode_state(payload[i:i+52]) for i in (3, 55, 107))
                    self.state = (payload[1], payload[2], axes)
                    self.state_at = now
                elif kind == protocol.TM_WHEEL_DIAGNOSTICS:
                    self.diag = protocol.decode_wheel_diagnostics(payload)
                    self.diag_at = now
                elif kind == protocol.TM_ACK and len(payload) == 3:
                    command, seq, result = payload
                    session = self.session
                    if command != protocol.TC_WHEEL_MANUAL or session is None:
                        continue
                    if not session.armed and seq != session.arm_seq:
                        continue
                    if result:
                        self._stop(now, "O CubeSat recusou o comando manual. Aguarda que as rodas parem.")
                    else:
                        session.armed = True
                        session.last_ack = now

    def _cycle(self, now):
        self._receive(now)
        session = self.session
        if session and (now >= session.expires or not self._healthy(now)):
            self._stop(now, "Comando terminado. Aguarda que a roda pare.")
            session = None
        if now < self.stop_until:
            if now >= self.next_stop:
                self._send(protocol.tc_mode, 1)
                self.next_stop = now + STOP_INTERVAL
        elif session is None and now >= self.next_ping:
            if self._online(now):
                self._send(protocol.tc_ping)
            else:
                self._send(protocol.tc_stream, 20, 0, 0)
            self.next_ping = now + 0.45
        elif session:
            if session.arm_seq is None:
                session.arm_seq = self._send(protocol.tc_manual_wheel_arm, session.axis, session.mode)
                session.arm_sent = now
            elif now - (session.last_ack if session.armed else session.arm_sent) > ARM_TIMEOUT:
                self._stop(now, "O CubeSat deixou de confirmar o comando.")
            elif session.armed and now >= session.next_command:
                self._send(protocol.tc_manual_wheel_update, session.axis, session.mode, session.value)
                session.next_command = now + COMMAND_INTERVAL

    def _run(self):
        while not self.closed.is_set():
            with self.lock:
                now = time.monotonic()
                try:
                    self._cycle(now)
                except (OSError, ValueError):
                    if self.session:
                        self._stop(now, "A comunicação com o CubeSat foi interrompida.")
            self.closed.wait(0.012)

    def close(self):
        with self.lock:
            self.closed.set()
            if self.session:
                try:
                    self._send(protocol.tc_mode, 1)
                except OSError:
                    pass
        self.thread.join()
        self.sock.close()


class DemoHandler(BaseHTTPRequestHandler):
    def log_message(self, _format, *_args):
        return

    def _allowed(self, mutating=False):
        host = self.headers.get("Host", "")
        valid = host == self.server.local_host
        if mutating:
            valid = valid and self.headers.get("Origin") == f"http://{host}"
        if not valid:
            self.send_error(403)
        return valid

    def _respond(self, data, content_type, status=200):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(data)

    def _json(self, data, status=200):
        self._respond(json.dumps(data, allow_nan=False).encode(), "application/json", status)

    def do_GET(self):
        if not self._allowed():
            return
        if self.path == "/api/status":
            self._json(self.server.cube.status())
        elif self.path == "/":
            self._respond((PAGE_DIR / "index.html").read_bytes(), "text/html; charset=utf-8")
        elif self.path == "/manual.js":
            self._respond((PAGE_DIR / "manual.js").read_bytes(), "text/javascript; charset=utf-8")
        else:
            self.send_error(404)

    def do_POST(self):
        if not self._allowed(mutating=True):
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if self.headers.get_content_type() != "application/json" or not 1 <= size <= 512:
                raise ValueError("Pedido inválido.")
            body = json.loads(self.rfile.read(size))
            token = body.get("token") if isinstance(body, dict) else None
            if not isinstance(token, str) or not TOKEN_PATTERN.fullmatch(token):
                raise ValueError("Sessão inválida.")
            cube = self.server.cube
            if self.path == "/api/start":
                cube.start(token, body.get("axis"), body.get("mode"), body.get("value"))
            elif self.path == "/api/renew":
                cube.renew(token, body.get("value"))
            elif self.path == "/api/stop":
                cube.stop(token, body.get("emergency") is True)
            else:
                self.send_error(404)
                return
        except RuntimeError as exc:
            self._json({"error": str(exc)}, 409)
            return
        except (ValueError, OverflowError) as exc:
            self._json({"error": str(exc)}, 400)
            return
        self._json({"ok": True})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True, help="Endereço do CubeSat no hotspot")
    parser.add_argument("--port", type=int, default=5000, help="Porta UDP do CubeSat")
    parser.add_argument("--http-port", type=int, default=8765, help="Porta local do site")
    args = parser.parse_args()
    cube = CubeLink(args.host, args.port)
    try:
        with ThreadingHTTPServer(("127.0.0.1", args.http_port), DemoHandler) as server:
            server.cube = cube
            server.local_host = f"127.0.0.1:{server.server_port}"
            print(f"http://{server.local_host}/ -> UDP {args.host}:{args.port}", flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        cube.close()


if __name__ == "__main__":
    main()
