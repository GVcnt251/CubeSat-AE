"""Ensaio de uma roda e exportação das capturas de bancada do ESP32."""

import argparse
import csv
import math
import socket
import struct
import time
from pathlib import Path

import gs_protocol as protocol


AXES = "XYZ"
TRACE_READY = 3
MISSING_TIME = 0xFFFFFFFF
COMMAND_PERIOD_S = 0.1
COMMAND_TIMEOUT_S = 0.22
SAMPLE_COLUMNS = (
    "elapsed_us", "keepalive_count", "last_keepalive_elapsed_us", "keepalive_gap_us",
    "mode", "track", "imu_status", "feedback_mask", "enable_mask",
    "q_w", "q_x", "q_y", "q_z",
    *(f"{signal}_{axis.lower()}_{unit}" for signal, unit in (
        ("body_rate", "rad_s"),
        ("wheel", "rpm"),
        ("measured_torque", "nm"),
        ("requested", "rpm"),
        ("feedforward", "nm"),
        ("torque_limit", "nm"),
        ("feedback_age", "us"),
    ) for axis in AXES),
)
SPEED_COLUMNS = tuple(name for name in SAMPLE_COLUMNS if name.endswith(("_rad_s", "_rpm")))


class BenchError(Exception):
    pass


class BenchConnection:
    def __init__(self, sock):
        self.socket = sock
        self.seq = 0
        self.parser = protocol.Parser()

    def request(self, make_frame, *args, response=None, prefix=b"", attempts=1):
        for _ in range(attempts):
            self.seq = (self.seq + 1) & 0xFF
            frame = make_frame(self.seq, *args)
            self.socket.send(frame)
            deadline = time.monotonic() + COMMAND_TIMEOUT_S
            remaining = deadline - time.monotonic()
            while remaining > 0:
                self.socket.settimeout(remaining)
                try:
                    data = self.socket.recv(2048)
                except socket.timeout:
                    break
                for kind, _, payload in self.parser.feed(data):
                    if response is not None and kind == response and payload.startswith(prefix):
                        return payload
                    if kind == protocol.TM_ACK and payload[:2] == bytes((frame[3], self.seq)):
                        if len(payload) != 3:
                            raise BenchError("Confirmação inválida do ESP32")
                        if payload[2]:
                            raise BenchError(f"ESP32 recusou o comando 0x{frame[3]:02x} (ACK {payload[2]})")
                        if response is None:
                            return None
                remaining = deadline - time.monotonic()

        raise BenchError(f"Sem resposta do ESP32 ao comando 0x{frame[3]:02x}")

    def info(self):
        payload = self.request(protocol.tc_bench_trace_info,
                               response=protocol.TM_BENCH_TRACE_INFO, attempts=4)
        return protocol.decode_bench_trace_info(payload)

    def sample(self, capture_id, stream, index):
        key = (capture_id, stream, index)
        payload = self.request(protocol.tc_bench_trace_sample, *key,
                               response=protocol.TM_BENCH_TRACE_SAMPLE,
                               prefix=protocol.BENCH_TRACE_INDEX_FMT.pack(*key), attempts=4)
        return protocol.BENCH_TRACE_SAMPLE_FMT.unpack(payload)[3:]


def wait_ready(link, capture_id=None):
    deadline = time.monotonic() + 2.0
    while True:
        info = link.info()
        if info.state == 0:
            raise BenchError("O ESP32 ainda não tem uma captura")
        if capture_id is not None and info.capture_id != capture_id:
            raise BenchError("A captura foi substituída por outro ensaio")
        if info.state == TRACE_READY:
            return info
        if time.monotonic() >= deadline:
            raise BenchError("A captura ainda está em curso")
        time.sleep(0.05)


def export_capture(link, info, path):
    kind = {1: "track", 2: "manual"}[info.kind]
    axis = AXES[info.axis] if info.axis < len(AXES) else ""
    rows = []
    for stream, name, count in ((1, "overview", info.slow_count), (0, "stop", info.fast_count)):
        previous = -1
        for index in range(count):
            sample = list(link.sample(info.capture_id, stream, index))
            elapsed_us = sample[0]
            if elapsed_us < previous:
                raise BenchError("A captura chegou fora de ordem")
            previous = elapsed_us
            if sample[2] == MISSING_TIME:
                sample[2] = ""
            sample[-3:] = ["" if age == MISSING_TIME else age for age in sample[-3:]]
            fields = dict(zip(SAMPLE_COLUMNS, sample))
            rev_s = [fields[name] / (60.0 if name.endswith("_rpm") else math.tau)
                     for name in SPEED_COLUMNS]
            rows.append((info.capture_id, kind, axis, name, info.reason, info.stop_us,
                         elapsed_us - info.stop_us, info.max_keepalive_gap_us, *sample, *rev_s))

    with path.open("x", encoding="utf-8", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(("capture_id", "kind", "selected_axis", "stream", "stop_reason",
                         "stop_elapsed_us", "relative_to_stop_us", "max_keepalive_gap_us",
                         *SAMPLE_COLUMNS, *(name.removesuffix("_rad_s").removesuffix("_rpm") + "_rev_s"
                                            for name in SPEED_COLUMNS)))
        writer.writerows(rows)

    print(f"{path} | {len(rows)} amostras | paragem {info.reason}")
    if info.kind == 1:
        print(f"Renovações TRACK aceites {info.keepalive_count}, "
              f"maior intervalo {info.max_keepalive_gap_us / 1000:.1f} ms")


def drive_ramp(link, axis, rpm, ramp_seconds):
    hold_seconds = 0.3
    duration = 2 * ramp_seconds + hold_seconds
    start = time.monotonic()
    while True:
        sent_at = time.monotonic()
        elapsed = sent_at - start
        scale = max(0.0, min(1.0, elapsed / ramp_seconds, (duration - elapsed) / ramp_seconds))
        link.request(protocol.tc_manual_wheel_update, axis, 0, rpm * scale)
        if elapsed >= duration:
            return
        time.sleep(max(0.0, COMMAND_PERIOD_S - (time.monotonic() - sent_at)))


def run_ramp(link, axis, rpm, ramp_seconds, path):
    before = link.info()
    if before.state in (1, 2):
        raise BenchError("Já existe um ensaio em curso")

    link.request(protocol.tc_manual_wheel_arm, axis, 0)
    error = None
    try:
        drive_ramp(link, axis, rpm, ramp_seconds)
    except (OSError, BenchError, KeyboardInterrupt) as exc:
        error = exc
    finally:
        try:
            link.request(protocol.tc_mode, 1)
        except (OSError, BenchError) as exc:
            if error is None:
                error = exc

    info = wait_ready(link, (before.capture_id + 1) & 0xFFFFFFFF)
    export_capture(link, info, path)
    if error is not None:
        raise BenchError(f"Ensaio interrompido ({info.reason})") from error
    if info.reason != "idle":
        raise BenchError(f"O ESP32 terminou o ensaio por {info.reason}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True, help="Endereço IPv4 do cubo")
    parser.add_argument("--port", type=int, default=5000)
    commands = parser.add_subparsers(dest="command", required=True)
    download = commands.add_parser("download", help="Exportar a última captura concluída")
    download.add_argument("csv", type=Path)
    ramp = commands.add_parser("ramp", help="Fazer uma rampa em apenas uma roda")
    ramp.add_argument("axis", choices=tuple(AXES))
    ramp.add_argument("csv", type=Path)
    ramp.add_argument("--rpm", type=float, required=True, help="Velocidade máxima com sinal")
    ramp.add_argument("--ramp-seconds", type=float, default=1.5, help="Tempo por rampa (0,5 a 2 s)")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port tem de estar entre 1 e 65535")
    if args.csv.exists() or not args.csv.parent.is_dir():
        parser.error("Indica um CSV novo numa pasta existente")
    if args.command == "ramp":
        if not math.isfinite(args.rpm) or not 0 < abs(args.rpm) <= 3000:
            parser.error("--rpm tem de ser diferente de zero e ter módulo até 3000 rpm")
        if not 0.5 <= args.ramp_seconds <= 2.0:
            parser.error("--ramp-seconds tem de estar entre 0,5 e 2 s")

    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect((args.host, args.port))
            link = BenchConnection(sock)
            if args.command == "ramp":
                run_ramp(link, AXES.index(args.axis), args.rpm, args.ramp_seconds, args.csv)
            else:
                export_capture(link, wait_ready(link), args.csv)
    except (BenchError, OSError, ValueError, struct.error) as exc:
        parser.exit(1, f"{exc}\n")
    except KeyboardInterrupt:
        parser.exit(130, "Ensaio interrompido.\n")


if __name__ == "__main__":
    main()
