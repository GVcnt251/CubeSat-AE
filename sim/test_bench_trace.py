"""Offline bench CSV and command handling. Uses only Python's standard library."""

import csv
import socket
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "groundstation"))
import bench_trace as bench
import gs_protocol as protocol


class BenchTraceTests(unittest.TestCase):
    def setUp(self):
        wire_info = protocol.BENCH_TRACE_INFO_FMT.pack(
            1, 3, 1, 255, 7, 1200000, 1, 0, 3, 120000, b"body_rate",
        )
        self.info = protocol.decode_bench_trace_info(wire_info)
        self.sample = protocol.BENCH_TRACE_SAMPLE_FMT.pack(
            7, 0, 0, 1195000, 3, 1100000, 120000, 5, 3, 0, 7, 2,
            *([0.0] * 22), 1000, 2000, bench.MISSING_TIME,
        )

    def test_download_retries_and_checks_capture_key(self):
        sock = Mock()
        stale = bytes([6]) + self.sample[1:]
        sock.recv.side_effect = [
            socket.timeout(),
            protocol.pack_frame(protocol.TM_BENCH_TRACE_SAMPLE, 4, stale),
            protocol.pack_frame(protocol.TM_BENCH_TRACE_SAMPLE, 5, self.sample),
        ]
        link = bench.BenchConnection(sock)
        result = link.sample(7, 0, 0)
        self.assertEqual(result[0], 1195000)
        self.assertEqual(sock.send.call_count, 2)
        for sent in sock.send.call_args_list:
            [(kind, _, payload)] = list(protocol.Parser().feed(sent.args[0]))
            self.assertEqual(kind, protocol.TC_BENCH_TRACE)
            self.assertEqual(protocol.BENCH_TRACE_INDEX_FMT.unpack(payload), (7, 0, 0))

    def test_export_labels_relative_time_and_missing_can_feedback(self):
        link = Mock()
        sample = list(protocol.BENCH_TRACE_SAMPLE_FMT.unpack(self.sample)[3:])
        sample[bench.SAMPLE_COLUMNS.index("wheel_y_rpm")] = -120
        sample[bench.SAMPLE_COLUMNS.index("body_rate_z_rad_s")] = bench.math.tau / 20
        link.sample.return_value = sample
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir, "trace.csv")
            bench.export_capture(link, self.info, path)
            with path.open(encoding="utf-8", newline="") as stream:
                [row] = list(csv.DictReader(stream))
            self.assertEqual(row["relative_to_stop_us"], "-5000")
            self.assertEqual(row["stop_reason"], "body_rate")
            self.assertEqual(row["keepalive_count"], "3")
            self.assertEqual(row["feedback_age_y_us"], "2000")
            self.assertEqual(row["feedback_age_z_us"], "")
            self.assertEqual(float(row["wheel_y_rev_s"]), -2)
            self.assertAlmostEqual(float(row["body_rate_z_rev_s"]), 0.05)

    def test_update_timeout_requests_idle_and_saves_capture(self):
        link = Mock()
        link.info.side_effect = self.info, replace(self.info, capture_id=8, kind=2, axis=1, reason="link")
        with patch.object(bench, "drive_ramp", side_effect=bench.BenchError("Sem resposta")), \
                patch.object(bench, "export_capture") as export:
            with self.assertRaisesRegex(bench.BenchError, "link"):
                bench.run_ramp(link, 1, 60, 1.5, Path("trace.csv"))
        self.assertEqual(link.request.call_args_list[0].args, (protocol.tc_manual_wheel_arm, 1, 0))
        self.assertEqual(link.request.call_args_list[1].args, (protocol.tc_mode, 1))
        self.assertEqual(export.call_args.args[1].capture_id, 8)

    def test_refused_arm_does_not_send_idle(self):
        link = Mock()
        link.info.return_value = self.info
        link.request.side_effect = bench.BenchError("Recusado")
        with self.assertRaisesRegex(bench.BenchError, "Recusado"):
            bench.run_ramp(link, 0, 60, 1.5, Path("trace.csv"))
        link.request.assert_called_once_with(protocol.tc_manual_wheel_arm, 0, 0)


if __name__ == "__main__":
    unittest.main()
