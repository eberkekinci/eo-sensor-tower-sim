"""A requested wire-arrival gate must affect the monitor's process result."""
from __future__ import annotations

import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
from eo_runtime.paths import set_project_root
set_project_root(ROOT)
import eo_cli.eo_net_monitor as monitor  # noqa: E402


class MonitorExitStatusTests(unittest.TestCase):
    @unittest.skipUnless(sys.platform.startswith("linux"), "SO_TIMESTAMPNS kernel timestamps are Linux-only")
    def test_received_stream_with_failed_arrival_gate_returns_failure(self) -> None:
        for minimum_ns, expected_exit in ((1_000_000, 1), (7_000_000, 0)):
            with self.subTest(minimum_ns=minimum_ns), tempfile.TemporaryDirectory() as directory:
                entry = monitor.StreamStats("payload_imu")
                entry.datagrams = 2
                entry.first_sim_ns, entry.last_sim_ns = 8_000_000, 16_000_000
                entry.first_seq, entry.last_seq = 0, 1
                entry.first_arrival, entry.last_arrival = 1.0, 1.008
                entry.min_kernel_interval_ns = minimum_ns
                output = Path(directory) / "score.json"
                arguments = ["eo_net_monitor.py", "--duration", "0", "--quiet",
                             "--kernel-timestamps", "--expected-sim-duration", "0.016",
                             "--arrival-score-json", str(output)]
                with patch.object(sys, "argv", arguments), \
                        patch.object(monitor, "load_endpoints", return_value=({"payload_imu": ("127.0.0.1", 0)}, None)), \
                        patch.object(monitor, "StreamStats", return_value=entry), \
                        patch.object(sys, "stdout", io.StringIO()):
                    code = monitor.main()
                self.assertEqual(code, expected_exit)
                self.assertEqual(json.loads(output.read_text(encoding="utf-8"))["status"], "FAIL" if expected_exit else "PASS")

    def test_kernel_timestamps_are_refused_off_linux_as_non_certifying(self) -> None:
        arguments = ["eo_net_monitor.py", "--duration", "0", "--kernel-timestamps"]
        with patch.object(sys, "argv", arguments), patch.object(monitor.sys, "platform", "win32"), \
                patch.object(monitor, "load_endpoints") as endpoints, patch.object(sys, "stderr", io.StringIO()) as error:
            with self.assertRaises(SystemExit) as raised:
                monitor.main()
        self.assertEqual(raised.exception.code, 2)
        self.assertIn("non-certifying", error.getvalue())
        endpoints.assert_not_called()


if __name__ == "__main__":
    unittest.main()
