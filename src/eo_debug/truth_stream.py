"""Debug-only scene truth stream: the scene Supervisor's truth rows, sent for the oracle tracker.

Started only by `run_example.py --truth-stream` (environment
`EO_SCENE_TRUTH_STREAM=1`), which implies `--debug-tracking` and therefore truth.
The tower never opens or reads this stream.

The simulation thread calls `offer(row, states)` with the ground_truth.csv row it
already built (`eo_debug.ground_truth.truth_values`) and the fleet states it
already holds: one bounded-deque append, nothing else. When the deque is full the
oldest row is discarded. A worker thread polls the deque, builds
`SceneTruthValues`, encodes them with the configured telemetry protocol and sends
the datagrams. Rows lost to a full deque are counted from gaps in the step index.
Nothing on the simulation thread formats, writes, blocks or touches the network.
"""
from __future__ import annotations

import math
import socket
import threading
import time
from collections import deque
from typing import Any, Sequence

#: Worker poll period: a row waits at most this long before it is sent.
POLL_S = 0.002
#: Rows held for the worker (2 s at 8 ms steps); the oldest is dropped beyond this.
CAPACITY = 256


def matrix_quaternion(m: Sequence[float]) -> tuple[float, float, float, float]:
    """Row-major 3x3 rotation matrix -> unit quaternion (x, y, z, w), w >= 0."""
    r00, r01, r02, r10, r11, r12, r20, r21, r22 = m
    trace = r00 + r11 + r22
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        w, x, y, z = 0.25 * s, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s
    elif r00 > r11 and r00 > r22:
        s = 2.0 * math.sqrt(1.0 + r00 - r11 - r22)
        w, x, y, z = (r21 - r12) / s, 0.25 * s, (r01 + r10) / s, (r02 + r20) / s
    elif r11 > r22:
        s = 2.0 * math.sqrt(1.0 + r11 - r00 - r22)
        w, x, y, z = (r02 - r20) / s, (r01 + r10) / s, 0.25 * s, (r12 + r21) / s
    else:
        s = 2.0 * math.sqrt(1.0 + r22 - r00 - r11)
        w, x, y, z = (r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, 0.25 * s
    n = math.sqrt(x*x + y*y + z*z + w*w)
    sign = -1.0 if w < 0.0 else 1.0
    return (sign*x/n, sign*y/n, sign*z/n, sign*w/n)


def target_descriptors(records: Sequence[dict[str, Any]]) -> list[tuple[str, str, Any, Any]]:
    """(id, class, box centre, box half size) per truth_targets.json record, in order."""
    out = []
    for record in records:
        lo, hi = record.get("bounds_min_m"), record.get("bounds_max_m")
        if lo is None or hi is None:
            centre = half = None
        else:
            centre = tuple((a + b) / 2 for a, b in zip(lo, hi))
            half = tuple((b - a) / 2 for a, b in zip(lo, hi))
        out.append((record["id"], record["class"], centre, half))
    return out


class RowLayout:
    """Where each value sits in a ground_truth.csv row (`truth_layout` order)."""

    def __init__(self, pose_labels: Sequence[str], members: int, readbacks: int,
                 planar: int, step_s: float) -> None:
        self.pose_labels = tuple(pose_labels)
        self.members = members
        self.step_s = step_s
        offset = 1
        self.pose_offsets = {}
        for label in self.pose_labels:
            self.pose_offsets[label] = offset
            offset += 12
        offset += 8 * members          # position, yaw, pitch, bank, speed, slant range
        offset += 12 * readbacks
        self.planar_offset = offset
        self.planar = planar
        self.length = offset + 4 * planar


class TruthStreamSender:
    """The worker and its statistics; `offer` is the simulation thread's only call."""

    def __init__(self, layout: RowLayout, descriptors: Sequence[tuple[str, str, Any, Any]],
                 protocol: Any, host: str, port: int, channel: str = "scene_truth",
                 copies: Sequence[tuple[str, tuple[str, int]]] = ()) -> None:
        """`copies`: (sensor-head truth label, address) of each further tower. Every
        row is also sent to that address with that tower's head as `sensor_head`, so an
        oracle on any tower reads the same message; `host:port` carries `sensor_head`."""
        from eo_network import protocol as proto
        if len(descriptors) != layout.members + layout.planar:
            raise ValueError(f"truth stream: {len(descriptors)} target descriptors for "
                             f"{layout.members + layout.planar} truth targets")
        self._proto = proto
        self.layout = layout
        self.descriptors = tuple(descriptors)
        self.protocol = protocol
        self.channel = channel
        self.address = (host, port)
        self.heads: tuple[tuple[str, tuple[str, int]], ...] = (("sensor_head", self.address), *copies)
        missing = [label for label, _ in self.heads if label not in layout.pose_offsets]
        if missing:
            raise ValueError(f"truth stream: the truth rows have no {', '.join(missing)} pose")
        self._rows: deque = deque(maxlen=CAPACITY)
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._stop = False
        self.rows_sent = 0
        self.datagrams_sent = 0
        self.dropped = 0
        self.send_errors = 0
        self.last_send_error: str | None = None
        self.error: str | None = None
        self._last_step: int | None = None
        self._thread = threading.Thread(target=self._run, name="truth-stream", daemon=True)
        self._thread.start()

    # -- simulation thread -------------------------------------------------------
    def offer(self, row: tuple, states: Sequence[Any]) -> None:
        self._rows.append((row, states))

    # -- worker ------------------------------------------------------------------
    def values(self, row: tuple, states: Sequence[Any], head: str = "sensor_head") -> Any:
        proto, layout = self._proto, self.layout
        if len(row) != layout.length:
            raise ValueError(f"truth row has {len(row)} values, layout expects {layout.length}")
        poses = {}
        for label, offset in layout.pose_offsets.items():
            poses[label] = proto.WorldPoseValues(tuple(row[offset:offset + 3]),
                                                 matrix_quaternion(row[offset + 3:offset + 12]))
        targets = []
        descriptors = iter(self.descriptors)
        for state in states:
            target_id, target_class, centre, half = next(descriptors)
            targets.append(proto.SceneTargetValues(
                target_id, target_class, tuple(state.position_m),
                (state.yaw_rad, state.pitch_rad, state.bank_rad), tuple(state.velocity_m_s), centre, half))
        offset = layout.planar_offset
        for _ in range(layout.planar):
            target_id, target_class, centre, half = next(descriptors)
            targets.append(proto.SceneTargetValues(
                target_id, target_class, tuple(row[offset:offset + 3]),
                (math.radians(row[offset + 3]), 0.0, 0.0), None, centre, half))
            offset += 4
        return proto.SceneTruthValues(poses.get("vehicle"), poses.get(head), tuple(targets))

    def _send(self, row: tuple, states: Sequence[Any]) -> None:
        now = row[0]
        step = round(now / self.layout.step_s)
        if self._last_step is not None and step > self._last_step + 1:
            self.dropped += step - self._last_step - 1
        self._last_step = step
        sim_time_ns = round(now * 1e9)
        for head, address in self.heads:
            record = self._proto.TelemetryRecord(self._proto.KIND_SCENE_TRUTH, self.channel, step,
                                                 sim_time_ns, 0, self.values(row, states, head))
            for datagram in self.protocol.encode(record):
                try:
                    self._socket.sendto(datagram.payload, address)
                    self.datagrams_sent += 1
                except OSError as error:   # counted; a consumer coming and going is normal
                    self.send_errors += 1
                    self.last_send_error = f"{type(error).__name__}: {error}"
        self.rows_sent += 1

    def _run(self) -> None:
        rows = self._rows
        try:
            while True:
                stopping = self._stop
                while rows:
                    self._send(*rows.popleft())
                    time.sleep(0)  # yield the GIL to the simulation thread
                if stopping:
                    break
                time.sleep(POLL_S)
        except Exception as error:  # recorded, never raised into the simulation thread
            self.error = f"{type(error).__name__}: {error}"
        finally:
            self._socket.close()

    def close(self, timeout_s: float = 5.0) -> dict[str, Any]:
        self._stop = True
        self._thread.join(timeout_s)
        if self._thread.is_alive() and self.error is None:
            self.error = f"worker did not finish within {timeout_s:g} s"
        return {"rows_sent": self.rows_sent, "datagrams_sent": self.datagrams_sent,
                "dropped": self.dropped, "send_errors": self.send_errors,
                "last_send_error": self.last_send_error, "error": self.error}


def open_truth_stream(root: Any, layout: RowLayout, records: Sequence[dict[str, Any]],
                      timing_profile: str) -> TruthStreamSender:
    """Startup only: the configured endpoint and telemetry protocol, then the worker.
    Each tower after the first gets a copy on the scene_truth port shifted by its port block."""
    from eo_acquisition.config_loader import carried_cameras, load_layout, load_tower_acquisitions
    from eo_debug.ground_truth import sensor_head_label
    from eo_network import protocol as proto
    from eo_network.config import SCENE_TRUTH_CHANNEL, load_network_config
    from eo_operator.config import load_operator_config
    network = load_network_config(root, carried_cameras(load_tower_acquisitions(root, timing_profile)))
    endpoint = network.telemetry.get(SCENE_TRUTH_CHANNEL)
    if endpoint is None:
        raise RuntimeError(f"--truth-stream needs network.outbound.telemetry.vehicle.{SCENE_TRUTH_CHANNEL} "
                           "in config/network.yaml")
    protocol = proto.load_telemetry_protocol(network.protocol)
    operator_port = load_operator_config(root).port
    copies = []
    for tower in load_layout(root).towers[1:]:
        truth = network.tower_ports(tower.port_block, operator_port).scene_truth
        copies.append((sensor_head_label(tower.name, False), (truth.host, truth.port)))
    return TruthStreamSender(layout, target_descriptors(records), protocol, endpoint.host, endpoint.port,
                             SCENE_TRUTH_CHANNEL, copies)
