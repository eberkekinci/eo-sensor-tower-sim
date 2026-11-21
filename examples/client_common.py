"""Small external-client helpers; no Webots/controller or appearance imports."""
from __future__ import annotations

from collections import OrderedDict
from pathlib import Path
import selectors
import socket
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers"))
from runtime_deps import bootstrap_project
bootstrap_project(ROOT)

from eo_network import wire
from eo_operator.protocol import OperatorRequest, encode, decode_status
from eo_runtime.host import ignore_udp_connreset

DECODERS = {
    "payload_imu": (wire.MessageType.PAYLOAD_IMU, wire.decode_imu),
    "vehicle_imu": (wire.MessageType.VEHICLE_IMU, wire.decode_imu),
    "lrf_range": (wire.MessageType.LRF_RANGE, wire.decode_lrf),
    "pan_tilt_state": (wire.MessageType.PAN_TILT_STATE, wire.decode_pan_tilt),
    "gimbal_state": (wire.MessageType.GIMBAL_STATE, wire.decode_gimbal_state),
    "sensor_geometry": (wire.MessageType.SENSOR_GEOMETRY, wire.decode_sensor_geometry),
}


class UdpInputs:
    """Exclusive sockets: fail on an occupied endpoint, close partial startup."""
    def __init__(self, endpoints: dict[str, tuple[str, int]]):
        self.selector = selectors.DefaultSelector()
        self.sockets = []
        try:
            for name, endpoint in endpoints.items():
                handle = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self.sockets.append(handle)
                handle.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
                handle.bind(endpoint)
                handle.setblocking(False)
                self.selector.register(handle, selectors.EVENT_READ, name)
        except BaseException:
            self.close()
            raise

    def read(self, timeout: float = .002):
        # A bounded drain per ready socket; a flooding peer cannot starve others.
        for key, _ in self.selector.select(timeout):
            for _ in range(32):
                try:
                    yield key.data, key.fileobj.recv(65535)
                except BlockingIOError:
                    break

    def close(self):
        for handle in self.sockets:
            handle.close()
        self.selector.close()


class OperatorPeer:
    """OP1 status is asynchronous: a reply describes the last published step."""
    def __init__(self, endpoint):
        self.endpoint = endpoint
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        ignore_udp_connreset(self.socket)  # Windows: no reset error if the scene is not up
        self.socket.setblocking(False)
        # Local monotonic time is a restart-safe sequence seed, NOT sample time.
        self.seq = time.monotonic_ns()
        self.status = None

    def send(self, verb, *args):
        self.seq += 1
        self.socket.sendto(encode(OperatorRequest(self.seq, verb, args)), self.endpoint)

    def poll(self):
        for _ in range(32):
            try:
                self.status = decode_status(self.socket.recv(16384))
            except BlockingIOError:
                break
        return self.status

    def close(self):
        self.socket.close()


class FrameJoin:
    """Bounded join after native SSRC/PT validation; raw RTP wraps are equality keys."""
    def __init__(self, cameras, payload_type=96, capacity=128):
        self.cameras = {c.camera_id: c for c in cameras}
        self.payload_type, self.capacity = payload_type, capacity
        self.frames, self.metadata = OrderedDict(), OrderedDict()
        self.evicted = 0

    def add_metadata(self, header, values):
        camera = self.cameras[values["camera_id"]]
        if (header.message_type != wire.MessageType.CAMERA_METADATA
                or values["ssrc"] != camera.ssrc
                or values["payload_type"] != self.payload_type
                or (values["width_px"], values["height_px"]) != (640, 512)
                or values["pixel_code"] != (1 if camera.camera_id == 1 else 2)
                or not 0 < values["active_fov_rad"] < 3.141592653589793):
            raise ValueError("metadata identity/geometry mismatch")
        key = (camera.camera_id, camera.ssrc, header.rtp_timestamp)
        self.metadata[key] = (header, values)
        self._bound(self.metadata)

    def add_frame(self, frame):
        if not frame.complete:
            raise ValueError("incomplete video frame")
        camera = self.cameras[frame.camera_id]
        self.frames[(camera.camera_id, camera.ssrc, frame.rtp_timestamp)] = frame
        self._bound(self.frames)

    def _bound(self, values):
        while len(values) > self.capacity:
            values.popitem(last=False)
            self.evicted += 1

    def take(self):
        for key in list(self.frames):
            if key in self.metadata:
                yield self.frames.pop(key), *self.metadata.pop(key)
