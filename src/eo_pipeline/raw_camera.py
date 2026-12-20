'Raw camera hand-off: get the frame off the simulation loop before touching it.'

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Final

from eo_acquisition.config_loader import AcquisitionConfig
from eo_acquisition.diagnostics import DiagnosticLog
from eo_acquisition.producers import (
    AcquisitionSet,
    CameraProducer,
    PeriodicProducer,
    ProducerError,
)
from eo_acquisition.samples import PIXEL_FORMAT_BGRA8, SampleMeta

BYTES_PER_BGRA_PIXEL: Final = 4


@dataclass(frozen=True)
class RawFrame:
    """One unconverted camera frame, exactly as Webots produced it.

    `data` is the owned BGRA copy returned by `Camera.getImage()`. It is treated
    as read-only: consumers convert out of it, never into it.
    """

    meta: SampleMeta
    width_px: int
    height_px: int
    data: bytes
    pixel_format: str = PIXEL_FORMAT_BGRA8

    def __post_init__(self) -> None:
        expected = self.width_px * self.height_px * BYTES_PER_BGRA_PIXEL
        if len(self.data) != expected:
            raise ValueError(
                f"{self.meta.stream}: raw frame is {len(self.data)} bytes, expected {expected} "
                f"for {self.width_px}x{self.height_px} {self.pixel_format}."
            )


class RawCameraProducer(PeriodicProducer):
    """Camera producer that copies the frame and stops there."""

    def __init__(self, name: str, camera: Any, config: AcquisitionConfig,
                 diagnostics: DiagnosticLog) -> None:
        camera_config = config.cameras[name]
        super().__init__(name, camera_config.sampling_period_ms / 1000.0,
                         config.basic_time_step_ms / 1000.0, diagnostics)
        self.camera = camera
        self.width_px = camera_config.width_px
        self.height_px = camera_config.height_px

    def _acquire(self, meta: SampleMeta) -> RawFrame:
        buffer = self.camera.getImage()
        if buffer is None:
            raise ProducerError(
                f"{self.stream}: getImage() returned no buffer at simulation time "
                f"{meta.sim_time_s:.6f} s; the camera is not enabled or not yet rendered."
            )
        return RawFrame(meta=meta, width_px=self.width_px, height_px=self.height_px,
                        data=buffer)


def build_raw_acquisition(registry: Any, config: AcquisitionConfig,
                          diagnostics: DiagnosticLog,
                          native: AcquisitionSet) -> AcquisitionSet:
    'Return `native` with its camera producers replaced by raw ones.'
    producers: list[PeriodicProducer] = [
        producer for producer in native.producers
        if not isinstance(producer, CameraProducer)
    ]
    producers.extend(
        RawCameraProducer(producer.stream, registry.camera(producer.stream), config, diagnostics)
        for producer in native.producers if isinstance(producer, CameraProducer)
    )
    return AcquisitionSet(producers)
