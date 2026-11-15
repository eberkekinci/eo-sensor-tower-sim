'Reuse the EO receiver worker and bounded queue for EOM2.'
from dataclasses import replace
from eo_network.command_source import NetworkCommandSource
from eo_network.protocol import ProtocolError
from .measurement import TrackingMeasurement, load_measurement_codec

class MeasurementProtocol:
    def __init__(self, legacy, measurement_codec='eom2'):
        self.legacy = legacy
        self.measurements = (load_measurement_codec(measurement_codec)
                             if isinstance(measurement_codec, str) else measurement_codec)

    def describe(self):
        return 'EOM2 measurements; EOT1 FOV only'

    def decode(self, data):
        if data.startswith(b'EOT1'):
            request = self.legacy.decode(data)
            from eo_network.protocol import COMMAND_FOV
            if request.kind != COMMAND_FOV:
                raise ProtocolError('wrong_profile', 'measurement profile accepts no legacy motion')
            return request
        try:
            return self.measurements.decode(data)
        except ValueError as error:
            raise ProtocolError('bad_measurement', str(error)) from error

class TrackingCommandSource(NetworkCommandSource):
    def _to_command(self, request, now_s):
        if isinstance(request, TrackingMeasurement):
            return replace(request, received_s=now_s)
        return super()._to_command(request, now_s)
