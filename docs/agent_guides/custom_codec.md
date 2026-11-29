# Agent guide: custom codec

Read [the interface contract](../reference/protocols.md) and
[packet customization](../how-to/custom-codecs.md). Put wire conversion in a
small codec module and select it from configuration. Keep simulation timestamps,
sample sequences, queues, acquisition, and safety unchanged. Telemetry encoders
run on consumer workers and may be called concurrently; never block or keep
unguarded mutable state. Decode structure at the boundary and leave command
semantics to the safety layer. Test exact bytes, size, byte order, round trips,
bad version, truncation/trailing data, integrity errors, timestamps, sequences,
and recovery after malformed input. Exercise the selected codec through real
sockets before release.
