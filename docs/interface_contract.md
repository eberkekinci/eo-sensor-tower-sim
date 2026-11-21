# Integration interface

The [network protocol reference](reference/protocols.md) defines RTP,
pixels, metadata matching, all EOT1/EOM2/OP1 fields, clocks, sequences and loss.
See [frames and units](reference/frames-and-units.md),
[tracking control](reference/tracking-control.md),
[receive streams](tutorials/receive-streams.md),
and [measurement input](tutorials/measurement-control.md) for runnable clients.
Trackers send EOM2 measurements and may request zoom with EOT1 FOV; the tracker
port refuses EOT1 MOVE, CENTER and STOP, so no tracker can command motor rates.
