# Authority and safety

The rig owns authority and safety regardless of which external app is running.
At startup mode is MANUAL and commanded motion is zero. Trackers send EOM2
measurements and may request zoom (EOT1 FOV); they never command motor rates.
The tower's track controller turns measurements into rates, and the safety
layer below it cannot be bypassed. EOT1 MOVE, CENTER and STOP on the tracker
port are always refused (`wrong_profile`). [Wire fields](../reference/protocols.md) and
[measurement control](../reference/tracking-control.md) define exact validation.

Each tick processes valid OP1 manual requests first. MODE changes stop the tower
and barrier the tick's tracker batch. STOP zeros tower/wheels, selects MANUAL,
breaks remaining manual handling and consumes that batch's manual sequence range.
FREEZE zeros the tower and selects MANUAL; HALT affects wheels. Tracker packets
are then validated; valid-but-barred/Manual packets consume tracker sequence
space but do not move. Internal safety commands get a separate increasing sequence.

EOT1 FOV requests from trackers are subject to Tracker authority, like
measurements. OP1 STOP is the independent all-stop authority barrier.

The default automatic policy starts armed. A fresh true track
can acquire TRACKER; a fresh false track stops tower and returns MANUAL, rearming
automatic acquisition. Explicit MODE, STOP/FREEZE and Manual CENTER/NUDGE disarm
it. Continuing true measurements cannot undo a deliberate stop. Resume with
explicit T, or first clear (fresh false measurement), then make a new acquisition
(fresh true measurement). The UI's acquire does clear first. A rejected stale
clear does not rearm. If automatic policy is configured false, T is required.

Input silence expires EOM2 but can leave mode TRACKER; it does not turn repeating
offset keys into Manual nudges. It resets PID, marks signal invalid and allows
the original movement command to age. Repeated PID ticks retain receive time.
The default gimbal timeout is 0.2 simulation seconds, followed by 0.1 s linear
decay; input cannot hold the last nonzero rate forever. Gyro/projection failure
instead stops the tower explicitly. Invalid packets do not refresh either path.

Manual PING maintains the 0.3 s manual lease, without renewing tracker motion.
Without manual connection, wheel pulses cancel; Manual nudges stop renewing and
use the gimbal timeout/decay. DRIVE pulses expire after 0.12 s from reception,
not after a queued cumulative duration. Wheel rates are bounded and shaped.
Persistent image offsets never refresh input or independently command motion.

Downstream safety validates envelopes and sequence/time, scales outward rates
in the tilt-limit approach region, and uses Webots joints/motors/physics. STOP
means zero commanded velocity, not instantaneous zero measured velocity or a
position hold. Center is a local controlled slew to the shortest equivalent
forward pan heading and horizontal tilt. Do not infer authority from a successful
UDP send or receiver 'accepted' count; inspect status plus feedback/counters.

Use the [measurement](../tutorials/measurement-control.md) socket demonstration
to observe ignored, applied, decaying and stopped states separately.
