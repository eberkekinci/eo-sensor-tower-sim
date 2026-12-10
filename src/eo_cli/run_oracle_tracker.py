"""Run the oracle tracker: perfect EOM2 measurements from live simulator truth, with optional faults.

Debug only. Start the simulator first with the truth stream:
  python scripts/run_example.py single_drone --truth-stream --output outputs/<run>
then, in another terminal:
  python scripts/run_oracle_tracker.py --camera 1 --seconds 40 --output outputs/<run>/oracle

The oracle drives the tower only the way any tracker does: measurements to the
tracker port, through validation, authority and the safety layer. With
--output RUN_DIR/oracle, `analyze_tracking.py OTHER_RUN --compare RUN_DIR` names
this run as the oracle. Faults (repeatable --fault name=value): see
docs/reference/tracking-debug.md#oracle-tracker.
"""
from __future__ import annotations

import argparse
import math
import socket
import sys
from datetime import datetime, timezone
from pathlib import Path


def main(argv: list[str] | None = None) -> int:
    from eo_runtime.paths import project_root
    root = project_root()
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--camera", type=int, choices=(1, 2, 3), default=1, help="camera whose frames it measures")
    parser.add_argument("--target", help="truth target id to follow (default: the only fleet target)")
    parser.add_argument("--seconds", type=float, default=60.0, help="wall seconds after the first frame")
    parser.add_argument("--output", type=Path, required=True, help="a new directory for oracle_run.json")
    parser.add_argument("--fault", action="append", default=[], metavar="NAME=VALUE",
                        help="inject one tracker fault (repeatable), e.g. fov_deg=52")
    parser.add_argument("--seed", type=int, default=1, help="seed for noise and drops")
    parser.add_argument("--timing-profile", choices=("baseline_25fps", "camera_50fps"), default="baseline_25fps",
                        help="must match the simulator launcher")
    args = parser.parse_args(argv)
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be finite and positive")
    from oracle_tracker.faults import FaultError, parse_faults
    try:
        faults = parse_faults(args.fault)
    except FaultError as error:
        parser.error(str(error))
    output = args.output.resolve()
    try:
        from eo_runtime.preflight import check_oracle
        checked = check_oracle(root, args.camera, args.timing_profile)
        output.mkdir(parents=True, exist_ok=False)
    except (ValueError, OSError, RuntimeError, KeyError, TypeError) as error:
        parser.exit(2, f"Oracle tracker preflight failed: {error}\n")
    from oracle_tracker.oracle import Oracle, run
    sockets = {}
    for name, address in checked["receive"].items():
        handle = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        handle.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        handle.bind(address)
        sockets[name] = handle
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    from eo_runtime.host import ignore_udp_connreset
    ignore_udp_connreset(sender)
    tracker = checked["tracker"]
    oracle = Oracle(camera_id=args.camera, target_id=args.target, faults=faults, seed=args.seed,
                    step_s=checked["step_s"], encode=checked["codec"].encode,
                    send=lambda data: sender.sendto(data, tracker), frame_prefix=checked["frame_prefix"])
    started = datetime.now(timezone.utc).isoformat()
    print(f"[oracle] camera {args.camera} on {checked['tower']}, faults {faults.describe() or 'none'}; measurements to "
          f"{tracker[0]}:{tracker[1]} ({checked['codec_spec']}); waiting for simulator data", flush=True)
    code, reason = 0, ""
    try:
        reason = run(oracle=oracle, sockets=sockets, decode=checked["decode"],
                     metadata_channel=checked["metadata_channel"], seconds=args.seconds)
    except (TimeoutError, ValueError) as error:
        reason, code = f"refused: {error}", 2
    except KeyboardInterrupt:
        reason = "interrupted"
    finally:
        for handle in (*sockets.values(), sender):
            handle.close()
    identity = {"tool": "oracle_tracker", "camera_id": args.camera, "tower": checked["tower"], "seed": args.seed,
                "seconds": args.seconds, "timing_profile": args.timing_profile,
                "telemetry_protocol": checked["protocol"], "measurement_codec": checked["codec_spec"],
                "started_utc": started, "ended_utc": datetime.now(timezone.utc).isoformat(), "end_reason": reason}
    oracle.write_outputs(output, identity)
    s = oracle.stats
    print(f"[oracle] {reason}: {s.frames} frames, {s.sent} sent ({s.cleared} clears), {s.dropped} dropped, "
          f"{s.truth_missing} without truth; target {oracle.target_id}. Wrote {output}", flush=True)
    return code


if __name__ == "__main__":
    sys.exit(main())
