"""Measurement client: OpenCvTracker appearance tracking turned into EOM2 measurements."""
from __future__ import annotations
import argparse
import json
import socket
import time
from dataclasses import replace
from pathlib import Path
import cv2
from .config import load_config
from .imu_receiver import PayloadImuReceiver
from .metadata_receiver import MetadataReceiver
from .opencv_tracker import OpenCvTracker, TrackingBox, TrackerBoxError, TrackerUnavailableError
from .ui import TrackerUi
from .video_receiver import VideoReceiverWorker
from eo_tracking.config import load_tracking_config
from eo_tracking.measurement import encode, TRACKER_VERSION
from eo_tracking.producer import MeasurementProducer

from eo_runtime.paths import project_root
ROOT = project_root()

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, default=ROOT/'example_apps/tracker/config/tracker.yaml')
    parser.add_argument('--tracker', choices=('csrt','kcf'))
    parser.add_argument('--timing-profile', default=None,
                        help='Camera timing grid; must match the simulator launcher selection')
    parser.add_argument('--headless-seconds', type=float, default=0,
                        help='Unscored smoke run: acquire the central box without a window')
    parser.add_argument('--headless-idle', action='store_true',
                        help='With --headless-seconds, report selected-camera metadata without acquisition')
    parser.add_argument('--tower', default=None,
                        help='Tower of config/towers.yaml to track with (default: the first tower)')
    args = parser.parse_args()
    config = load_config(args.config,ROOT,args.timing_profile,args.tower)
    cv2.setNumThreads(config.opencv_threads)
    producer = MeasurementProducer(load_tracking_config(ROOT),config.width_px,config.height_px)
    ui = TrackerUi(config)
    algorithm = args.tracker or config.tracker_type
    ui.set_algorithm(algorithm)
    gyro = producer.config.gyro_initial_enabled
    ui.set_gyro_enabled(gyro)
    workers = [VideoReceiverWorker(c,config) for c in config.cameras]
    metadata = MetadataReceiver({camera_id:(config.command_host,port) for camera_id,port in config.metadata_ports.items()})
    imu = PayloadImuReceiver(config)
    sender = socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sender.setblocking(False)
    # Restart-safe packet sequence; capture timestamps remain simulation time.
    seq = time.monotonic_ns()
    last = None
    active = None
    pending = None
    last_frame_wall = last_match_wall = time.monotonic()
    started = time.monotonic()
    counters = {
        'version': TRACKER_VERSION,
        'timing_profile': config.timing_profile,
        'camera_rate_hz': config.camera_fps_numerator / config.camera_fps_denominator,
        'measurements': 0,
        'feedforward_valid': 0,
        'invalidations': 0,
        'send_dropped': 0,
    }
    def send(measurement):
        try:
            sender.sendto(encode(measurement),(config.command_host,config.command_port))
        except BlockingIOError:
            counters['send_dropped'] += 1
    def clear():
        nonlocal active,pending,seq
        active,pending = None,None
        producer.reset()
        ui.set_tracker_box(None)
        ui.set_status('MANUAL')
        if last is not None:
            seq += 1
            # Invalidation refers to the last matched frame, never a fabricated capture.
            send(replace(last,seq=seq,tracking_valid=False,feedforward_valid=False,
                         speed_feedforward_x=0.,speed_feedforward_y=0.))
            counters['invalidations'] += 1
    def acquire():
        nonlocal active,last_match_wall
        image = ui.selected_image()
        if image is None:
            return
        clear()
        try:
            active = OpenCvTracker(algorithm,config.box_min_size_px,config.box_max_fraction)
            box = TrackingBox(*map(float,ui.acquisition()))
            active.initialize(image,box)
            ui.set_tracker_box(box)
            ui.set_status('TRACKING')
            last_match_wall = time.monotonic()
        except (TrackerBoxError,TrackerUnavailableError) as error:
            print(f'[tracker] acquisition failed: {error}',flush=True)
            clear()
    try:
        for worker in workers: worker.start()
        metadata.start(); imu.start()
        while True:
            for worker in workers:
                frame = worker.slot.take()
                if frame is None: continue
                ui.update(frame)
                if frame.camera_id != ui.selected: continue
                last_frame_wall = time.monotonic()
                if args.headless_seconds and not args.headless_idle and active is None: acquire()
                if active is not None:
                    box = active.update(ui.selected_image())
                    if box is None: clear()
                    else:
                        ui.set_tracker_box(box)
                        pending = (frame.camera_id,frame.rtp_timestamp,box.center)
                if active is None:
                    # Selected-camera metadata remains observable while invalid;
                    # centre is a placeholder, never a selected target.
                    pending = (frame.camera_id,frame.rtp_timestamp,None)
            if pending:
                camera,stamp,center = pending
                meta = metadata.get(camera,stamp)
                if meta:
                    seq += 1
                    last = producer.measure(seq,meta,center or (config.width_px/2,config.height_px/2),imu.snapshot(),gyro)
                    if center is None:
                        last = replace(last,tracking_valid=False,feedforward_valid=False,
                                       speed_feedforward_x=0.,speed_feedforward_y=0.)
                        producer.reset()
                    send(last)
                    counters['measurements'] += 1
                    counters['feedforward_valid'] += int(last.feedforward_valid)
                    pending = None
                    last_match_wall = time.monotonic()
            if active is not None and time.monotonic()-min(last_frame_wall,last_match_wall)>config.selected_video_stale_timeout_s:
                clear()
            if args.headless_seconds:
                if time.monotonic()-started >= args.headless_seconds: break
                time.sleep(.005)
                continue
            ui.show()
            key = cv2.waitKey(10)&0xff
            running,action = ui.handle_key(key)
            if not running or not ui.is_open(): break
            if action in ('source_changed','box_changed','algorithm_changed'): clear()
            if action == 'algorithm_changed':
                algorithm = 'kcf' if algorithm=='csrt' else 'csrt'
                ui.set_algorithm(algorithm)
            if action == 'gyro_changed':
                gyro = not gyro
                ui.set_gyro_enabled(gyro)
                producer.reset()
            if key == ord('x'): clear()
            if key == ord(' '): acquire()
    finally:
        clear()
        sender.close(); metadata.close(); imu.close()
        for worker in workers: worker.close()
        if not args.headless_seconds: ui.close()
        output = config.event_log.parent/'measurement_summary.json'
        output.parent.mkdir(parents=True,exist_ok=True)
        output.write_text(json.dumps(counters,indent=2)+'\n', encoding="utf-8")
    return 0

if __name__ == '__main__':
    raise SystemExit(main())
