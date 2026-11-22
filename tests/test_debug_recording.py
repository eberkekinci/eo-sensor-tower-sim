"""Tracking debug recording: the bounded recorder, ground-truth format, tower files."""
import csv
import io
import json
import math
import random
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace

import track_controller_golden as golden
from test_track_controller_golden import expand, mismatches
from eo_debug import RecordLog
from eo_debug.ground_truth import truth_layout, truth_values
from eo_debug.tower import (FRAME_COLUMNS, PACKET_COLUMNS, STEP_COLUMNS, TrackingDebugRecorder,
                            tracking_debug_enabled, tower_identity)
from eo_network.senders import VideoStreamSender
from eo_tracking.pid import TrackingPid


def read_csv(path):
    with Path(path).open(newline='', encoding='utf-8') as handle:
        return list(csv.reader(handle))


def make_log(path, fields=('a', 'b'), formats=('.3f', 'd'), capacity=64):
    return RecordLog(Path(path), fields, formats, capacity=capacity, join_timeout_s=5.)


class RecordLogTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def test_formats_none_callables_and_fallbacks(self):
        log = make_log(self.dir / 'x.csv', ('f', 'i', 's', 'c'),
                       ('.3f', 'd', '', lambda v: '|'.join(v)))
        log.append((1.23456, 7, 'text, quoted', ('A', 'B')))
        log.append((None, None, None, None))
        log.append(('oops', True, 3, ('C',)))   # a string where a float was expected
        stats = log.close()
        self.assertEqual(read_csv(log.path), [['f', 'i', 's', 'c'], ['1.235', '7', 'text, quoted', 'A|B'],
                                              ['', '', '', ''], ['oops', '1', '3', 'C']])
        self.assertTrue(stats['complete'])
        self.assertEqual((stats['rows_appended'], stats['rows_written'], stats['dropped'],
                          stats['format_fallbacks']), (3, 3, 0, 1))

    def test_full_queue_drops_and_counts_without_raising(self):
        log = make_log(self.dir / 'x.csv', capacity=4)
        release = threading.Event()
        original = log._format
        log._format = lambda row: (release.wait(5), original(row))[1]
        for i in range(20):
            log.append((float(i), i))
        release.set()
        stats = log.close()
        self.assertGreater(stats['dropped'], 0)
        self.assertFalse(stats['complete'])
        self.assertEqual(stats['rows_written'] + stats['dropped'], 20)
        self.assertEqual(len(read_csv(log.path)) - 1, stats['rows_written'])

    def test_appends_from_worker_threads(self):
        log = make_log(self.dir / 'x.csv', capacity=100_000)
        def worker(base):
            for i in range(2000):
                log.append((float(base), base * 10_000 + i))
        threads = [threading.Thread(target=worker, args=(n,)) for n in range(4)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        stats = log.close()
        self.assertTrue(stats['complete'])
        values = sorted(int(row[1]) for row in read_csv(log.path)[1:])
        self.assertEqual(values, sorted(b * 10_000 + i for b in range(4) for i in range(2000)))

    def test_self_timing(self):
        log = make_log(self.dir / 'x.csv')
        for i in range(10):
            log.append((1., i))
        stats = log.close()
        self.assertEqual(stats['rows_appended'], 10)
        self.assertGreater(stats['append_total_ns'], 0)
        self.assertGreaterEqual(stats['append_max_ns'], stats['append_mean_ns'])

    def test_close_is_idempotent_and_later_appends_count_as_drops(self):
        log = make_log(self.dir / 'x.csv')
        log.append((1., 1))
        log.close()
        log.append((2., 2))
        stats = log.close()
        self.assertEqual((stats['rows_written'], stats['dropped']), (1, 1))
        self.assertFalse(stats['complete'])

    def test_writer_errors_are_reported_not_raised(self):
        blocker = self.dir / 'file'
        blocker.write_text('x', encoding='utf-8')
        log = make_log(blocker / 'x.csv')   # parent is a file: the writer cannot open it
        log.append((1., 1))
        stats = log.close()
        self.assertFalse(stats['complete'])
        self.assertIsNotNone(stats['error'])
        bad = make_log(self.dir / 'y.csv')
        bad.append((1.,))                   # wrong row length
        self.assertIn('row has 1 values', bad.close()['error'])

    def test_fields_and_formats_must_match(self):
        with self.assertRaises(ValueError):
            make_log(self.dir / 'x.csv', ('a', 'b'), ('.3f',))


def old_truth_text(now, poses, members, traffic, pedestrians, pose_labels, readbacks=()):
    """The pre-refactor scene `_fly` formatting (f-strings + DictWriter), as reference.

    `readbacks` (member id, pose): fleet readback columns, in the pose-label format.
    """
    row = {"sim_time_s": f"{now:.6f}"}
    for label, (position, orientation) in zip(pose_labels, poses):
        for axis, value in zip(("x", "y", "z"), position):
            row[f"{label}_{axis}_m"] = f"{value:.9f}"
        for index, value in enumerate(orientation):
            row[f"{label}_r{index//3}c{index%3}"] = f"{value:.12f}"
    for member_id, state in members:
        for axis, value in zip(("x", "y", "z"), state.position_m):
            row[f"{member_id}_{axis}_m"] = f"{value:.6f}"
        row[f"{member_id}_yaw_deg"] = f"{math.degrees(state.yaw_rad):.4f}"
        row[f"{member_id}_pitch_deg"] = f"{math.degrees(state.pitch_rad):.4f}"
        row[f"{member_id}_bank_deg"] = f"{math.degrees(state.bank_rad):.4f}"
        row[f"{member_id}_speed_m_s"] = f"{state.speed_m_s:.4f}"
        row[f"{member_id}_slant_range_m"] = (
            f"{math.sqrt(sum(value*value for value in state.position_m)):.4f}")
    for member_id, (position, orientation) in readbacks:
        for axis, value in zip(("x", "y", "z"), position):
            row[f"{member_id}_readback_{axis}_m"] = f"{value:.9f}"
        for index, value in enumerate(orientation):
            row[f"{member_id}_readback_r{index//3}c{index%3}"] = f"{value:.12f}"
    for prefix, items in (("sumo_vehicle", traffic), ("pedestrian", pedestrians)):
        for index, (position, orientation) in items:
            for axis, value in zip(("x", "y", "z"), position):
                row[f"{prefix}{index}_{axis}_m"] = f"{value:.6f}"
            row[f"{prefix}{index}_yaw_deg"] = (
                f"{math.degrees(math.atan2(orientation[3], orientation[0])):.4f}")
    return row


class GroundTruthFormat(unittest.TestCase):
    def check(self, pose_labels, n_members, n_traffic, n_pedestrians, steps=40, seed=1,
              readback=False):
        rng = random.Random(seed)
        value = lambda: rng.choice([rng.uniform(-3000, 3000), rng.uniform(-1, 1) * 1e-7, -0.0, 0.0,
                                    rng.uniform(-1, 1), 12345.678901234567])
        member_ids = [f"drone{i}" for i in range(n_members)]
        traffic_idx, pedestrian_idx = list(range(n_traffic)), list(range(3, 3 + n_pedestrians))
        readback_ids = member_ids if readback else []
        fields, formats = truth_layout(pose_labels, member_ids, traffic_idx, pedestrian_idx,
                                       readback_ids=readback_ids)
        with tempfile.TemporaryDirectory() as tmp:
            log = RecordLog(Path(tmp) / 'ground_truth.csv', fields, formats,
                            capacity=4096, join_timeout_s=5.)
            reference = io.StringIO()
            writer = csv.DictWriter(reference, fieldnames=fields, lineterminator='\n')
            writer.writeheader()
            for step in range(steps):
                now = step * 0.008
                pose = lambda: ([value() for _ in range(3)], [value() for _ in range(9)])
                poses = [pose() for _ in pose_labels]
                members = [SimpleNamespace(position_m=tuple(value() for _ in range(3)),
                                           yaw_rad=value(), pitch_rad=value(), bank_rad=value(),
                                           speed_m_s=abs(value())) for _ in member_ids]
                traffic = [pose() for _ in traffic_idx]
                pedestrians = [pose() for _ in pedestrian_idx]
                readbacks = [pose() for _ in readback_ids]
                writer.writerow(old_truth_text(now, poses, list(zip(member_ids, members)),
                                               list(zip(traffic_idx, traffic)),
                                               list(zip(pedestrian_idx, pedestrians)), pose_labels,
                                               list(zip(readback_ids, readbacks))))
                planar = lambda items: [(p, (o[0], o[3])) for p, o in items]
                log.append(truth_values(now, poses, members, planar(traffic), planar(pedestrians), readbacks))
            self.assertTrue(log.close()['complete'])
            self.assertEqual(log.path.read_bytes(), reference.getvalue().encode('utf-8'))

    def test_byte_identical_to_the_former_formatting(self):
        self.check(['vehicle', 'sensor_head'], 1, 0, 0)

    def test_byte_identical_with_traffic_pedestrians_and_no_vehicle(self):
        self.check(['sensor_head'], 2, 3, 2, seed=7)

    def test_fleet_readback_columns_follow_the_members(self):
        self.check(['vehicle', 'sensor_head'], 2, 3, 2, seed=11, readback=True)
        fields, _ = truth_layout(['sensor_head'], ['d0'], [0], [], readback_ids=['d0'])
        self.assertEqual(fields.index('d0_readback_x_m'), fields.index('d0_slant_range_m') + 1)
        self.assertLess(fields.index('d0_readback_r2c2'), fields.index('sumo_vehicle0_x_m'))


class Recording:
    """Attach a recorder to every golden Rig and call it like the tower loop does."""

    def __init__(self, directory):
        self.directory, self.recorders = Path(directory), []

    def __enter__(self):
        self.init, self.record = golden.Rig.__init__, golden.Rig._record
        recording = self

        def __init__(rig, *args, **kwargs):
            recording.init(rig, *args, **kwargs)
            rig.step_index = 0
            path = recording.directory / f'run{len(recording.recorders)}'
            rig.recorder = TrackingDebugRecorder(
                path, operator=rig.op, fov_registry=None,
                identity=tower_identity(operator=rig.op, geometry=None, timing_profile='test',
                                        step_s=.008, example='rig', results_dir=path),
                capacity=100_000, join_timeout_s=5.)
            recording.recorders.append(rig.recorder)

        def _record(rig, positions, out):
            rig.recorder.step(rig.step_index, rig.t, SimpleNamespace(pan_rad=positions[0],
                              tilt_rad=positions[1]), out, rig.op.safety.report())
            rig.step_index += 1
            recording.record(rig, positions, out)

        golden.Rig.__init__, golden.Rig._record = __init__, _record
        return self

    def __exit__(self, *exc):
        golden.Rig.__init__, golden.Rig._record = self.init, self.record
        for recorder in self.recorders:
            recorder.close()


class TowerRecording(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.golden = json.loads(golden.GOLDEN.read_text(encoding='utf-8'))
        cls.tmp = tempfile.TemporaryDirectory()
        cls.runs = {}
        with Recording(cls.tmp.name) as recording:
            for name in ('acquire_track', 'source_changes', 'expiry_clear_stop_manual',
                         'projection_failure'):
                records = golden.run_scenario(name)
                cls.runs[name] = (records, recording.recorders[-1])

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_recording_does_not_change_control(self):
        for name, (records, _) in self.runs.items():
            with self.subTest(scenario=name):
                for index, (got, want) in enumerate(zip(expand(records), expand(self.golden[name]))):
                    self.assertEqual(list(mismatches(got, want)), [], f'step {index}')

    def test_step_columns_include_controller_diagnostics(self):
        _, recorder = self.runs['acquire_track']
        rows = read_csv(recorder.directory / 'steps.csv')
        expected = [name for name, _ in STEP_COLUMNS] + [
            f'ctl_{name}' for name in TrackingPid.DIAGNOSTIC_FIELDS]
        self.assertEqual(rows[0], expected)
        records, _ = self.runs['acquire_track']
        self.assertEqual(len(rows) - 1, len(records))
        header = rows[0]
        called = [dict(zip(header, row)) for row in rows[1:] if row[header.index('controller_call_ns')]]
        self.assertGreater(len(called), 50)
        for row in called:
            self.assertEqual(row['mode'], 'TRACKER')
            self.assertNotEqual(row['ctl_final_pan'], '')
            self.assertAlmostEqual(float(row['ctl_final_pan']),
                                   float(row['controller_pan_rate_rad_s']), places=9)

    def test_controller_output_matches_the_submitted_command(self):
        records, recorder = self.runs['acquire_track']
        rows = read_csv(recorder.directory / 'steps.csv')
        header = rows[0]
        for record, row in zip(records, rows[1:]):
            row = dict(zip(header, row))
            moves = [c for c in record['commands'] if c[0] == 'MovementCommand']
            if moves:
                self.assertAlmostEqual(float(row['controller_pan_rate_rad_s']),
                                       moves[0][1]['pan_rate_rad_s'], delta=1e-8)
            self.assertAlmostEqual(float(row['commanded_pan_rate_rad_s']), record['output'][0], delta=1e-8)

    def test_packets_record_every_outcome_and_resets_are_named(self):
        outcomes, resets = set(), set()
        for name, (_, recorder) in self.runs.items():
            for row in read_csv(recorder.directory / 'packets.csv')[1:]:
                packet = dict(zip([n for n, _ in PACKET_COLUMNS], row))
                outcomes.add(packet['outcome'])
                if packet['outcome'] == 'refused':
                    self.assertTrue(packet['reason'])
            steps = read_csv(recorder.directory / 'steps.csv')
            column = steps[0].index('reset_events')
            resets.update(e for row in steps[1:] for e in row[column].split('|') if e)
        self.assertLessEqual({'applied', 'cleared'}, outcomes)
        self.assertLessEqual({'NEW_SOURCE', 'STOPPED', 'EXPIRED'}, resets)

    def test_run_json_identity_and_complete_statistics(self):
        _, recorder = self.runs['acquire_track']
        document = json.loads((recorder.directory / 'run.json').read_text(encoding='utf-8'))
        self.assertTrue(document['debug_tracking'])
        self.assertEqual(document['controller'], 'eo_tracking.pid:TrackingPid')
        self.assertEqual(document['controller_settings']['kp'], [8.0, 8.0])
        self.assertEqual(document['diagnostic_fields'], list(TrackingPid.DIAGNOSTIC_FIELDS))
        self.assertIn('max_rate_rad_s', document['motors']['pan'])
        self.assertEqual(document['loop_model']['type'], 'pid')
        self.assertEqual(document['loop_model']['kp'], [8.0, 8.0])
        self.assertIsNone(document['loop_model_error'])
        self.assertTrue(document['recording']['complete'])
        for stats in document['recording']['recorders'].values():
            self.assertEqual(stats['dropped'], 0)

    def test_frames_use_the_registry_fov(self):
        with tempfile.TemporaryDirectory() as tmp:
            rig = golden.Rig()
            registry = SimpleNamespace(get=lambda stream: {'cam1_rgb': .5, 'cam3_mono': .2}[stream])
            recorder = TrackingDebugRecorder(Path(tmp) / 'r', operator=rig.op, fov_registry=registry,
                                             identity={}, capacity=64, join_timeout_s=5.)
            frame = lambda seq, t: SimpleNamespace(meta=SimpleNamespace(seq=seq, sim_time_s=t))
            recorder.observe_frames({'cam1_rgb': frame(4, 1.04), 'cam3_mono': frame(9, 1.04),
                                     'payload_imu': object()})
            recorder.frame_metadata.append((1, 4, 1_040_000_000, .49))
            recorder.close()
            frames = read_csv(Path(tmp) / 'r' / 'frames.csv')
            self.assertEqual(frames[0], [name for name, _ in FRAME_COLUMNS])
            self.assertEqual(frames[1:], [['1', '4', '1040000000', '0.5'], ['3', '9', '1040000000', '0.2']])
            self.assertEqual(read_csv(Path(tmp) / 'r' / 'frame_metadata.csv')[1],
                             ['1', '4', '1040000000', '0.49'])
            self.assertIsNone(rig.op.debug)   # detached at close


class OffMode(unittest.TestCase):
    def test_flag(self):
        self.assertFalse(tracking_debug_enabled({}))
        self.assertFalse(tracking_debug_enabled({'EO_TRACKING_DEBUG': '0'}))
        self.assertTrue(tracking_debug_enabled({'EO_TRACKING_DEBUG': '1'}))

    def test_hooks_default_to_none(self):
        rig = golden.Rig()
        self.assertIsNone(rig.op.debug)
        sender = VideoStreamSender(*([None] * 7))
        self.assertIsNone(sender.trace)


if __name__ == '__main__':
    unittest.main()
