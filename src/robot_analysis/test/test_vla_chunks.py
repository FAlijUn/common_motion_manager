"""Offline regression checks for the H01 action recording. No ROS node required."""
import gzip
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from publish_vla_chunks import NS, default_path, load_recording, predictions


class TestRecording(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = load_recording(default_path())

    def test_timeline(self):
        chunks = self.data['chunks']
        self.assertEqual(len(chunks), 50)
        self.assertEqual(chunks[0]['inference_ns'], 171947565)
        self.assertEqual(chunks[1]['inference_ns'], 163464160)
        for i, window in enumerate(chunks):
            self.assertEqual(window['sequence'], i)
            self.assertEqual(len(window['points']), 50)
            self.assertEqual(window['start_offset_ns'], round(i*20*NS/30))
            for j, point in enumerate(window['points']):
                dt = point['time_from_start']
                absolute = window['start_offset_ns'] + dt['sec']*NS + dt['nanosec']
                self.assertEqual(absolute, round((i*20+j)*NS/30))

    def test_publish_only_after_inference(self):
        events = []

        def wait(deadline):
            events.append(deadline)
            return deadline

        def prepare(window, started):
            events.append('predict')
            return window['sequence']

        for w, seq, started, finished in predictions(self.data['chunks'], wait, prepare):
            self.assertEqual(seq, w['sequence'])
            self.assertEqual(started, round(seq*20*NS/30))
            self.assertEqual(finished, started + w['inference_ns'])
            self.assertEqual(events, [started, 'predict', finished])
            events.clear()

    def test_late_request_still_waits_full_duration(self):
        chunks = load_recording(default_path(), fixed_ns=230_000_000)['chunks']
        elapsed = 40_000_000

        def wait(deadline):
            nonlocal elapsed
            elapsed = max(deadline, elapsed)
            return elapsed

        results = predictions(chunks, wait, lambda *_: None)
        self.assertEqual(next(results)[2:], (40_000_000, 270_000_000))
        self.assertEqual(next(results)[2:], (666_666_667, 896_666_667))

    def test_shutdown_during_inference(self):
        times = iter([0, None])
        results = predictions(self.data['chunks'], lambda _: next(times), lambda *_: None)
        self.assertEqual(list(results), [])

    def test_bilateral_gripper_poses(self):
        self.assertEqual(self.data['frame_id'], 'Link_Base')
        self.assertEqual(self.data['target_names'], ['left_arm', 'right_arm'])
        self.assertEqual(self.data['tip_frames'], ['Link_L_Gripper', 'Link_R_Gripper'])
        for window in self.data['chunks']:
            for point in window['points']:
                self.assertEqual(len(point['poses']), 2)
                self.assertEqual(len(point['gripper_openings']), 2)
                for pose, opening in zip(point['poses'], point['gripper_openings']):
                    self.assertTrue(0 <= opening <= 0.06)
                    self.assertTrue(all(map(math.isfinite, pose['position'].values())))
                    self.assertAlmostEqual(math.hypot(*pose['orientation'].values()), 1., places=6)

    def test_parallel_arrays(self):
        window = self.data['chunks'][0]
        point = dict(window['points'][0], gripper_openings=[])
        data = dict(self.data, chunks=[dict(window, points=[point])])
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'test.json.gz'

            def load():
                path.write_bytes(gzip.compress(json.dumps(data).encode()))
                return load_recording(path)

            self.assertEqual(load(), data)
            for key, value in [('gripper_openings', [0.02]), ('poses', point['poses'][:1])]:
                with self.subTest(key=key):
                    previous = point[key]
                    point[key] = value
                    with self.assertRaises(ValueError):
                        load()
                    point[key] = previous
            data['tip_frames'] = data['tip_frames'][:1]
            with self.assertRaises(ValueError):
                load()

    def test_overlapping_prefix(self):
        chunks = self.data['chunks']
        for i, (old, new) in enumerate(zip(chunks, chunks[1:]), 1):
            prefix = 8 if 10 <= i <= 45 else 7
            for j in range(prefix):
                before, after = old['points'][20+j], new['points'][j]
                for a, b in zip(before['poses'], after['poses']):
                    for field in ('position', 'orientation'):
                        for key, value in a[field].items():
                            self.assertAlmostEqual(value, b[field][key], delta=1e-6)
                for a, b in zip(before['gripper_openings'], after['gripper_openings']):
                    self.assertAlmostEqual(a, b, delta=1e-6)


if __name__ == '__main__':
    unittest.main()
