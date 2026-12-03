import copy
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

from openarm_live_pc.model import JOINT_NAMES
from openarm_motion.backend import SimBackend
from openarm_motion_pc.continuous_recording import ContinuousRecording, list_takes, load_take
from openarm_motion_pc import continuous_recording
from openarm_motion_pc.teach_planning import ARM_JOINT_NAMES


class ContinuousRecordingTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.folder = Path(directory.name)
        self.clock = 5.
        self.rec = ContinuousRecording(self.folder, False, lambda:self.clock)
        self.session = Mock()
        self.session.fresh.return_value = True
        config = {'joints': dict.fromkeys(JOINT_NAMES)}
        self.io = SimBackend(config)
        for name in JOINT_NAMES:
            self.io.enable(name)
        self.frame()

    def frame(self, t=0., q=0., *, mode='HAND_GUIDING', epoch=1, edit=None):
        self.io.motors['openarm_right_joint4']['q'] = q
        snap = dict(self.io.snapshot(), mode=mode, monotonic=100. + t, epoch=epoch)
        if edit:
            edit(snap['buses'][0]['motors'][0])
        self.rec.observe(snap, self.clock)

    def test_pause_and_original_sample_times_preserved_without_recording_the_grippers(self):
        self.rec.start(self.session)
        for t, q in ((.051,.1),(.104,.1),(.153,.1),(.211,.2)):
            self.clock += .05
            self.frame(t, q)
        path, count, elapsed = self.rec.stop(self.session)
        self.assertEqual(list_takes(self.folder, False), [path])
        self.assertEqual(list_takes(self.folder, True), [])
        self.assertEqual(count, 5)
        self.assertAlmostEqual(elapsed, .211)
        take = load_take(path, False)
        self.assertEqual(take['joint_names'], list(ARM_JOINT_NAMES))
        j = take['joint_names'].index('openarm_right_joint4')
        self.assertEqual([s['positions'][j] for s in take['samples']], [0.,.1,.1,.1,.2])
        self.assertEqual([round(s['t'], 3) for s in take['samples']], [0.,.051,.104,.153,.211])
        with self.assertRaisesRegex(ValueError, '标记'):
            load_take(path, True)

    def test_bad_frame_between_two_good_frames_invalidates_whole_take(self):
        def broken(**changes):
            return lambda m:m.update(changes)
        for bad in (dict(mode='FAULT'), dict(epoch=2), dict(q=-.001),
                    dict(edit=broken(status=0)), dict(edit=broken(age_ms=181.)),
                    dict(edit=broken(position_rad=float('nan'))), dict(edit=broken(confirmed=False))):
            with self.subTest(bad=bad):
                self.frame()
                self.rec.start(self.session)
                self.frame(.05)
                self.frame(.1, **bad)
                self.frame(.15)
                with self.assertRaisesRegex(ValueError, '本段未保存'):
                    self.rec.stop(self.session)
                self.assertIn('已作废', self.rec.poll(self.session))
                self.assertFalse(list_takes(self.folder, False))
                self.rec.discard()

    def test_stop_checks_stale_session_without_waiting_for_console_poll(self):
        self.rec.start(self.session)
        self.frame(.05)
        self.clock += .31
        with self.assertRaisesRegex(ValueError, '过期'):
            self.rec.stop(self.session)
        self.frame(.5)
        self.rec.start(self.session)
        self.frame(.55)
        self.session.fresh.return_value = False
        with self.assertRaisesRegex(ValueError, '断开'):
            self.rec.stop(self.session)
        with self.assertRaisesRegex(ValueError, '新鲜'):
            self.rec.start(self.session)
        self.assertFalse(list_takes(self.folder, False))

    def test_timestamp_gap_duplicate_and_pc_read_gap_are_never_joined(self):
        for bad_t, pc_delay in ((.05,0.),(.04,0.),(.46,0.),(.1,.4)):
            with self.subTest(bad_t=bad_t, pc_delay=pc_delay):
                self.frame()
                self.rec.start(self.session)
                self.frame(.05)
                self.clock += pc_delay
                self.frame(bad_t)
                self.frame(bad_t+.05)
                with self.assertRaises(ValueError):
                    self.rec.stop(self.session)
                self.assertFalse(list_takes(self.folder, False))
                self.rec.discard()

    def test_ended_take_can_retry_disk_failure_unaffected_by_subsequent_feedback(self):
        self.rec.start(self.session)
        self.frame(.05, .1)
        with patch('openarm_motion_pc.continuous_recording.os.replace', side_effect=OSError('disk full')):
            with self.assertRaisesRegex(OSError, 'stop 重试'):
                self.rec.stop(self.session)
        self.assertFalse(list_takes(self.folder, False))
        self.frame(.10, .2, mode='DISABLED')
        with self.assertRaises(ValueError):
            self.rec.start(self.session)
        path, count, _ = self.rec.stop(self.session)
        self.assertEqual(count, 2)
        self.assertEqual(load_take(path, False)['samples'][-1]['positions'][ARM_JOINT_NAMES.index('openarm_right_joint4')], .1)
        self.assertFalse(self.rec.discard())

    def test_stop_seals_the_last_observed_frame_and_releases_lock_before_disk_io(self):
        self.rec.start(self.session)
        self.frame(.05, .1)
        writing = threading.Event()
        release = threading.Event()
        save = continuous_recording._save
        def slow_save(path, data):
            writing.set()
            if not release.wait(2):
                raise RuntimeError('snapshot observer blocked during file write')
            save(path, data)
        results = []
        with patch.object(continuous_recording, '_save', slow_save):
            thread = threading.Thread(target=lambda:results.append(self.rec.stop(self.session)))
            thread.start()
            try:
                self.assertTrue(writing.wait(1))
                self.frame(.1, .2, mode='FAULT')
            finally:
                release.set()
                thread.join(2)
        path, count, _ = results[0]
        self.assertEqual(count, 2)
        self.assertAlmostEqual(load_take(path, False)['samples'][-1]['t'], .05)
        with self.assertRaisesRegex(ValueError, 'HAND_GUIDING'):
            self.rec.start(self.session)

    def test_loader_normalizes_valid_joint_order_and_rejects_bad_files(self):
        self.rec.start(self.session)
        self.frame(.06, .3)
        path, _, _ = self.rec.stop(self.session)
        original = json.loads(path.read_text())
        reversed_data = copy.deepcopy(original)
        reversed_data['joint_names'].reverse()
        for row in reversed_data['samples']:
            row['positions'].reverse()
        path.write_text(json.dumps(reversed_data))
        self.assertEqual(load_take(path, False), original)
        for case in ('version','mode','names','short','first','duplicate','gap','angle','outside','length'):
            with self.subTest(case=case):
                data = copy.deepcopy(original)
                if case == 'version':data['version'] = True
                if case == 'mode':data['simulation'] = True
                if case == 'names':data['joint_names'][0] = data['joint_names'][1]
                if case == 'short':data['samples'].pop()
                if case == 'first':data['samples'][0]['t'] = .001
                if case == 'duplicate':data['samples'][1]['t'] = 0.
                if case == 'gap':data['samples'][1]['t'] = .31
                if case == 'angle':data['samples'][1]['positions'][0] = float('inf')
                if case == 'outside':data['samples'][1]['positions'][0] = 3.
                if case == 'length':data['samples'][1]['positions'].pop()
                path.write_text(json.dumps(data))
                with self.assertRaises(ValueError):
                    load_take(path, False)

    def test_one_frame_is_invalid_and_time_limit_preserves_last_complete_prefix(self):
        self.rec.start(self.session)
        with self.assertRaisesRegex(ValueError, '不足两帧'):
            self.rec.stop(self.session)
        self.rec.start(self.session)
        for i in range(1, 1201):
            self.frame(i*.1)
        self.assertIn('已到上限', self.rec.poll(self.session))
        self.assertFalse(list_takes(self.folder, False))
        self.frame(120.1, mode='FAULT')  # Subsequent feedback is outside the completed take.
        path, count, duration = self.rec.stop(self.session)
        self.assertEqual(count, 1200)
        self.assertAlmostEqual(duration, 119.9)
        self.assertEqual(load_take(path, False)['samples'][-1]['t'], duration)

    def test_bad_frame_at_or_across_time_boundary_invalidates_whole_take(self):
        for final_t, final_q in ((120., -.01), (120.3, 0.)):
            with self.subTest(final_t=final_t):
                self.frame()
                self.rec.start(self.session)
                for i in range(1, 1200):
                    self.frame(i*.1)
                self.frame(final_t, final_q)
                with self.assertRaisesRegex(ValueError, '本段未保存'):
                    self.rec.stop(self.session)
                self.assertIn('已作废', self.rec.poll(self.session))
                self.assertFalse(list_takes(self.folder, False))

    def test_last_permitted_sample_freezes_take_and_next_start_is_independent(self):
        self.rec.start(self.session)
        for i in range(1, 4000):
            self.frame(i*.02)
        self.assertIn('stop 保存', self.rec.poll(self.session))
        with self.assertRaisesRegex(ValueError, '先用 stop 保存'):
            self.rec.start(self.session)
        self.frame(80., .1)
        path, count, _ = self.rec.stop(self.session)
        self.assertEqual(count, 4000)
        self.rec.start(self.session)
        self.frame(80.05, .2)
        second, count, _ = self.rec.stop(self.session)
        self.assertEqual(count, 2)
        self.assertEqual(load_take(second, False)['samples'][0]['t'], 0.)
        self.assertEqual(len(list_takes(self.folder, False)), 2)
