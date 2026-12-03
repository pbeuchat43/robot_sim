# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Exercise the launcher and its session cleanup with small deterministic worker doubles."""
import contextlib
import importlib.util
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch


spec = importlib.util.spec_from_file_location("manual_launcher", Path(__file__).with_name("run.py"))
launcher = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launcher)
FATAL = "[Fatal] [omni.rtx] Out of resource descriptors!"


class RendererStartupRecovery(unittest.TestCase):
    def test_reads_only_new_output_and_matches_a_split_fatal_before_first_frame(self):
        with tempfile.TemporaryDirectory() as tmp:
            ipc = Path(tmp)
            log = ipc/'renderer.log'
            log.write_text('[Warning] [omni.rtx] Out of resource descriptors!\n')
            monitor = launcher.RendererStartup(log, ipc/'camera.rgb')
            monitor.check(10.)
            with log.open('a') as stream:
                stream.write('timestamp ' + FATAL[:17])
            monitor.check(11.)
            with log.open('a') as stream:
                stream.write(FATAL[17:] + '\n')
            monitor.check(11.05)  # Normal polling is throttled.
            with self.assertRaises(launcher.DescriptorExhaustion):
                monitor.check(11.06, force=True)

    def run_sessions(self, outcomes):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            isaac = root/'isaac'
            isaac.mkdir()
            (isaac/'python.sh').touch()
            (isaac/'VERSION').write_text('stub')
            sessions = []
            workers = {}
            all_settings = []
            def create(command, *, stdout, **kwargs):
                worker = Mock()
                worker.pid = len(workers)+101
                workers[worker.pid] = worker
                worker.poll.return_value = None
                ipc = Path(command[command.index('--ipc')+1])
                folder = Path(command[command.index('--run')+1])
                if Path(stdout.name).stem == 'view':
                    if outcomes[len(sessions)] == 'closed':
                        worker.poll.return_value = 0
                    return worker
                outcome = outcomes[len(sessions)]
                sessions.append((folder, ipc))
                all_settings.append(json.loads((folder/'setup.json').read_text())['settings'])
                if outcome == 'success':
                    (ipc/'camera.rgb').touch()
                    (ipc/'render.done').touch()
                    worker.poll.return_value = worker.wait.return_value = 0
                else:
                    if outcome == 'late':
                        (ipc/'camera.rgb').touch()
                    stdout.write('unrelated failure\n' if outcome == 'other' else FATAL+'\n')
                    stdout.flush()
                    # A fatal GPU worker can hang until the launcher tears it down.
                    if outcome != 'hung':
                        worker.poll.return_value = 1
                return worker

            args = launcher.parse_args(['--pipeline','camera','--view','external','--course','random-42',
                                        '--camera-model','d455','--no-pace-car','--max-speed','2.4'])
            with patch.object(launcher, 'ROOT', root), patch.object(launcher, 'parse_args', return_value=args), \
                 patch.dict(launcher.os.environ, DISPLAY=':test', ISAAC_SIM_ROOT=str(isaac)), \
                 patch.object(launcher.subprocess, 'check_output', return_value='abcd'), \
                 patch.object(launcher.subprocess, 'Popen', side_effect=create), \
                 patch.object(launcher.os, 'killpg', side_effect=lambda pid,sig: setattr(workers[pid].poll,'return_value',-sig)), \
                 contextlib.redirect_stdout(io.StringIO()):
                code = launcher.main()
            self.assertTrue(all(w.poll() is not None for w in workers.values()))
            self.assertTrue(all(not ipc.exists() for _, ipc in sessions))
            self.assertEqual(len(set(folder for folder,_ in sessions)), len(sessions))
            self.assertEqual(len(set(ipc for _,ipc in sessions)), len(sessions))
            self.assertEqual(all_settings, [vars(args)]*len(sessions))
            return code, [json.loads((folder/'report.json').read_text())['session_end'] for folder,_ in sessions]

    def test_relaunches_hung_worker_once_with_same_settings_and_fresh_session(self):
        code, outcomes = self.run_sessions(['hung','success'])
        self.assertEqual(code, 0)
        self.assertEqual(len(outcomes), 2)
        self.assertIn('Out of resource descriptors!', outcomes[0])
        self.assertIn('retry', outcomes[0].lower())
        self.assertEqual(outcomes[1], 'recording completed')

    def test_subsequent_descriptor_exhaustion_ends_the_launch(self):
        code, outcomes = self.run_sessions(['fatal','fatal'])
        self.assertEqual(code, 1)
        self.assertEqual(len(outcomes), 2)
        self.assertIn('Out of resource descriptors!', outcomes[-1])

    def test_no_retry_after_capture_or_for_another_failure_or_window_close(self):
        for outcome, result in [('late',1), ('other',1), ('closed',0)]:
            with self.subTest(outcome=outcome):
                code, outcomes = self.run_sessions([outcome])
                self.assertEqual((code,len(outcomes)), (result,1))
