import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


class TeachProcessTests(unittest.TestCase):
    def assert_inert_process_stopped(self, pid):
        """An adopted zombie is stopped too: it cannot write or publish again."""
        deadline = time.monotonic()+1.
        while True:
            try:
                os.kill(pid, 0)
            except ProcessLookupError:
                return
            stat = Path(f'/proc/{pid}/stat')
            try:
                if stat.read_text().rpartition(') ')[2].split()[0] == 'Z':
                    return
            except (FileNotFoundError, IndexError):
                pass
            if time.monotonic() >= deadline:
                self.fail(f'owned descendant {pid} is still running after runner returned')
            time.sleep(.01)

    def descendant_fixture(self, directory, leader_exits):
        """Use only inert Python processes, no ROS, topics, devices or motors."""
        pidfile = Path(directory)/'descendant.pid'
        leaderfile = Path(directory)/'leader.pid'
        marker = Path(directory)/'late-descendant-write.txt'
        descendant = (
            'import os,signal,time\nfrom pathlib import Path\n'
            'signal.signal(signal.SIGINT, signal.SIG_IGN)\n'
            f'Path({str(pidfile)!r}).write_text(str(os.getpid()))\n'
            'time.sleep(20.)\n'
            f'Path({str(marker)!r}).write_text("unexpected")\n')
        leader = (
            'import os,signal,subprocess,sys,time\nfrom pathlib import Path\n'
            'signal.signal(signal.SIGINT, signal.SIG_IGN)\n'
            f'Path({str(leaderfile)!r}).write_text(str(os.getpid()))\n'
            f'subprocess.Popen({[sys.executable, "-c", descendant]!r}, '
            'stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)\n'
            'deadline=time.monotonic()+5.\n'
            f'while not Path({str(pidfile)!r}).exists() and time.monotonic()<deadline:\n'
            ' time.sleep(.01)\n'
            + ('raise SystemExit(7)\n' if leader_exits else 'time.sleep(30.)\n'))
        return [sys.executable, '-c', leader], leaderfile, pidfile, marker

    @unittest.skipIf(os.name != 'posix', 'owned process groups require POSIX')
    def test_exited_leader_does_not_leave_descendant_running(self):
        from tag_distance_mission.teach_cli import run_capture_process
        with tempfile.TemporaryDirectory() as directory:
            command, leaderfile, pidfile, marker = self.descendant_fixture(directory, True)
            try:
                self.assertEqual(run_capture_process(command, 8.), 7)
                self.assertTrue(pidfile.exists(), 'descendant must start before leader exits')
                self.assert_inert_process_stopped(int(pidfile.read_text()))
                self.assertFalse(marker.exists())
            finally:
                if leaderfile.exists():
                    try:
                        os.killpg(int(leaderfile.read_text()), signal.SIGKILL)
                    except ProcessLookupError:
                        pass

    @unittest.skipIf(os.name != 'posix', 'owned process groups require POSIX')
    def test_forced_timeout_cleanup_kills_sigint_ignoring_leader_and_descendant(self):
        from tag_distance_mission.teach_cli import run_capture_process
        with tempfile.TemporaryDirectory() as directory:
            command, leaderfile, pidfile, marker = self.descendant_fixture(directory, False)
            try:
                self.assertEqual(run_capture_process(command, 1.), 130)
                self.assertTrue(pidfile.exists(), 'descendant must start before timeout')
                self.assert_inert_process_stopped(int(leaderfile.read_text()))
                self.assert_inert_process_stopped(int(pidfile.read_text()))
                self.assertFalse(marker.exists())
            finally:
                if leaderfile.exists():
                    try:
                        os.killpg(int(leaderfile.read_text()), signal.SIGKILL)
                    except ProcessLookupError:
                        pass

    def test_capture_process_returns_exit_status(self):
        from tag_distance_mission.teach_cli import run_capture_process
        self.assertEqual(run_capture_process([sys.executable, '-c', 'raise SystemExit(7)'], 3.), 7)

    def test_timeout_cancels_child_before_it_can_save_later(self):
        from tag_distance_mission.teach_cli import run_capture_process
        with tempfile.TemporaryDirectory() as directory:
            marker = Path(directory) / 'late-save.txt'
            code = ('import time; from pathlib import Path; time.sleep(1.0); '
                    f'Path({str(marker)!r}).write_text("unexpected")')
            self.assertEqual(run_capture_process([sys.executable, '-c', code], .1), 130)
            time.sleep(1.1)
            self.assertFalse(marker.exists())

    @unittest.skipIf(os.name != 'posix', 'POSIX SSH termination signals')
    def test_parent_termination_reaps_detached_recorder(self):
        with tempfile.TemporaryDirectory() as directory:
            pidfile = Path(directory) / 'child.pid'
            marker = Path(directory) / 'late-save.txt'
            child = ('import os,time; from pathlib import Path; '
                     f'Path({str(pidfile)!r}).write_text(str(os.getpid())); '
                     f'time.sleep(10); Path({str(marker)!r}).write_text("unexpected")')
            for sig in (signal.SIGTERM, signal.SIGHUP):
                with self.subTest(signal=sig):
                    pidfile.unlink(missing_ok=True)
                    parent = (
                        'from tag_distance_mission.teach_cli import exit_signals, run_capture_process\n'
                        'try:\n'
                        ' with exit_signals():\n'
                        f'  run_capture_process({[sys.executable, "-c", child]!r}, 30.)\n'
                        'except KeyboardInterrupt:\n pass\n')
                    env = dict(os.environ)
                    env['PYTHONPATH'] = str(Path(__file__).resolve().parents[1])
                    process = subprocess.Popen([sys.executable, '-c', parent], env=env)
                    try:
                        deadline = time.monotonic()+5.
                        while not pidfile.exists() and time.monotonic() < deadline:
                            time.sleep(.02)
                        self.assertTrue(pidfile.exists())
                        pid = int(pidfile.read_text())
                        process.send_signal(sig)
                        process.wait(timeout=8.)
                        with self.assertRaises(ProcessLookupError):
                            os.kill(pid, 0)
                        self.assertFalse(marker.exists())
                    finally:
                        if process.poll() is None:
                            process.kill()
                            process.wait()
                        if pidfile.exists():
                            try:
                                os.kill(int(pidfile.read_text()), signal.SIGKILL)
                            except ProcessLookupError:
                                pass
