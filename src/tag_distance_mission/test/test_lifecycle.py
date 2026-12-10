"""Exercise our shutdown ordering using a small ROS-context boundary double."""
import signal
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


class LifecycleTests(unittest.TestCase):
    def run_lifecycle(self, trigger):
        from tag_distance_mission.ros_support import run_node
        events = []
        state = {'alive': False, 'default_handlers': True}
        fake = types.ModuleType('rclpy')
        signals = types.ModuleType('rclpy.signals')
        signals.SignalHandlerOptions = types.SimpleNamespace(NO=0)
        executors = types.ModuleType('rclpy.executors')
        executors.ExternalShutdownException = type('ExternalShutdownException', (Exception,), {})

        def init(**kwargs):
            state['alive'] = True
            state['default_handlers'] = kwargs.get('signal_handler_options') != 0

        def shutdown():
            events.append('shutdown')
            state['alive'] = False

        def spin(node):
            if trigger == 'keyboard':
                # Model Humble's default handler invalidating context first.
                if state['default_handlers']:
                    state['alive'] = False
                raise KeyboardInterrupt
            handler = signal.getsignal(signal.SIGTERM)
            self.assertTrue(callable(handler), 'SIGTERM must allow controlled cleanup')
            handler(signal.SIGTERM, None)

        class FakeNode:
            def destroy_node(self):
                # A real ROS publish needs a live context at this boundary.
                if state['alive']:
                    events.append('stop_sent')
                events.append('destroyed')

        fake.init, fake.spin, fake.shutdown = init, spin, shutdown
        fake.ok = lambda: state['alive']
        before = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
        with patch.dict(sys.modules, {'rclpy': fake, 'rclpy.signals': signals,
                                      'rclpy.executors': executors}):
            run_node(FakeNode)
        self.assertEqual(events, ['stop_sent', 'destroyed', 'shutdown'])
        self.assertEqual(before, {sig: signal.getsignal(sig) for sig in before})

    def test_keyboard_interrupt_stops_before_context_shutdown(self):
        self.run_lifecycle('keyboard')

    def test_termination_signal_stops_before_context_shutdown(self):
        self.run_lifecycle('terminate')

    def test_finished_recorder_leaves_executor_before_shutdown(self):
        from tag_distance_mission.ros_support import run_node
        events = []
        fake = types.ModuleType('rclpy')
        signals = types.ModuleType('rclpy.signals')
        signals.SignalHandlerOptions = types.SimpleNamespace(NO=0)
        executors = types.ModuleType('rclpy.executors')
        executors.ExternalShutdownException = type('ExternalShutdownException', (Exception,), {})
        alive = [False]

        class Recorder:
            finished = False

            def destroy_node(self):
                events.append('destroy')

        def init(**kwargs):
            alive[0] = True

        def spin_once(node, **kwargs):
            events.append('callback_saved')
            node.finished = True

        def shutdown():
            events.append('shutdown')
            alive[0] = False

        fake.init, fake.spin_once, fake.shutdown = init, spin_once, shutdown
        fake.ok = lambda: alive[0]
        fake.spin = lambda node: self.fail('recorder must use a completion-aware loop')
        with patch.dict(sys.modules, {'rclpy': fake, 'rclpy.signals': signals,
                                      'rclpy.executors': executors}):
            run_node(Recorder, finished=lambda node: node.finished)
        self.assertEqual(events, ['callback_saved', 'destroy', 'shutdown'])
