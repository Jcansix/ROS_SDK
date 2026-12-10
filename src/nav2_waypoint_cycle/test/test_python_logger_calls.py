import ast
import unittest
from pathlib import Path


class TestPythonLoggerCalls(unittest.TestCase):

    def test_logger_calls_pass_one_message_argument(self):
        source_path = (Path(__file__).parent.parent /
                       'nav2_waypoint_cycle' / 'waypoint_cycle.py')
        tree = ast.parse(source_path.read_text())
        invalid_calls = []

        for call in ast.walk(tree):
            if not isinstance(call, ast.Call):
                continue
            if not isinstance(call.func, ast.Attribute):
                continue
            if call.func.attr not in ('debug', 'info', 'warn', 'warning', 'error'):
                continue
            if (isinstance(call.func.value, ast.Call) and
                    isinstance(call.func.value.func, ast.Attribute) and
                    call.func.value.func.attr == 'get_logger' and
                    len(call.args) != 1):
                invalid_calls.append(call.lineno)

        self.assertEqual(invalid_calls, [])
