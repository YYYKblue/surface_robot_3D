"""Reset is a single fixed service action, acknowledged before disconnection."""
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from h7_robot_bringup.operator_gateway.device_service import DeviceService, SERVICE, RESTART


class ResetTests(unittest.TestCase):
    def test_manual_gateway_never_launches_second_device_owner(self):
        with patch.dict(os.environ, {'GUANGZHI_ROBOT_SERVICE': ''}), \
             patch('h7_robot_bringup.operator_gateway.device_service.subprocess.run') as run:
            service = DeviceService()
            with self.assertRaisesRegex(ValueError, '安装'):
                service.request(True)
            run.assert_not_called()

    def test_confirmed_reset_is_delayed_exact_and_not_replayed(self):
        with patch.dict(os.environ, {'GUANGZHI_ROBOT_SERVICE': SERVICE}), \
             patch('h7_robot_bringup.operator_gateway.device_service.subprocess.run', return_value=Mock(returncode=0)) as run, \
             patch('h7_robot_bringup.operator_gateway.device_service.time.monotonic', return_value=100) as clock:
            service = DeviceService()
            with self.assertRaises(ValueError):
                service.request(False)
            run.reset_mock()
            service.request(True)
            service.tick()
            run.assert_not_called()
            with self.assertRaisesRegex(ValueError, '正在重置'):
                service.request(True)
            clock.return_value = 101
            service.tick()
            self.assertEqual(run.call_args.args[0], ['/usr/bin/sudo', '-n', *RESTART])
            service.tick()
            self.assertEqual(run.call_count, 1)

    def test_restart_failure_is_explicit_and_retryable(self):
        with patch.dict(os.environ, {'GUANGZHI_ROBOT_SERVICE': SERVICE}), \
             patch('h7_robot_bringup.operator_gateway.device_service.subprocess.run', return_value=Mock(returncode=0)) as run:
            service = DeviceService()
            service.request(True)
            service.deadline = 0
            run.return_value = Mock(returncode=1, stderr='permission denied')
            self.assertIn('permission denied', service.tick())
            self.assertIsNone(service.deadline)


if __name__ == '__main__':
    unittest.main()
