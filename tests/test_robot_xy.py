"""Portable CLI checks. No STM32, COM driver, PTY or compiler required."""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
from pathlib import Path
import sys
import unittest
from unittest.mock import call, patch

from serial.tools.list_ports_common import ListPortInfo

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'laptop'))
import robot_xy


class WindowsPortTests(unittest.TestCase):
    def run_cli(self, *args):
        output = StringIO()
        with patch.object(sys, 'argv', ['robot_xy.py', *args]), \
                patch.object(sys, 'platform', 'win32'), \
                redirect_stdout(output), redirect_stderr(output):
            status = robot_xy.main()
        return status, output.getvalue()

    @patch.object(robot_xy.list_ports, 'comports')
    def test_list(self, comports):
        device = ListPortInfo('COM12')
        device.description = 'Silicon Labs CP210x'
        comports.return_value = [device]
        status, output = self.run_cli('--list')
        self.assertEqual(status, 0)
        self.assertIn('COM12', output)
        self.assertIn('CP210x', output)

    @patch.object(robot_xy, 'Serial')
    def test_interrupt_during_move(self, serial):
        port = serial.return_value.__enter__.return_value
        port.in_waiting = 64
        port.write.side_effect = len
        port.read.side_effect = [b'PONG XY1\r\n', b'OK IDLE\r\n', b'OK MO', b'',
                                 b'VING\r\n', KeyboardInterrupt(), b'OK STOP IDLE\r\n']
        status, output = self.run_cli('--port', 'COM12', '--xy', '255', '70')
        self.assertEqual(status, 130)
        self.assertEqual(serial.call_args[1]['port'], 'COM12')
        self.assertEqual(serial.call_args[1]['baudrate'], 115200)
        self.assertEqual(port.write.call_args_list,
                         [call(b'PING\n'), call(b'STATUS\n'),
                          call(b'XY 255.000 70.000\n'), call(b'STOP\n')])
        self.assertIn('OK STOP', output)
        serial.return_value.__exit__.assert_called_once()

    @patch.object(robot_xy, 'Serial', side_effect=robot_xy.SerialException('Access denied'))
    def test_busy_port(self, serial):
        status, output = self.run_cli('--port', 'COM3')
        self.assertEqual(status, 1)
        self.assertIn('COM3', output)
        self.assertNotIn('dialout', output)


if __name__ == '__main__':
    unittest.main()
