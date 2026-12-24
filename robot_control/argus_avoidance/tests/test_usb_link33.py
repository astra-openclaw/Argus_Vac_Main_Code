"""Linux pseudoterminals stand in for two distinct USB attachments."""
import os
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import Mock, patch

from argus_avoidance.v33.mega import Mega, MegaError

from argus_avoidance.v33.manual import ManualMega, ManualControl


@unittest.skipUnless(hasattr(os, 'openpty'), 'POSIX terminal required')
class USBLink(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name)/'by-id'
        self.master, self.fd = os.openpty()
        self.addCleanup(os.close, self.fd)
        self.addCleanup(self.close_master)
        self.path.symlink_to(os.ttyname(self.fd))
        self.motor = object.__new__(ManualMega)
        self.motor.port = SimpleNamespace(fileno=lambda: self.fd, port=str(self.path))
        self.motor.confirmed_stop = (1, 2)
        self.motor.stop = Mock()
        self.motor.drive = Mock()
        self.control = ManualControl(self.motor, True, clock=lambda: 1.)
        self.assertTrue(self.control.state()['stop_confirmed'])

    def close_master(self):
        if self.master is not None:
            os.close(self.master)
            self.master = None

    def test_replaced_path_never_resumes(self):
        epoch = self.control.epoch
        master, fd = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, fd)
        self.path.unlink()
        self.path.symlink_to(os.ttyname(fd))
        state = self.control.state()
        self.assertTrue(state['usb_lost'])
        self.assertFalse(state['stop_confirmed'])
        self.assertFalse(state['drive_enabled'])
        self.assertFalse(state['development_enabled'])
        self.assertNotEqual(state['epoch'], epoch)
        self.path.unlink()
        self.path.symlink_to(os.ttyname(self.fd))
        self.assertRaises(PermissionError, self.control.request, '/manual/arm',
                          dict(epoch=self.control.epoch))
        self.motor.stop.assert_not_called()

    def test_hangup_invalidates_session_even_when_stop_fails(self):
        self.control.session = 'old'
        self.control.deadline = 2.
        self.motor.stop.side_effect = OSError('gone')
        self.close_master()
        self.control.check()
        self.assertIsNone(self.control.session)
        self.assertFalse(self.control.state()['stop_confirmed'])
        self.assertRaises(PermissionError, self.control.request, '/drive',
                          dict(session='old', seq=1, l=10, r=10))
        self.motor.drive.assert_not_called()
        self.motor.stop.assert_called_once()

    def test_missing_path_and_cached_ack(self):
        self.path.unlink()
        self.control.check()
        self.motor.confirmed_stop = (1, 2)
        self.assertFalse(self.control.state()['stop_confirmed'])
        self.assertEqual(self.control.state()['available'], [])

    def test_transport_rejects_motion_but_preserves_stop(self):
        self.path.unlink()
        with patch.object(Mega, '_request') as send:
            for command in ('A', 'D'):
                self.assertRaises(MegaError, self.motor._request, command, 1, 2, 3)
            send.assert_not_called()
            self.motor._request('S', 0, 0, 3)
            send.assert_called_once_with('S', 0, 0, 3)

    def test_failed_stop_preserves_restart_instruction(self):
        self.path.unlink()
        self.control.check()
        self.motor.stop.side_effect = OSError('gone')
        self.assertRaises(OSError, self.control.request, '/stop', {})
        self.assertIn('restart controller', self.control.state()['reason'])
