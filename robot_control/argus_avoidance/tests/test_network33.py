"""Private local V3.3 NetworkManager keyfile generation."""
import io
import os
from pathlib import Path
import stat
import tempfile
import unittest
from unittest.mock import patch
from contextlib import redirect_stdout, redirect_stderr

from argus_avoidance.v33.network import (
    generate_profiles, main, validated_psk, validated_ssid,
)


class NetworkTests(unittest.TestCase):
    def test_validation_and_keyfile_escaping(self):
        self.assertEqual(validated_ssid('A;é'), '65;59;195;169;')
        self.assertEqual(validated_psk('a'*64), 'a'*64)
        self.assertEqual(validated_psk('word word'), r'word\sword')
        self.assertEqual(validated_psk(r'word\word'), r'word\\word')
        for value in ('short', 'x'*64, 'abcd\nefgh', '☃'*8):
            with self.subTest(value=value), self.assertRaises(ValueError):
                validated_psk(value)
        for value in ('', 'x'*33, 'é'*17, 'name\nmode=ap'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                validated_ssid(value)

    @unittest.skipUnless(os.name == 'posix', 'Requires POSIX file modes')
    def test_private_profiles_are_inactive_and_never_overwrite(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)/'private'
            kwargs = dict(ap_psk='test-ap-pass', fallback_ssid='Existing Network',
                          fallback_psk='test-station-pass')
            ap, station = generate_profiles(folder, **kwargs)
            self.assertEqual(stat.S_IMODE(folder.stat().st_mode), 0o700)
            for path in (ap, station):
                self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o600)
                self.assertIn('autoconnect=false', path.read_text())
            self.assertIn('mode=ap', ap.read_text())
            self.assertIn('method=shared', ap.read_text())
            self.assertIn('address1=10.42.0.1/24', ap.read_text())
            self.assertIn('psk=test-ap-pass', ap.read_text())
            self.assertIn('mode=infrastructure', station.read_text())
            self.assertIn('method=auto', station.read_text())
            self.assertIn('psk=test-station-pass', station.read_text())
            with self.assertRaises(FileExistsError):
                generate_profiles(folder, **kwargs)
            self.assertIn('psk=test-ap-pass', ap.read_text())

    @unittest.skipUnless(os.name == 'posix', 'Requires POSIX file modes')
    def test_rejects_repository_output_and_invalid_input_without_files(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            kwargs = dict(ap_psk='test-ap-pass', fallback_ssid='Existing',
                          fallback_psk='test-station-pass')
            folder = root/'private'
            with self.assertRaises(ValueError):
                generate_profiles(folder, **dict(kwargs, fallback_psk='short'))
            self.assertFalse(folder.exists())
            with self.assertRaises(ValueError):
                generate_profiles(folder, **dict(kwargs, fallback_ssid='Argus-Vac'))
            self.assertFalse(folder.exists())
            (root/'.git').mkdir()
            with self.assertRaises(ValueError):
                generate_profiles(folder, **kwargs)
            self.assertFalse(folder.exists())

    def test_cli_does_not_print_secrets_or_activate(self):
        with patch('sys.stdin.isatty', return_value=True), \
                patch('argus_avoidance.v33.network.getpass.getpass',
                      side_effect=['secret-ap', 'private-ssid', 'secret-station']), \
                patch('argus_avoidance.v33.network.generate_profiles') as generate, \
                redirect_stdout(io.StringIO()) as stdout, redirect_stderr(io.StringIO()) as stderr:
            result = main(['--output', 'unused'])
        self.assertEqual(result, 0)
        generate.assert_called_once_with(Path('unused'), ap_psk='secret-ap',
                                         fallback_ssid='private-ssid',
                                         fallback_psk='secret-station')
        for value in ('secret-ap', 'private-ssid', 'secret-station'):
            self.assertNotIn(value, stdout.getvalue()+stderr.getvalue())
        self.assertIn('No connection activated', stdout.getvalue())


if __name__ == '__main__':
    unittest.main()
