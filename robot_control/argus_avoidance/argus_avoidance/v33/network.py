"""Opt-in private NetworkManager keyfiles. Never activates a connection."""
import argparse
import getpass
import os
from pathlib import Path
import re
import sys
import uuid
import warnings


AP_NAME = 'Argus-Vac'


def validated_ssid(ssid):
    if (not isinstance(ssid, str) or not 1 <= len(ssid.encode('utf-8')) <= 32
            or any(ord(c) < 32 or ord(c) == 127 for c in ssid)):
        raise ValueError('SSID must contain 1–32 UTF-8 bytes without control characters')
    # NetworkManager accepts a byte-array SSID. This avoids keyfile injection
    # and preserves spaces, semicolons and non-ASCII network names.
    return ''.join(f'{byte};' for byte in ssid.encode('utf-8'))


def validated_psk(psk):
    if not isinstance(psk, str):
        raise ValueError('Invalid Wi-Fi passphrase')
    if re.fullmatch(r'[0-9A-Fa-f]{64}', psk):
        return psk
    if not 8 <= len(psk) <= 63 or any(not 32 <= ord(c) <= 126 for c in psk):
        raise ValueError('Wi-Fi passphrase requires 8–63 printable ASCII characters or 64 hex digits')
    # GLib keyfile string escapes preserve literal slashes and spaces.
    return psk.replace('\\', '\\\\').replace(' ', '\\s')


def keyfile(name, ssid, psk, access_point):
    mode = 'ap' if access_point else 'infrastructure'
    settings = [
        '[connection]', f'id={name}', f'uuid={uuid.uuid4()}',
        'type=wifi', 'autoconnect=false', '',
        '[wifi]', f'mode={mode}', f'ssid={validated_ssid(ssid)}',
    ]
    if access_point:
        settings.append('band=bg')
    settings += [
        '', '[wifi-security]', 'key-mgmt=wpa-psk',
        f'psk={validated_psk(psk)}', '',
        '[ipv4]', 'method=shared' if access_point else 'method=auto',
    ]
    if access_point:
        settings.append('address1=10.42.0.1/24')
    settings += ['', '[ipv6]', 'method=disabled' if access_point else 'method=auto', '']
    return '\n'.join(settings)


def generate_profiles(folder, *, ap_psk, fallback_ssid, fallback_psk):
    """Create a new private directory and two profiles, returning their paths.

    The destination must already have an existing parent outside Git checkouts.
    Keyfiles are generated locally only and will require manual installation
    and activation by the operator.
    """
    if os.name != 'posix':
        raise OSError('Private POSIX profile generation requires a POSIX host')
    folder = Path(folder).expanduser().resolve()
    if any((item/'.git').exists() for item in (folder, *folder.parents)):
        raise ValueError('Profile output must be outside Git checkouts')
    if fallback_ssid == AP_NAME:
        raise ValueError('Fallback SSID must differ from the Argus access point')
    profiles = {
        'argus-ap.nmconnection': keyfile('Argus-Vac AP', AP_NAME, ap_psk, True),
        'argus-fallback.nmconnection': keyfile('Argus-Vac fallback', fallback_ssid,
                                                fallback_psk, False),
    }
    folder.mkdir(mode=0o700)
    created = []
    try:
        for filename, contents in profiles.items():
            destination = folder/filename
            fd = os.open(destination, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
            created.append(destination)
            with os.fdopen(fd, 'w', encoding='utf-8', newline='\n') as output:
                output.write(contents)
    except BaseException:
        for destination in created:
            destination.unlink(missing_ok=True)
        folder.rmdir()
        raise
    return tuple(created)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True,
                        help='New private directory outside the project checkout')
    args = parser.parse_args(argv)
    if not sys.stdin.isatty():
        parser.error('Interactive terminal required for hidden passphrase entry')
    try:
        # Do not accept credentials through CLI options, environment, or files.
        with warnings.catch_warnings():
            warnings.simplefilter('error', getpass.GetPassWarning)
            ap_psk = getpass.getpass('Argus-Vac AP passphrase: ')
            fallback_ssid = getpass.getpass('Existing Wi-Fi SSID: ')
            fallback_psk = getpass.getpass('Existing Wi-Fi passphrase: ')
        generate_profiles(args.output, ap_psk=ap_psk, fallback_ssid=fallback_ssid,
                          fallback_psk=fallback_psk)
    except (OSError, ValueError, EOFError, KeyboardInterrupt, getpass.GetPassWarning):
        print('Profile generation failed or interrupted. No connection activated.',
              file=sys.stderr)
        return 1
    print('Created two private profiles. No connection activated.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
