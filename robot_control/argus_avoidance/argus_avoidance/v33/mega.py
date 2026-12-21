"""Exclusive direct USB connection to the V3.3 Mega motor firmware."""

import binascii
import secrets
import threading
import time


class MegaError(RuntimeError):
    """The motor controller did not confirm the requested operation."""


def _frame(command, boot, epoch, sequence, left=0, right=0):
    payload = f"{command},{boot},{epoch},{sequence},{left},{right}".encode("ascii")
    crc = binascii.crc_hqx(payload, 0xFFFF)
    return bytes(value | 0x80 for value in b"@" + payload + f",{crc:04X}\n".encode("ascii"))


def _decode(line):
    try:
        if not line.startswith(b"!") or not line.endswith(b"\n") or len(line) > 80:
            raise ValueError
        payload, checksum = line[1:-1].rsplit(b",", 1)
        if checksum != f"{binascii.crc_hqx(payload, 0xFFFF):04X}".encode("ascii"):
            raise ValueError
        command, boot, epoch, sequence, left, right = payload.decode("ascii").split(",")
        fields = tuple(int(value) for value in (boot, epoch, sequence, left, right))
        if any(not 0 <= value <= 0xFFFFFFFF for value in fields[:3]):
            raise ValueError
        if any(not -100 <= value <= 100 for value in fields[3:]):
            raise ValueError
        return (command, *fields)
    except (ValueError, UnicodeError) as error:
        raise MegaError("Invalid Mega acknowledgement") from error


class Mega:
    """Drive in logical robot coordinates; each operation requires a valid ACK."""

    def __init__(self, port, timeout=0.15, serial_factory=None):
        if not 0 < timeout <= 0.25:
            raise ValueError("Mega acknowledgement timeout must be at most 250 ms")
        if serial_factory is None:
            import serial
            serial_factory = serial.Serial
        self.port = serial_factory(port=None, baudrate=115200, timeout=min(timeout, 0.02),
                                   write_timeout=timeout, exclusive=True)
        self.timeout = timeout
        self.lock = threading.Lock()
        self.session = None
        self.sequence = 0
        self.buffer = bytearray()
        self.closed = False
        self.confirmed_stop = None
        try:
            self.port.dtr = False
            self.port.rts = False
            self.port.port = port
            self.port.open()
        except Exception:
            self.port.close()
            raise

    def _request(self, command, boot, epoch, sequence, left=0, right=0):
        packet = _frame(command, boot, epoch, sequence, left, right)
        try:
            if self.port.write(packet) != len(packet):
                raise MegaError("Incomplete Mega command write")
            deadline = time.monotonic() + self.timeout
            while time.monotonic() < deadline:
                chunk = self.port.read(1)
                if not chunk:
                    continue
                if chunk == b"!":
                    self.buffer.clear()
                self.buffer.extend(chunk)
                if len(self.buffer) > 80:
                    self.buffer.clear()
                if chunk != b"\n":
                    continue
                line = bytes(self.buffer)
                self.buffer.clear()
                if not line.startswith(b"!"):
                    continue
                response = _decode(line)
                if response[0] != command or response[3] != sequence:
                    continue
                if not response[1] or not response[2]:
                    raise MegaError("Mega boot or session is invalid")
                if command in ("A", "D") and response[1:3] != (boot, epoch):
                    raise MegaError("Mega session changed")
                if command in ("A", "D", "S") and response[4:] != (left, right):
                    raise MegaError("Mega motor acknowledgement mismatch")
                return response
        except (OSError, ValueError) as error:
            raise MegaError("Mega serial command failed") from error
        raise MegaError(f"Mega {command} acknowledgement timed out")

    def _stop_locked(self):
        self.session = None
        self.sequence = 0
        self.confirmed_stop = None
        response = self._request("S", 0, 0, secrets.randbits(32))
        self.confirmed_stop = response[1:3]
        return response

    def _fail_stopped(self):
        self.session = None
        self.sequence = 0
        try:
            self._stop_locked()
        except MegaError:
            # The independent firmware lease is the fallback for a dead link.
            pass

    def arm(self):
        with self.lock:
            try:
                _, boot, epoch, _, _, _ = self._stop_locked()
                self.confirmed_stop = None
                self._request("A", boot, epoch, 0)
                self.session = boot, epoch
                return self.session
            except MegaError:
                self._fail_stopped()
                raise

    def drive(self, left, right):
        with self.lock:
            if any(type(value) is not int or not -100 <= value <= 100 for value in (left, right)):
                self._fail_stopped()
                raise ValueError("Mega wheel commands must be integer percentages from -100 to 100")
            if self.session is None:
                raise MegaError("Mega is stopped; explicitly arm first")
            try:
                self.sequence += 1
                if self.sequence > 0xFFFFFFFF:
                    raise MegaError("Mega session sequence exhausted")
                # Preserve the former ESP32 sendToMega transformation exactly once.
                self._request("D", *self.session, self.sequence, -right, -left)
            except MegaError:
                self._fail_stopped()
                raise

    def stopped_identity(self):
        """Read current target values without renewing or granting a lease."""
        with self.lock:
            _, boot, epoch, _, left, right = self._request("Q", 0, 0, secrets.randbits(32))
            if left or right or self.session is not None:
                self._fail_stopped()
                raise MegaError("Unexpected active motor output")
            return boot, epoch

    def stop(self):
        with self.lock:
            self._stop_locked()

    def close(self):
        with self.lock:
            if self.closed:
                return
            try:
                self._stop_locked()
            finally:
                self.closed = True
                self.port.close()
