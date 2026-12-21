import binascii
import unittest

from argus_avoidance.v33.mega import Mega, MegaError, _frame


class FakeSerial:
    def __init__(self, **kwargs):
        self.options = kwargs
        self.received = []
        self.pending = bytearray()
        self.epoch = 1
        self.drop = None
        self.corrupt = None
        self.closed = False

    def open(self):
        pass

    def close(self):
        self.closed = True

    def write(self, packet):
        assert all(value & 0x80 for value in packet)
        decoded = bytes(value & 0x7f for value in packet)
        payload, crc = decoded[1:-1].rsplit(b",", 1)
        assert crc == f"{binascii.crc_hqx(payload, 0xffff):04X}".encode()
        command, boot, epoch, sequence, left, right = payload.decode().split(",")
        self.received.append((command, int(boot), int(epoch), int(sequence), int(left), int(right)))
        if command == "S":
            self.epoch += 1
        if self.drop == command:
            return len(packet)
        reply = f"{command},7,{self.epoch},{sequence},{left},{right}".encode()
        checksum = f"{binascii.crc_hqx(reply, 0xffff):04X}".encode()
        if self.corrupt == command:
            checksum = b"XXXX"
        self.pending.extend(b"!" + reply + b"," + checksum + b"\n")
        return len(packet)

    def read(self, length):
        result = self.pending[:length]
        del self.pending[:length]
        return bytes(result)


class Mega33Test(unittest.TestCase):
    def setUp(self):
        self.mega = Mega("test", timeout=0.02, serial_factory=FakeSerial)
        self.serial = self.mega.port

    def test_high_bit_packets_inert_for_old_legacy_parser(self):
        self.assertTrue(all(value >= 128 for value in _frame("D", 1, 1, 1, 12, -12)))

    def test_logical_mapping_exactly_once_and_rearm(self):
        with self.assertRaises(MegaError):
            self.mega.drive(10, 20)
        self.assertEqual(self.mega.arm(), (7, 2))
        self.mega.drive(30, -12)
        self.assertEqual(self.serial.received[-1], ("D", 7, 2, 1, 12, -30))
        self.mega.stop()
        with self.assertRaises(MegaError):
            self.mega.drive(1, 1)
        self.assertEqual(self.mega.arm(), (7, 4))
        self.mega.drive(-8, 15)
        self.assertEqual(self.serial.received[-1], ("D", 7, 4, 1, -15, 8))

    def test_invalid_ack_revokes_session_and_attempts_stop(self):
        self.mega.arm()
        self.serial.corrupt = "D"
        with self.assertRaises(MegaError):
            self.mega.drive(10, 20)
        self.assertEqual(self.serial.received[-1][0], "S")
        with self.assertRaises(MegaError):
            self.mega.drive(10, 20)

    def test_lost_ack_revokes_session_and_attempts_stop(self):
        self.mega.arm()
        self.serial.drop = "D"
        with self.assertRaises(MegaError):
            self.mega.drive(10, 20)
        self.assertEqual(self.serial.received[-1][0], "S")
        self.assertIsNone(self.mega.session)

    def test_close_attempts_stop_even_before_arm(self):
        self.mega.close()
        self.assertTrue(self.serial.closed)
        self.assertEqual(self.serial.received[-1][0], "S")

    def test_close_closes_even_on_failed_stop(self):
        self.serial.drop = "S"
        with self.assertRaises(MegaError):
            self.mega.close()
        self.assertTrue(self.serial.closed)

    def test_identity_after_stop_and_query(self):
        self.mega.stop()
        self.assertEqual(self.mega.stopped_identity(), self.mega.confirmed_stop)
        self.assertEqual(self.serial.received[-1][0], "Q")
