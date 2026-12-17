import unittest
from unittest.mock import Mock, patch

from busy_probe import connect_l2cap, CHAR, SERVICE, read_psm, resolve, session, uuid


class DiscoveryTest(unittest.TestCase):
    def test_fresh(self):
        char = Mock()
        char.ReadValue.side_effect = [b"\x81\0", b"\x82\0", b"\xff\0"]
        for value in (129, 130, 255):
            self.assertEqual(read_psm(char, {}), value)
        for invalid in (b"", b"\x81", b"\x81\0\0", b"\x7f\0", b"\0\x01"):
            char.ReadValue.side_effect = [invalid]
            with self.assertRaises(ValueError):
                read_psm(char, {})

    def test_instance(self):
        objects = {
            "s": {SERVICE: dict(Device="d", UUID=uuid("a"), Primary=True)},
            "other": {CHAR: dict(Service="t", UUID=uuid("d"), Flags=["read"])},
        }
        lookup = resolve(objects, "d")
        with self.assertRaises(ValueError):
            lookup("d", "read")
        objects["right"] = {CHAR: dict(Service="s", UUID=uuid("d"), Flags=["read"])}
        self.assertEqual(lookup("d", "read"), "right")
        objects["duplicate"] = objects["right"]
        with self.assertRaises(ValueError):
            lookup("d", "read")

    def test_failed_channel_releases_socket(self):
        with patch("busy_probe.socket.socket") as factory:
            with self.assertRaises(ValueError), connect_l2cap(
                "invalid", False, "00:00:00:00:00:00", 130
            ):
                self.fail()
            factory.return_value.__exit__.assert_called_once()

    def test_cleanup(self):
        device, props = Mock(), Mock()
        props.Get.side_effect = [True, False, True, True]
        with self.assertRaises(RuntimeError), session(device, props):
            self.fail()
        device.Disconnect.assert_not_called()
        with self.assertRaises(ValueError), session(device, props):
            raise ValueError()
        device.Disconnect.assert_called_once()
